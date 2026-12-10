#include "udp_dronecan.hpp"

#include <cstring>

#include "lwip/igmp.h"
#include "lwip/pbuf.h"
#include "wire_protocol.hpp"

namespace twai_bridge {

bool UdpDroneCanBridge::start(struct netif* nif, uint8_t mcast_bus,
                              uint16_t port, RxUdpCanCb on_rx, void* ctx) {
  stop();
  if (nif == nullptr) return false;
  netif_ = nif;
  port_ = port;
  on_rx_ = on_rx;
  ctx_ = ctx;

  IP4_ADDR(&mcast_ip_, 239U, 65U, 82U, mcast_bus);

  struct udp_pcb* pcb = udp_new_ip_type(IPADDR_TYPE_V4);
  if (pcb == nullptr) return false;

  ip_set_option(pcb, SOF_REUSEADDR);
  if (udp_bind(pcb, IP_ADDR_ANY, port_) != ERR_OK) {
    udp_remove(pcb);
    return false;
  }

  udp_set_multicast_ttl(pcb, 1U);
  (void)igmp_joingroup_netif(netif_, &mcast_ip_);
  udp_recv(pcb, on_udp_recv, this);
  pcb_ = pcb;
  return true;
}

void UdpDroneCanBridge::stop() {
  if (pcb_ != nullptr) {
    if (netif_ != nullptr) {
      (void)igmp_leavegroup_netif(netif_, &mcast_ip_);
    }
    udp_recv(pcb_, nullptr, nullptr);
    udp_remove(pcb_);
    pcb_ = nullptr;
  }
  netif_ = nullptr;
}

bool UdpDroneCanBridge::send_udp_packet(const uint8_t* udp_pkt,
                                        size_t udp_len) {
  if (pcb_ == nullptr || netif_ == nullptr || udp_pkt == nullptr ||
      udp_len < wire::kUdpHeaderBytes || udp_len > wire::kMaxUdpBytes) {
    return false;
  }
  struct pbuf* p =
      pbuf_alloc(PBUF_TRANSPORT, static_cast<u16_t>(udp_len), PBUF_RAM);
  if (p == nullptr) return false;
  std::memcpy(p->payload, udp_pkt, udp_len);
  ip_addr_t dst{};
  ip_addr_copy_from_ip4(dst, mcast_ip_);
  const err_t err = udp_sendto_if(pcb_, p, &dst, port_, netif_);
  pbuf_free(p);
  return err == ERR_OK;
}

void UdpDroneCanBridge::on_udp_recv(void* arg, struct udp_pcb*, struct pbuf* p,
                                    const ip_addr_t* addr, u16_t) {
  auto* self = static_cast<UdpDroneCanBridge*>(arg);
  if (p == nullptr) return;
  if (self == nullptr || self->on_rx_ == nullptr || self->netif_ == nullptr) {
    pbuf_free(p);
    return;
  }

  // Ignore loopback echoes from our own AP interface IP.
  if (addr != nullptr && ip_addr_cmp(addr, &self->netif_->ip_addr)) {
    pbuf_free(p);
    return;
  }

  if (p->tot_len >= wire::kUdpHeaderBytes && p->tot_len <= wire::kMaxUdpBytes) {
    uint8_t raw[wire::kMaxUdpBytes]{};
    const u16_t n = pbuf_copy_partial(p, raw, p->tot_len, 0U);
    mucore::hal::CanFrame frame{};
    if (wire::unpack_dronecan_udp(raw, n, frame)) {
      self->on_rx_(frame, raw, n, self->ctx_);
    }
  }
  pbuf_free(p);
}

}  // namespace twai_bridge
