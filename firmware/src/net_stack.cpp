#include "net_stack.hpp"

#include <cstring>

#include "lwip/etharp.h"
#include "lwip/init.h"
#include "lwip/pbuf.h"
#include "lwip/timeouts.h"
#include "netif/ethernet.h"

namespace twai_bridge {

err_t NetStack::netif_igmp_mac_filter(struct netif*, const ip4_addr_t*,
                                      enum netif_mac_filter_action) {
  // WifiAp receives all ToDS multicast frames addressed to clients / AP; no
  // extra hardware multicast hash filter programming is needed.
  return ERR_OK;
}

err_t NetStack::netif_linkoutput_cb(struct netif* nif, struct pbuf* p) {
  auto* self = static_cast<NetStack*>(nif->state);
  if (self == nullptr || self->ap_ == nullptr || p == nullptr) return ERR_IF;
  if (p->tot_len > sizeof(self->eth_scratch_)) return ERR_MEM;

  const u16_t n = pbuf_copy_partial(p, self->eth_scratch_, p->tot_len, 0U);
  if (n != p->tot_len) return ERR_BUF;
  return self->ap_->send_eth(self->eth_scratch_, n) ? ERR_OK : ERR_WOULDBLOCK;
}

err_t NetStack::netif_init_cb(struct netif* nif) {
  auto* self = static_cast<NetStack*>(nif->state);
  nif->name[0] = 't';
  nif->name[1] = 'w';
  nif->mtu = 1500U;
  nif->hwaddr_len = 6U;
  if (self != nullptr && self->ap_ != nullptr) {
    std::memcpy(nif->hwaddr, self->ap_->mac_addr(), 6U);
  }
  nif->flags = NETIF_FLAG_BROADCAST | NETIF_FLAG_ETHARP | NETIF_FLAG_IGMP |
               NETIF_FLAG_LINK_UP;
  nif->output = etharp_output;
  nif->linkoutput = netif_linkoutput_cb;
  nif->igmp_mac_filter = netif_igmp_mac_filter;
  return ERR_OK;
}

void NetStack::on_dhcp_udp_recv(void* arg, struct udp_pcb* pcb, struct pbuf* p,
                                const ip_addr_t*, u16_t) {
  auto* self = static_cast<NetStack*>(arg);
  if (p == nullptr) return;
  if (self == nullptr || pcb == nullptr) {
    pbuf_free(p);
    return;
  }

  uint8_t req[576]{};
  const u16_t take = p->tot_len < sizeof(req) ? p->tot_len
                                              : static_cast<u16_t>(sizeof(req));
  const u16_t copied = pbuf_copy_partial(p, req, take, 0U);
  pbuf_free(p);

  const uint32_t now_sec = static_cast<uint32_t>(self->now_us_ / 1000000ULL);
  const size_t rlen = self->dhcp_core_.process_packet(
      req, copied, now_sec, self->dhcp_reply_buf_, sizeof(self->dhcp_reply_buf_));
  if (rlen == 0U) return;

  struct pbuf* out_p =
      pbuf_alloc(PBUF_TRANSPORT, static_cast<u16_t>(rlen), PBUF_RAM);
  if (out_p == nullptr) return;
  std::memcpy(out_p->payload, self->dhcp_reply_buf_, rlen);
  (void)udp_sendto_if(pcb, out_p, IP_ADDR_BROADCAST, 68U, &self->netif_);
  pbuf_free(out_p);
}

bool NetStack::init(WifiAp& ap, const uint8_t ap_ip[4],
                    const uint8_t netmask[4], uint8_t dhcp_start,
                    uint8_t dhcp_end, uint8_t mcast_bus, uint16_t udp_port,
                    uint16_t http_port, const Callbacks& cb) {
  ap_ = &ap;
  lwip_init();

  ip4_addr_t ip{};
  ip4_addr_t mask{};
  ip4_addr_t gw{};
  IP4_ADDR(&ip, ap_ip[0], ap_ip[1], ap_ip[2], ap_ip[3]);
  IP4_ADDR(&mask, netmask[0], netmask[1], netmask[2], netmask[3]);
  IP4_ADDR(&gw, ap_ip[0], ap_ip[1], ap_ip[2], ap_ip[3]);

  if (netif_add(&netif_, &ip, &mask, &gw, this, netif_init_cb,
                ethernet_input) == nullptr) {
    return false;
  }
  netif_set_default(&netif_);
  netif_set_up(&netif_);
  netif_set_link_up(&netif_);

  // DHCP server on UDP port 67 (leases ap_ip[0..2].dhcp_start .. dhcp_end).
  dhcp_core_.init(ap_ip, netmask, dhcp_start, dhcp_end);
  dhcp_pcb_ = udp_new_ip_type(IPADDR_TYPE_V4);
  if (dhcp_pcb_ == nullptr) return false;
  ip_set_option(dhcp_pcb_, SOF_BROADCAST | SOF_REUSEADDR);
  if (udp_bind(dhcp_pcb_, IP_ADDR_ANY, 67U) != ERR_OK) {
    udp_remove(dhcp_pcb_);
    dhcp_pcb_ = nullptr;
    return false;
  }
  udp_recv(dhcp_pcb_, on_dhcp_udp_recv, this);

  // HTTP/1.1 + WebSocket server on TCP port 80.
  HttpWsServer::Callbacks hcb{};
  hcb.format_status = cb.format_status;
  hcb.apply_config = cb.apply_config;
  hcb.on_can_envelope = cb.on_ws_can_envelope;
  hcb.ctx = cb.ctx;
  if (!http_ws_.start(http_port, hcb)) return false;

  // DroneCAN Chapter 4.2 UDP multicast bridge on 239.65.82.<bus>:57732.
  if (!udp_bridge_.start(&netif_, mcast_bus, udp_port, cb.on_udp_can, cb.ctx)) {
    return false;
  }
  return true;
}

void NetStack::poll(uint64_t now_us) {
  now_us_ = now_us;
  if (ap_ == nullptr) return;

  ap_->poll(now_us);

  // Drain received Ethernet II frames from WifiAp into lwIP.
  for (int i = 0; i < 6; i++) {
    const size_t n = ap_->recv_eth(eth_scratch_, sizeof(eth_scratch_));
    if (n == 0U) break;
    struct pbuf* p = pbuf_alloc(PBUF_RAW, static_cast<u16_t>(n), PBUF_POOL);
    if (p == nullptr) break;
    if (pbuf_take(p, eth_scratch_, static_cast<u16_t>(n)) != ERR_OK ||
        netif_.input(p, &netif_) != ERR_OK) {
      pbuf_free(p);
    }
  }

  sys_check_timeouts();
}

}  // namespace twai_bridge
