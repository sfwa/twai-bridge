// DroneCAN Chapter 4.2 UDP multicast bridge (239.65.82.<B>:57732) on lwIP raw
// UDP API. Broadcasts bare 0x2934 packets directly over UDP multicast per the
// DroneCAN specification and forwards received multicast packets to TWAI/UI.
#pragma once

#include <cstddef>
#include <cstdint>

#include "lwip/ip_addr.h"
#include "lwip/netif.h"
#include "lwip/udp.h"
#include "mucore/hal/interfaces.hpp"

namespace twai_bridge {

class UdpDroneCanBridge {
 public:
  using RxUdpCanCb = void (*)(const mucore::hal::CanFrame& frame,
                              const uint8_t* raw_udp, size_t raw_len,
                              void* ctx);

  bool start(struct netif* nif, uint8_t mcast_bus, uint16_t port,
             RxUdpCanCb on_rx, void* ctx);
  void stop();

  // Transmit a bare Chapter 4.2 0x2934 UDP packet to 239.65.82.<bus>:57732.
  bool send_udp_packet(const uint8_t* udp_pkt, size_t udp_len);

 private:
  static void on_udp_recv(void* arg, struct udp_pcb* pcb, struct pbuf* p,
                          const ip_addr_t* addr, u16_t port);

  struct netif* netif_ = nullptr;
  struct udp_pcb* pcb_ = nullptr;
  ip4_addr_t mcast_ip_{};
  uint16_t port_ = 57732U;
  RxUdpCanCb on_rx_ = nullptr;
  void* ctx_ = nullptr;
};

}  // namespace twai_bridge
