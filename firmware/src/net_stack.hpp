// Top-level lwIP NO_SYS networking stack binding WifiAp <-> lwIP netif,
// DHCP server (10.65.82.128..192), HTTP/WebSocket server (10.65.82.1:80),
// and DroneCAN Chapter 4.2 UDP multicast bridge (239.65.82.0:57732).
#pragma once

#include <cstddef>
#include <cstdint>

#include "dhcp_server.hpp"
#include "http_ws_server.hpp"
#include "lwip/netif.h"
#include "lwip/udp.h"
#include "udp_dronecan.hpp"
#include "wifi_ap.hpp"

namespace twai_bridge {

class NetStack {
 public:
  struct Callbacks {
    HttpWsServer::FormatStatusFn format_status = nullptr;
    HttpWsServer::ApplyConfigFn apply_config = nullptr;
    HttpWsServer::CanEnvelopeFn on_ws_can_envelope = nullptr;
    UdpDroneCanBridge::RxUdpCanCb on_udp_can = nullptr;
    void* ctx = nullptr;
  };

  bool init(WifiAp& ap, const uint8_t ap_ip[4], const uint8_t netmask[4],
            uint8_t dhcp_start, uint8_t dhcp_end, uint8_t mcast_bus,
            uint16_t udp_port, uint16_t http_port, const Callbacks& cb);

  void poll(uint64_t now_us);

  void broadcast_ws_text(const char* json, size_t len, int exclude_slot = -1) {
    http_ws_.broadcast_ws_text(json, len, exclude_slot);
  }
  void broadcast_ws_binary(const uint8_t* env, size_t len,
                           int exclude_slot = -1) {
    http_ws_.broadcast_ws_binary(env, len, exclude_slot, now_us_);
  }
  void flush_ws_batches(bool force = false) {
    http_ws_.flush_ws_batches(now_us_, force);
  }
  bool send_udp_dronecan(const uint8_t* udp_pkt, size_t udp_len);
  bool has_mcast_subscriber() const {
    return mcast_sub_until_us_ > now_us_ && ap_ != nullptr &&
           ap_->authorized_client_count() > 0U;
  }
  void note_mcast_subscriber() {
    mcast_sub_until_us_ = now_us_ + kMcastSubLeaseUs;
  }

  size_t ws_client_count() const { return http_ws_.ws_client_count(); }
  uint32_t http_req_count() const { return http_ws_.http_req_count(); }
  uint32_t http_asset_bytes_tx() const { return http_ws_.http_asset_bytes_tx(); }
  uint32_t ws_rx_count() const { return http_ws_.ws_rx_count(); }
  uint32_t ws_tx_count() const { return http_ws_.ws_tx_count(); }
  uint32_t dhcp_rx_count() const { return dhcp_rx_count_; }
  uint32_t dhcp_tx_count() const { return dhcp_tx_count_; }
  size_t dhcp_lease_count() const {
    return dhcp_core_.active_lease_count(
        static_cast<uint32_t>(now_us_ / 1000000ULL));
  }

 private:
  static err_t netif_init_cb(struct netif* nif);
  static err_t netif_output_cb(struct netif* nif, struct pbuf* p,
                               const ip4_addr_t* ipaddr);
  static err_t netif_linkoutput_cb(struct netif* nif, struct pbuf* p);
  static err_t netif_igmp_mac_filter(struct netif* nif,
                                     const ip4_addr_t* group,
                                     enum netif_mac_filter_action action);
  static void on_dhcp_udp_recv(void* arg, struct udp_pcb* pcb, struct pbuf* p,
                               const ip_addr_t* addr, u16_t port);

  static constexpr uint64_t kMcastSubLeaseUs = 90000000ULL;    // 90 s
  static constexpr uint64_t kIgmpQueryIntervalUs = 30000000ULL;  // 30 s

  void snoop_igmp(const uint8_t* eth, size_t len, uint64_t now_us);
  void send_igmp_general_query();

  WifiAp* ap_ = nullptr;
  struct netif netif_{};
  struct udp_pcb* dhcp_pcb_ = nullptr;
  DhcpServerCore dhcp_core_{};
  HttpWsServer http_ws_{};
  UdpDroneCanBridge udp_bridge_{};
  uint8_t mcast_group_ip_[4]{239, 65, 82, 0};
  uint64_t mcast_sub_until_us_ = 0ULL;
  uint64_t last_igmp_query_us_ = 0ULL;
  uint64_t now_us_ = 0ULL;
  uint32_t dhcp_rx_count_ = 0U;
  uint32_t dhcp_tx_count_ = 0U;
  bool has_tx_dst_mac_override_ = false;
  uint8_t tx_dst_mac_override_[6]{};
  uint8_t rx_eth_scratch_[WifiAp::kMaxEthFrameBytes]{};
  uint8_t tx_eth_scratch_[WifiAp::kMaxEthFrameBytes]{};
  uint8_t dhcp_reply_buf_[360]{};
};

}  // namespace twai_bridge
