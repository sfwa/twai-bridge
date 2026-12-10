// Zero-heap RFC 2131 IPv4 DHCP server allocating addresses strictly within
// 10.65.82.128 .. 10.65.82.192 (configurable via board_config.hpp) for the
// TWAI-Bridge Wi-Fi SoftAP.
#pragma once

#include <cstddef>
#include <cstdint>

namespace twai_bridge {

class DhcpServerCore {
 public:
  static constexpr size_t kMaxLeases = 16U;
  static constexpr uint32_t kDefaultLeaseSec = 3600U;
  static constexpr uint32_t kDeclineHoldSec = 60U;

  void init(const uint8_t server_ip[4], const uint8_t netmask[4],
            uint8_t pool_start_octet, uint8_t pool_end_octet);

  // Process an incoming DHCP client packet (UDP port 67).
  // If a reply should be sent (UDP port 68, broadcast 255.255.255.255 or
  // unicast), writes reply into `out` and returns byte length (> 0).
  size_t process_packet(const uint8_t* req, size_t req_len, uint32_t now_sec,
                        uint8_t* out, size_t out_cap);

  size_t active_lease_count(uint32_t now_sec) const;

 private:
  struct Lease {
    bool used = false;
    bool declined = false;
    uint8_t mac[6]{};
    uint8_t octet = 0U;
    uint32_t expiry_sec = 0U;
  };

  int find_lease_by_mac(const uint8_t mac[6]) const;
  int find_lease_by_octet(uint8_t octet, uint32_t now_sec) const;
  uint8_t allocate_octet(const uint8_t mac[6], uint8_t requested_octet,
                         uint32_t now_sec);
  bool assign_lease(const uint8_t mac[6], uint8_t octet, uint32_t now_sec);
  void record_decline(uint8_t octet, uint32_t now_sec);

  uint8_t server_ip_[4]{10, 65, 82, 1};
  uint8_t netmask_[4]{255, 255, 255, 0};
  uint8_t pool_start_ = 128U;
  uint8_t pool_end_ = 192U;
  Lease leases_[kMaxLeases]{};
};

}  // namespace twai_bridge
