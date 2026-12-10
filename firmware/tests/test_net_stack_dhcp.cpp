// End-to-end host integration test: WifiSta <-> WifiAp <-> real lwIP 2.2.0 NetStack.
// Verifies:
//   - WPA2-PSK 4-way handshake + AES-CCMP PTK/GTK
//   - DHCPDISCOVER (0.0.0.0:68 -> 255.255.255.255:67) accepted by lwIP ip4_input
//   - RFC 2131 unicast L2/L3 DHCPOFFER & DHCPACK (flags=0x0000, PTK)
//   - RFC 2131 broadcast L2/L3 DHCPOFFER (flags=0x8000, GTK)
//   - ARP resolution & ICMP Echo Reply (ping 10.65.82.1)
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <deque>
#include <vector>

#include "board_config.hpp"
#include "mucore/hal/wifi.hpp"
#include "mucore/wifi/sta.hpp"
#include "net_stack.hpp"
#include "wifi_ap.hpp"

namespace {
uint64_t g_test_now_us = 1000000ULL;
}  // namespace

namespace mucore::platform {
uint64_t time_us() { return g_test_now_us; }
}  // namespace mucore::platform

namespace {

using namespace twai_bridge;

struct AirPacket {
  uint8_t channel;
  std::vector<uint8_t> mpdu;
};

class MockWifiMac final : public mucore::hal::WifiMac {
 public:
  MockWifiMac* peer = nullptr;

  bool open(const uint8_t mac_addr[6]) override {
    std::memcpy(mac_, mac_addr, 6U);
    open_ = true;
    return true;
  }
  void close() override { open_ = false; }
  bool is_open() const override { return open_; }
  bool set_channel(uint8_t ch, uint8_t) override {
    channel_ = ch;
    return true;
  }
  uint8_t channel() const override { return channel_; }
  void set_bssid_filter(const uint8_t*, bool) override {}
  void set_scan_filter(bool, bool) override {}

  bool transmit(const uint8_t* mpdu, size_t len, mucore::hal::WifiTxRate,
                bool) override {
    if (!open_) return false;
    if (peer != nullptr && peer->open_ && peer->channel_ == channel_) {
      peer->rx_q_.push_back(
          AirPacket{channel_, std::vector<uint8_t>(mpdu, mpdu + len)});
    }
    return true;
  }

  size_t receive(uint8_t* out, size_t max_len,
                 mucore::hal::WifiRxMeta& meta) override {
    if (!open_ || rx_q_.empty()) return 0U;
    AirPacket pkt = std::move(rx_q_.front());
    rx_q_.pop_front();
    const size_t n = pkt.mpdu.size() < max_len ? pkt.mpdu.size() : max_len;
    std::memcpy(out, pkt.mpdu.data(), n);
    meta = mucore::hal::WifiRxMeta{};
    meta.channel = pkt.channel;
    meta.rssi_dbm = -40;
    return n;
  }

 private:
  bool open_ = false;
  uint8_t channel_ = 1U;
  uint8_t mac_[6]{};
  std::deque<AirPacket> rx_q_;
};

uint16_t inet_checksum(const uint8_t* data, size_t len) {
  uint32_t sum = 0U;
  for (size_t i = 0U; i + 1U < len; i += 2U) {
    sum += (static_cast<uint32_t>(data[i]) << 8) | data[i + 1U];
  }
  if ((len & 1U) != 0U) {
    sum += static_cast<uint32_t>(data[len - 1U]) << 8;
  }
  while ((sum >> 16) != 0U) {
    sum = (sum & 0xFFFFU) + (sum >> 16);
  }
  return static_cast<uint16_t>(~sum & 0xFFFFU);
}

std::vector<uint8_t> build_eth_ipv4_udp(const uint8_t dst_mac[6],
                                        const uint8_t src_mac[6],
                                        const uint8_t src_ip[4],
                                        const uint8_t dst_ip[4],
                                        uint16_t src_port, uint16_t dst_port,
                                        const std::vector<uint8_t>& payload) {
  const size_t udp_len = 8U + payload.size();
  const size_t ip_len = 20U + udp_len;
  std::vector<uint8_t> f(14U + ip_len, 0U);

  std::memcpy(f.data(), dst_mac, 6U);
  std::memcpy(f.data() + 6U, src_mac, 6U);
  f[12] = 0x08U;
  f[13] = 0x00U;

  uint8_t* ip = f.data() + 14U;
  ip[0] = 0x45U;
  ip[2] = static_cast<uint8_t>((ip_len >> 8) & 0xFFU);
  ip[3] = static_cast<uint8_t>(ip_len & 0xFFU);
  ip[8] = 64U;
  ip[9] = 17U;  // UDP
  std::memcpy(ip + 12U, src_ip, 4U);
  std::memcpy(ip + 16U, dst_ip, 4U);
  const uint16_t ip_csum = inet_checksum(ip, 20U);
  ip[10] = static_cast<uint8_t>((ip_csum >> 8) & 0xFFU);
  ip[11] = static_cast<uint8_t>(ip_csum & 0xFFU);

  uint8_t* udp = ip + 20U;
  udp[0] = static_cast<uint8_t>((src_port >> 8) & 0xFFU);
  udp[1] = static_cast<uint8_t>(src_port & 0xFFU);
  udp[2] = static_cast<uint8_t>((dst_port >> 8) & 0xFFU);
  udp[3] = static_cast<uint8_t>(dst_port & 0xFFU);
  udp[4] = static_cast<uint8_t>((udp_len >> 8) & 0xFFU);
  udp[5] = static_cast<uint8_t>(udp_len & 0xFFU);
  std::memcpy(udp + 8U, payload.data(), payload.size());

  // Compute UDP checksum over IPv4 pseudo-header + UDP datagram.
  std::vector<uint8_t> pseudo(12U + udp_len, 0U);
  std::memcpy(pseudo.data(), src_ip, 4U);
  std::memcpy(pseudo.data() + 4U, dst_ip, 4U);
  pseudo[9] = 17U;
  pseudo[10] = static_cast<uint8_t>((udp_len >> 8) & 0xFFU);
  pseudo[11] = static_cast<uint8_t>(udp_len & 0xFFU);
  std::memcpy(pseudo.data() + 12U, udp, udp_len);
  uint16_t udp_csum = inet_checksum(pseudo.data(), pseudo.size());
  if (udp_csum == 0U) udp_csum = 0xFFFFU;
  udp[6] = static_cast<uint8_t>((udp_csum >> 8) & 0xFFU);
  udp[7] = static_cast<uint8_t>(udp_csum & 0xFFU);
  return f;
}

std::vector<uint8_t> make_dhcp_payload(uint8_t msg_type, const uint8_t mac[6],
                                       uint16_t flags, uint32_t xid,
                                       const uint8_t* req_ip,
                                       const uint8_t* srv_id) {
  std::vector<uint8_t> p(300U, 0U);
  p[0] = 1U;  // BOOTREQUEST
  p[1] = 1U;  // Ethernet
  p[2] = 6U;  // MAC len
  p[4] = static_cast<uint8_t>((xid >> 24) & 0xFFU);
  p[5] = static_cast<uint8_t>((xid >> 16) & 0xFFU);
  p[6] = static_cast<uint8_t>((xid >> 8) & 0xFFU);
  p[7] = static_cast<uint8_t>(xid & 0xFFU);
  p[10] = static_cast<uint8_t>((flags >> 8) & 0xFFU);
  p[11] = static_cast<uint8_t>(flags & 0xFFU);
  std::memcpy(p.data() + 28U, mac, 6U);
  p[236] = 99U;
  p[237] = 130U;
  p[238] = 83U;
  p[239] = 99U;
  size_t pos = 240U;
  p[pos++] = 53U;
  p[pos++] = 1U;
  p[pos++] = msg_type;
  if (req_ip != nullptr) {
    p[pos++] = 50U;
    p[pos++] = 4U;
    std::memcpy(p.data() + pos, req_ip, 4U);
    pos += 4U;
  }
  if (srv_id != nullptr) {
    p[pos++] = 54U;
    p[pos++] = 4U;
    std::memcpy(p.data() + pos, srv_id, 4U);
    pos += 4U;
  }
  p[pos++] = 255U;
  return p;
}

}  // namespace

int main() {
  std::printf("Running end-to-end WifiSta <-> WifiAp <-> lwIP DHCP/ARP/ICMP test...\n");

  MockWifiMac ap_hw;
  MockWifiMac sta_hw;
  ap_hw.peer = &sta_hw;
  sta_hw.peer = &ap_hw;

  const uint8_t ap_mac[6] = {0x1E, 0xDB, 0xD4, 0xF1, 0x16, 0x50};
  const uint8_t sta_mac[6] = {0x02, 0xAA, 0xBB, 0xCC, 0xDD, 0xEE};
  const uint8_t bcast_mac[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
  const uint8_t zero_ip[4] = {0, 0, 0, 0};
  const uint8_t bcast_ip[4] = {255, 255, 255, 255};

  WifiAp ap(ap_hw);
  ApConfig ap_cfg{};
  ap_cfg.ssid = "twai-bridge F11650";
  ap_cfg.passphrase = "twai-f11650";
  ap_cfg.channel = 6U;
  assert(ap.start(ap_mac, ap_cfg, g_test_now_us));

  NetStack net;
  NetStack::Callbacks cb{};
  assert(net.init(ap, board::kApIp, board::kApNetmask, board::kDhcpPoolStart,
                  board::kDhcpPoolEnd, board::kDroneCanMcastBus,
                  board::kDroneCanUdpPort, board::kHttpPort, cb));

  mucore::wifi::WifiSta sta(sta_hw);
  assert(sta.init(sta_mac));
  mucore::wifi::StaConfig sta_cfg{};
  sta_cfg.ssid = "twai-bridge F11650";
  sta_cfg.passphrase = "twai-f11650";
  sta_cfg.channel = 6U;
  assert(sta.connect(sta_cfg, g_test_now_us));

  for (int i = 0; i < 100 && (!sta.is_connected() || ap.authorized_client_count() != 1U);
       i++) {
    g_test_now_us += 20000ULL;
    net.poll(g_test_now_us);
    sta.poll(g_test_now_us);
  }
  assert(sta.is_connected());
  assert(ap.authorized_client_count() == 1U);
  assert(ap.stats().handshakes_ok == 1U);

  auto pump = [&](int rounds) {
    for (int i = 0; i < rounds; i++) {
      g_test_now_us += 5000ULL;
      net.poll(g_test_now_us);
      sta.poll(g_test_now_us);
    }
  };

  auto wait_eth = [&](uint8_t out[1600], uint16_t want_ethertype,
                      uint8_t want_ip_proto = 0U) -> size_t {
    for (int i = 0; i < 40; i++) {
      pump(1);
      while (true) {
        const size_t n = sta.recv_eth(out, 1600U);
        if (n == 0U) break;
        if (n < 14U) continue;
        const uint16_t et =
            static_cast<uint16_t>((static_cast<uint16_t>(out[12]) << 8) | out[13]);
        if (et != want_ethertype) continue;
        if (want_ethertype == 0x0800U && want_ip_proto != 0U) {
          if (n < 34U || out[23] != want_ip_proto) continue;
        }
        return n;
      }
    }
    return 0U;
  };

  // 1) DHCPDISCOVER (0.0.0.0:68 -> 255.255.255.255:67, flags=0x0000 -> unicast OFFER)
  auto disc = make_dhcp_payload(1U, sta_mac, 0x0000U, 0x12345678U, nullptr, nullptr);
  auto disc_eth = build_eth_ipv4_udp(bcast_mac, sta_mac, zero_ip, bcast_ip, 68U,
                                     67U, disc);
  assert(sta.send_eth(disc_eth.data(), disc_eth.size()));

  uint8_t rx[1600]{};
  const size_t offer_n = wait_eth(rx, 0x0800U, 17U);
  assert(offer_n >= 14U + 20U + 8U + 300U);
  assert(net.dhcp_rx_count() == 1U);
  assert(net.dhcp_tx_count() == 1U);
  // L2 destination MUST be unicast sta_mac (PTK + 802.11 ACK)!
  assert(std::memcmp(rx, sta_mac, 6U) == 0);
  assert(std::memcmp(rx + 6U, ap_mac, 6U) == 0);
  // IP src = 10.65.82.1, IP dst = offered yiaddr (10.65.82.128..192)
  assert(std::memcmp(rx + 14U + 12U, board::kApIp, 4U) == 0);
  const uint8_t* offer_dhcp = rx + 14U + 20U + 8U;
  assert(offer_dhcp[0] == 2U);  // BOOTREPLY
  assert(offer_dhcp[4] == 0x12U && offer_dhcp[7] == 0x78U);
  const uint8_t offered_ip[4] = {offer_dhcp[16], offer_dhcp[17], offer_dhcp[18],
                                 offer_dhcp[19]};
  assert(offered_ip[0] == 10U && offered_ip[1] == 65U && offered_ip[2] == 82U);
  assert(offered_ip[3] >= 128U && offered_ip[3] <= 192U);
  assert(std::memcmp(rx + 14U + 16U, offered_ip, 4U) == 0);
  assert(offer_dhcp[240] == 53U && offer_dhcp[242] == 2U);  // DHCPOFFER
  // Verify IPv4 header checksum is valid
  assert(inet_checksum(rx + 14U, 20U) == 0U);
  std::printf("  PASS  DHCPDISCOVER (0.0.0.0 -> 255.255.255.255) -> unicast L2 DHCPOFFER (%u.%u.%u.%u)\n",
              offered_ip[0], offered_ip[1], offered_ip[2], offered_ip[3]);

  // 2) DHCPREQUEST (0.0.0.0:68 -> 255.255.255.255:67, flags=0x0000 -> unicast ACK)
  auto req = make_dhcp_payload(3U, sta_mac, 0x0000U, 0x12345678U, offered_ip,
                               board::kApIp);
  auto req_eth =
      build_eth_ipv4_udp(bcast_mac, sta_mac, zero_ip, bcast_ip, 68U, 67U, req);
  assert(sta.send_eth(req_eth.data(), req_eth.size()));

  const size_t ack_n = wait_eth(rx, 0x0800U, 17U);
  assert(ack_n >= 14U + 20U + 8U + 300U);
  assert(net.dhcp_rx_count() == 2U);
  assert(net.dhcp_tx_count() == 2U);
  assert(net.dhcp_lease_count() == 1U);
  assert(std::memcmp(rx, sta_mac, 6U) == 0);
  const uint8_t* ack_dhcp = rx + 14U + 20U + 8U;
  assert(ack_dhcp[240] == 53U && ack_dhcp[242] == 5U);  // DHCPACK
  assert(std::memcmp(ack_dhcp + 16U, offered_ip, 4U) == 0);
  std::printf("  PASS  DHCPREQUEST -> unicast L2 DHCPACK (active leases = %zu)\n",
              net.dhcp_lease_count());

  // 3) DHCPDISCOVER with Broadcast flag 0x8000 -> broadcast L2/L3 OFFER via GTK
  auto bdisc =
      make_dhcp_payload(1U, sta_mac, 0x8000U, 0xCAFEBABEU, nullptr, nullptr);
  auto bdisc_eth = build_eth_ipv4_udp(bcast_mac, sta_mac, zero_ip, bcast_ip,
                                      68U, 67U, bdisc);
  assert(sta.send_eth(bdisc_eth.data(), bdisc_eth.size()));

  const size_t boffer_n = wait_eth(rx, 0x0800U, 17U);
  assert(boffer_n >= 14U + 20U + 8U + 300U);
  assert(std::memcmp(rx, bcast_mac, 6U) == 0);
  assert(std::memcmp(rx + 14U + 16U, bcast_ip, 4U) == 0);
  const uint8_t* boffer_dhcp = rx + 14U + 20U + 8U;
  assert(boffer_dhcp[240] == 53U && boffer_dhcp[242] == 2U);
  std::printf("  PASS  DHCPDISCOVER (Broadcast flag 0x8000) -> broadcast GTK DHCPOFFER\n");

  // 4) ARP Request for 10.65.82.1 -> ARP Reply from ap_mac
  uint8_t arp[42]{};
  std::memcpy(arp, bcast_mac, 6U);
  std::memcpy(arp + 6U, sta_mac, 6U);
  arp[12] = 0x08U;
  arp[13] = 0x06U;  // ARP
  arp[15] = 1U;     // Ethernet
  arp[16] = 0x08U;  // IPv4
  arp[18] = 6U;
  arp[19] = 4U;
  arp[21] = 1U;     // REQUEST
  std::memcpy(arp + 22U, sta_mac, 6U);
  std::memcpy(arp + 28U, offered_ip, 4U);
  std::memcpy(arp + 38U, board::kApIp, 4U);
  assert(sta.send_eth(arp, sizeof(arp)));

  const size_t arp_n = wait_eth(rx, 0x0806U);
  assert(arp_n >= 42U);
  assert(rx[21] == 2U);  // ARP REPLY
  assert(std::memcmp(rx + 22U, ap_mac, 6U) == 0);
  assert(std::memcmp(rx + 28U, board::kApIp, 4U) == 0);
  std::printf("  PASS  ARP Request for 10.65.82.1 -> ARP Reply\n");

  // 5) ICMP Echo Request (ping 10.65.82.1) -> ICMP Echo Reply
  std::vector<uint8_t> ping(14U + 20U + 12U, 0U);
  std::memcpy(ping.data(), ap_mac, 6U);
  std::memcpy(ping.data() + 6U, sta_mac, 6U);
  ping[12] = 0x08U;
  ping[13] = 0x00U;
  uint8_t* pip = ping.data() + 14U;
  pip[0] = 0x45U;
  pip[3] = 32U;
  pip[8] = 64U;
  pip[9] = 1U;  // ICMP
  std::memcpy(pip + 12U, offered_ip, 4U);
  std::memcpy(pip + 16U, board::kApIp, 4U);
  const uint16_t pip_cs = inet_checksum(pip, 20U);
  pip[10] = static_cast<uint8_t>((pip_cs >> 8) & 0xFFU);
  pip[11] = static_cast<uint8_t>(pip_cs & 0xFFU);
  uint8_t* icmp = pip + 20U;
  icmp[0] = 8U;  // Echo Request
  icmp[4] = 0x11U;
  icmp[5] = 0x22U;
  icmp[6] = 0x00U;
  icmp[7] = 0x01U;
  std::memcpy(icmp + 8U, "TWAI", 4U);
  const uint16_t icmp_cs = inet_checksum(icmp, 12U);
  icmp[2] = static_cast<uint8_t>((icmp_cs >> 8) & 0xFFU);
  icmp[3] = static_cast<uint8_t>(icmp_cs & 0xFFU);
  assert(sta.send_eth(ping.data(), ping.size()));

  const size_t pong_n = wait_eth(rx, 0x0800U, 1U);
  assert(pong_n >= 14U + 20U + 12U);
  assert(rx[14U + 20U] == 0U);  // Echo Reply
  assert(std::memcmp(rx + 14U + 20U + 8U, "TWAI", 4U) == 0);
  std::printf("  PASS  ICMP Echo Request (ping 10.65.82.1) -> ICMP Echo Reply\n");

  std::printf("All end-to-end lwIP DHCP/ARP/ICMP integration tests passed!\n");
  return 0;
}
