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
#include <string>
#include <vector>

#include "board_config.hpp"
#include "bridge_config.hpp"
#include "mucore/hal/wifi.hpp"
#include "mucore/wifi/sta.hpp"
#include "net_stack.hpp"
#include "web_assets.h"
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
                bool wait_for_ack) override {
    if (!open_) return false;
    if (wait_for_ack && fail_every_n > 0U && (++ack_tx_seq % fail_every_n) == 0U) {
      tx_fail_++;
      return true;
    }
    tx_done_++;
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

  uint32_t tx_done_count() const override { return tx_done_; }
  uint32_t tx_fail_count() const override { return tx_fail_; }
  uint32_t fail_every_n = 0U;
  uint32_t ack_tx_seq = 0U;

 private:
  bool open_ = false;
  uint8_t channel_ = 1U;
  uint8_t mac_[6]{};
  uint32_t tx_done_ = 0U;
  uint32_t tx_fail_ = 0U;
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

bool verify_ipv4_tcp_checksum(const uint8_t* eth, size_t n) {
  if (n < 54U) return false;
  const uint8_t* ip = eth + 14U;
  const size_t ihl = static_cast<size_t>(ip[0] & 0x0FU) * 4U;
  if (ihl < 20U || 14U + ihl > n) return false;
  if (inet_checksum(ip, ihl) != 0U) return false;
  const uint16_t ip_tot =
      static_cast<uint16_t>((static_cast<uint16_t>(ip[2]) << 8) | ip[3]);
  if (ip_tot < ihl + 20U || 14U + ip_tot > n) return false;
  const size_t tcp_len = ip_tot - ihl;
  std::vector<uint8_t> pseudo(12U + tcp_len, 0U);
  std::memcpy(pseudo.data(), ip + 12U, 4U);
  std::memcpy(pseudo.data() + 4U, ip + 16U, 4U);
  pseudo[9] = 6U;
  pseudo[10] = static_cast<uint8_t>((tcp_len >> 8) & 0xFFU);
  pseudo[11] = static_cast<uint8_t>(tcp_len & 0xFFU);
  std::memcpy(pseudo.data() + 12U, ip + ihl, tcp_len);
  return inet_checksum(pseudo.data(), pseudo.size()) == 0U;
}

std::vector<uint8_t> build_eth_ipv4_tcp(const uint8_t dst_mac[6],
                                        const uint8_t src_mac[6],
                                        const uint8_t src_ip[4],
                                        const uint8_t dst_ip[4],
                                        uint16_t src_port, uint16_t dst_port,
                                        uint32_t seq, uint32_t ack,
                                        uint8_t flags, uint16_t win,
                                        const uint8_t* payload,
                                        size_t payload_len,
                                        uint16_t mss_opt = 0U) {
  const size_t opt_len = (mss_opt > 0U) ? 4U : 0U;
  const size_t th_len = 20U + opt_len;
  const size_t tcp_len = th_len + payload_len;
  const size_t ip_len = 20U + tcp_len;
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
  ip[9] = 6U;  // TCP
  std::memcpy(ip + 12U, src_ip, 4U);
  std::memcpy(ip + 16U, dst_ip, 4U);
  const uint16_t ip_csum = inet_checksum(ip, 20U);
  ip[10] = static_cast<uint8_t>((ip_csum >> 8) & 0xFFU);
  ip[11] = static_cast<uint8_t>(ip_csum & 0xFFU);

  uint8_t* tcp = ip + 20U;
  tcp[0] = static_cast<uint8_t>((src_port >> 8) & 0xFFU);
  tcp[1] = static_cast<uint8_t>(src_port & 0xFFU);
  tcp[2] = static_cast<uint8_t>((dst_port >> 8) & 0xFFU);
  tcp[3] = static_cast<uint8_t>(dst_port & 0xFFU);
  tcp[4] = static_cast<uint8_t>((seq >> 24) & 0xFFU);
  tcp[5] = static_cast<uint8_t>((seq >> 16) & 0xFFU);
  tcp[6] = static_cast<uint8_t>((seq >> 8) & 0xFFU);
  tcp[7] = static_cast<uint8_t>(seq & 0xFFU);
  tcp[8] = static_cast<uint8_t>((ack >> 24) & 0xFFU);
  tcp[9] = static_cast<uint8_t>((ack >> 16) & 0xFFU);
  tcp[10] = static_cast<uint8_t>((ack >> 8) & 0xFFU);
  tcp[11] = static_cast<uint8_t>(ack & 0xFFU);
  tcp[12] = static_cast<uint8_t>((th_len / 4U) << 4);
  tcp[13] = flags;
  tcp[14] = static_cast<uint8_t>((win >> 8) & 0xFFU);
  tcp[15] = static_cast<uint8_t>(win & 0xFFU);
  if (mss_opt > 0U) {
    tcp[20] = 2U;  // MSS option kind
    tcp[21] = 4U;  // length
    tcp[22] = static_cast<uint8_t>((mss_opt >> 8) & 0xFFU);
    tcp[23] = static_cast<uint8_t>(mss_opt & 0xFFU);
  }
  if (payload_len > 0U && payload != nullptr) {
    std::memcpy(tcp + th_len, payload, payload_len);
  }

  std::vector<uint8_t> pseudo(12U + tcp_len, 0U);
  std::memcpy(pseudo.data(), src_ip, 4U);
  std::memcpy(pseudo.data() + 4U, dst_ip, 4U);
  pseudo[9] = 6U;
  pseudo[10] = static_cast<uint8_t>((tcp_len >> 8) & 0xFFU);
  pseudo[11] = static_cast<uint8_t>(tcp_len & 0xFFU);
  std::memcpy(pseudo.data() + 12U, tcp, tcp_len);
  const uint16_t tcp_csum = inet_checksum(pseudo.data(), pseudo.size());
  tcp[16] = static_cast<uint8_t>((tcp_csum >> 8) & 0xFFU);
  tcp[17] = static_cast<uint8_t>(tcp_csum & 0xFFU);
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
  cb.format_status = [](char* out, size_t cap, void*) -> size_t {
    const char* s = "{\"type\":\"status\",\"ok\":true}";
    const size_t n = std::strlen(s);
    if (n + 1U > cap) return 0U;
    std::memcpy(out, s, n + 1U);
    return n;
  };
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

  auto wait_tcp = [&](uint8_t out[1600], uint16_t want_dst_port) -> size_t {
    for (int i = 0; i < 40; i++) {
      pump(1);
      while (true) {
        const size_t n = sta.recv_eth(out, 1600U);
        if (n == 0U) break;
        if (n < 54U || out[12] != 0x08U || out[13] != 0x00U || out[23] != 6U) {
          continue;
        }
        const uint16_t dp =
            static_cast<uint16_t>((static_cast<uint16_t>(out[36]) << 8) | out[37]);
        if (dp == want_dst_port) return n;
      }
    }
    return 0U;
  };

  // 6) Full 112 KiB HTTP GET / download over TCP (validates flash streaming,
  //    exact gzip bytes, IPv4+TCP checksums on every segment, and graceful FIN)
  //    tested at both MSS=1460 (browser Wi-Fi) and MSS=536 (RFC minimum + loss).
  auto run_http_get_test = [&](uint16_t cport, uint16_t mss_opt,
                               const char* label) {
    uint32_t cseq = 0x10000001U + cport;
    auto syn = build_eth_ipv4_tcp(ap_mac, sta_mac, offered_ip, board::kApIp,
                                  cport, 80U, cseq, 0U, 0x02U /*SYN*/, 16384U,
                                  nullptr, 0U, mss_opt);
    assert(sta.send_eth(syn.data(), syn.size()));
    const size_t sa_n = wait_tcp(rx, cport);
    assert(sa_n >= 14U + 40U);
    assert(verify_ipv4_tcp_checksum(rx, sa_n));
    const uint8_t* sa_tcp = rx + 14U + 20U;
    assert((sa_tcp[13] & 0x12U) == 0x12U);  // SYN+ACK
    const uint32_t sseq0 = (static_cast<uint32_t>(sa_tcp[4]) << 24) |
                           (static_cast<uint32_t>(sa_tcp[5]) << 16) |
                           (static_cast<uint32_t>(sa_tcp[6]) << 8) | sa_tcp[7];
    cseq++;
    uint32_t sack = sseq0 + 1U;
    const char* http_req =
        "GET / HTTP/1.1\r\n"
        "Host: 10.65.82.1\r\n"
        "User-Agent: Mozilla/5.0 (Macintosh; Intel Mac OS X 10_15_7)\r\n"
        "Accept: text/html,application/xhtml+xml\r\n"
        "Accept-Encoding: gzip, deflate\r\n"
        "Connection: keep-alive\r\n\r\n";
    auto req_pkt = build_eth_ipv4_tcp(
        ap_mac, sta_mac, offered_ip, board::kApIp, cport, 80U, cseq, sack,
        0x18U /*PSH+ACK*/, 16384U, reinterpret_cast<const uint8_t*>(http_req),
        std::strlen(http_req));
    cseq += static_cast<uint32_t>(std::strlen(http_req));
    assert(sta.send_eth(req_pkt.data(), req_pkt.size()));

    std::vector<uint8_t> http_stream;
    bool got_fin = false;
    size_t rx_segs = 0U;
    size_t ooo_segs = 0U;
    int last_prog = 0;
    for (int iter = 0; iter < 3000 && !got_fin; iter++) {
      pump(1);
      bool need_ack = false;
      int dup_acks_to_send = 0;
      while (true) {
        const size_t n = sta.recv_eth(rx, sizeof(rx));
        if (n == 0U) break;
        if (n < 54U || rx[12] != 0x08U || rx[13] != 0x00U || rx[23] != 6U) {
          continue;
        }
        const uint8_t* tcp = rx + 14U + 20U;
        const uint16_t dst_p =
            static_cast<uint16_t>((static_cast<uint16_t>(tcp[2]) << 8) | tcp[3]);
        if (dst_p != cport) continue;
        assert(verify_ipv4_tcp_checksum(rx, n));
        assert((tcp[13] & 0x04U) == 0U);  // Must NOT receive RST!
        rx_segs++;
        const uint16_t ip_tot =
            static_cast<uint16_t>((static_cast<uint16_t>(rx[16]) << 8) | rx[17]);
        const size_t thlen = static_cast<size_t>((tcp[12] >> 4) & 0x0FU) * 4U;
        const size_t dlen =
            (ip_tot > 20U + thlen) ? static_cast<size_t>(ip_tot - 20U - thlen) : 0U;
        const uint32_t seg_seq = (static_cast<uint32_t>(tcp[4]) << 24) |
                                 (static_cast<uint32_t>(tcp[5]) << 16) |
                                 (static_cast<uint32_t>(tcp[6]) << 8) | tcp[7];
        if (seg_seq == sack && dlen > 0U) {
          http_stream.insert(http_stream.end(), tcp + thlen, tcp + thlen + dlen);
          sack += static_cast<uint32_t>(dlen);
          last_prog = iter;
          need_ack = true;
        } else if (dlen > 0U && seg_seq > sack) {
          ooo_segs++;
          dup_acks_to_send++;
        }
        if ((tcp[13] & 0x01U) != 0U && seg_seq + dlen == sack) {
          sack++;
          got_fin = true;
          need_ack = true;
        }
      }
      if (need_ack) {
        auto ack_pkt = build_eth_ipv4_tcp(
            ap_mac, sta_mac, offered_ip, board::kApIp, cport, 80U, cseq, sack,
            got_fin ? 0x11U /*FIN+ACK*/ : 0x10U /*ACK*/, 16384U, nullptr, 0U);
        assert(sta.send_eth(ack_pkt.data(), ack_pkt.size()));
      }
      // RFC 5681: send one dupACK per out-of-order segment so fast retransmit triggers.
      for (int d = 0; d < dup_acks_to_send && !got_fin; d++) {
        auto dup = build_eth_ipv4_tcp(ap_mac, sta_mac, offered_ip, board::kApIp,
                                      cport, 80U, cseq, sack, 0x10U, 16384U,
                                      nullptr, 0U);
        assert(sta.send_eth(dup.data(), dup.size()));
      }
    }
    if (!got_fin) {
      std::printf("  DIAG HTTP GET / (%s): stream=%zu B (want ~%zu), rx_segs=%zu, ooo=%zu, last_prog=%d, ap_tx=%u, ap_rx=%u\n",
                  label, http_stream.size(), twai_web_index_html_gz_len + 189U,
                  rx_segs, ooo_segs, last_prog, ap.stats().data_tx, ap.stats().data_rx);
    }
    assert(got_fin);
    pump(4);
    const char* hdr_end = nullptr;
    for (size_t i = 0; i + 3U < http_stream.size(); i++) {
      if (http_stream[i] == '\r' && http_stream[i + 1U] == '\n' &&
          http_stream[i + 2U] == '\r' && http_stream[i + 3U] == '\n') {
        hdr_end = reinterpret_cast<const char*>(http_stream.data() + i + 4U);
        break;
      }
    }
    assert(hdr_end != nullptr);
    const size_t body_off =
        static_cast<size_t>(hdr_end - reinterpret_cast<const char*>(http_stream.data()));
    const size_t body_len = http_stream.size() - body_off;
    assert(body_len == twai_web_index_html_gz_len);
    assert(std::memcmp(http_stream.data() + body_off, twai_web_index_html_gz,
                       twai_web_index_html_gz_len) == 0);
    std::printf("  PASS  HTTP GET / [%s] full gzipped Web GUI (%zu B exact match + valid csums + FIN, segs=%zu ooo=%zu)\n",
                label, body_len, rx_segs, ooo_segs);
  };

  run_http_get_test(45001U, 1460U, "MSS=1460");
  // Simulate 25% hardware air TX failures (every 4th unicast TX fails):
  // WifiAp L2 retry must recover every single frame with ZERO TCP OOO!
  ap_hw.fail_every_n = 4U;
  run_http_get_test(45002U, 1448U, "MSS=1448+25%L2Loss");
  ap_hw.fail_every_n = 0U;
  assert(ap.stats().tx_retries >= 15U && ap.stats().tx_retry_drops == 0U);
  run_http_get_test(45003U, 0U, "MSS=536");

  // 7) WebSocket GET /ws upgrade -> 101 + initial status JSON + client get_status
  //    round-trip + Ping->Pong + server binary CAN broadcast
  {
    const uint16_t cport = 45010U;
    uint32_t cseq = 0x20000001U;
    auto syn = build_eth_ipv4_tcp(ap_mac, sta_mac, offered_ip, board::kApIp,
                                  cport, 80U, cseq, 0U, 0x02U, 16384U, nullptr,
                                  0U, 1460U);
    assert(sta.send_eth(syn.data(), syn.size()));
    const size_t sa_n = wait_tcp(rx, cport);
    assert(sa_n >= 54U);
    assert(verify_ipv4_tcp_checksum(rx, sa_n));
    const uint8_t* sa_tcp = rx + 34U;
    const uint32_t sseq0 = (static_cast<uint32_t>(sa_tcp[4]) << 24) |
                           (static_cast<uint32_t>(sa_tcp[5]) << 16) |
                           (static_cast<uint32_t>(sa_tcp[6]) << 8) | sa_tcp[7];
    cseq++;
    uint32_t sack = sseq0 + 1U;
    const char* ws_req =
        "GET /ws HTTP/1.1\r\n"
        "Host: 10.65.82.1\r\n"
        "Upgrade: websocket\r\n"
        "Connection: keep-alive, Upgrade\r\n"
        "Sec-WebSocket-Key: dGhlIHNhbXBsZSBub25jZQ==\r\n"
        "Sec-WebSocket-Extensions: permessage-deflate; client_max_window_bits\r\n"
        "Sec-WebSocket-Version: 13\r\n"
        "Origin: http://10.65.82.1\r\n\r\n";
    auto req_pkt = build_eth_ipv4_tcp(
        ap_mac, sta_mac, offered_ip, board::kApIp, cport, 80U, cseq, sack,
        0x18U, 16384U, reinterpret_cast<const uint8_t*>(ws_req),
        std::strlen(ws_req));
    cseq += static_cast<uint32_t>(std::strlen(ws_req));
    assert(sta.send_eth(req_pkt.data(), req_pkt.size()));

    auto drain_ws = [&](std::vector<uint8_t>& out, size_t min_bytes) {
      for (int iter = 0; iter < 40; iter++) {
        pump(1);
        bool ack = false;
        while (true) {
          const size_t n = sta.recv_eth(rx, sizeof(rx));
          if (n == 0U) break;
          if (n < 54U || rx[12] != 0x08U || rx[13] != 0x00U || rx[23] != 6U) {
            continue;
          }
          const uint8_t* tcp = rx + 34U;
          const uint16_t dst_p =
              static_cast<uint16_t>((static_cast<uint16_t>(tcp[2]) << 8) | tcp[3]);
          if (dst_p != cport) continue;
          assert(verify_ipv4_tcp_checksum(rx, n));
          const uint16_t ip_tot =
              static_cast<uint16_t>((static_cast<uint16_t>(rx[16]) << 8) | rx[17]);
          const size_t thlen = static_cast<size_t>((tcp[12] >> 4) & 0x0FU) * 4U;
          const size_t dlen =
              (ip_tot > 20U + thlen) ? static_cast<size_t>(ip_tot - 20U - thlen) : 0U;
          const uint32_t seg_seq = (static_cast<uint32_t>(tcp[4]) << 24) |
                                   (static_cast<uint32_t>(tcp[5]) << 16) |
                                   (static_cast<uint32_t>(tcp[6]) << 8) | tcp[7];
          if (dlen > 0U && seg_seq == sack) {
            out.insert(out.end(), tcp + thlen, tcp + thlen + dlen);
            sack += static_cast<uint32_t>(dlen);
            ack = true;
          }
        }
        if (ack) {
          auto ack_pkt = build_eth_ipv4_tcp(ap_mac, sta_mac, offered_ip,
                                            board::kApIp, cport, 80U, cseq,
                                            sack, 0x10U, 16384U, nullptr, 0U);
          assert(sta.send_eth(ack_pkt.data(), ack_pkt.size()));
        }
        if (out.size() >= min_bytes) break;
      }
    };

    std::vector<uint8_t> ws_stream;
    drain_ws(ws_stream, 150U);
    assert(net.ws_client_count() == 1U);
    std::string hdr_str(ws_stream.begin(), ws_stream.end());
    assert(hdr_str.find("HTTP/1.1 101 Switching Protocols") != std::string::npos);
    assert(hdr_str.find("s3pPLMBiTxaQ9kYGzzhZRbK+xOo=") != std::string::npos);
    assert(hdr_str.find("{\"type\":\"status\",\"ok\":true}") != std::string::npos);

    // Send masked client text frame: {"type":"get_status"}
    const char* get_st = "{\"type\":\"get_status\"}";
    const size_t gslen = std::strlen(get_st);
    const uint8_t mask[4] = {0x37U, 0xFAU, 0x21U, 0x3DU};
    std::vector<uint8_t> ws_tx(6U + gslen, 0U);
    ws_tx[0] = 0x81U;  // FIN + Text
    ws_tx[1] = static_cast<uint8_t>(0x80U | gslen);
    std::memcpy(ws_tx.data() + 2U, mask, 4U);
    for (size_t i = 0; i < gslen; i++) {
      ws_tx[6U + i] = static_cast<uint8_t>(get_st[i]) ^ mask[i & 3U];
    }
    auto gs_pkt = build_eth_ipv4_tcp(ap_mac, sta_mac, offered_ip, board::kApIp,
                                     cport, 80U, cseq, sack, 0x18U, 16384U,
                                     ws_tx.data(), ws_tx.size());
    cseq += static_cast<uint32_t>(ws_tx.size());
    assert(sta.send_eth(gs_pkt.data(), gs_pkt.size()));

    std::vector<uint8_t> ws_reply;
    drain_ws(ws_reply, 29U);
    assert(ws_reply.size() >= 29U);
    assert(ws_reply[0] == 0x81U);
    assert(net.ws_rx_count() == 1U);
    assert(net.ws_tx_count() == 2U);
    std::string reply_str(ws_reply.begin() + 2, ws_reply.end());
    assert(reply_str == "{\"type\":\"status\",\"ok\":true}");

    // Server broadcasts binary CAN envelope over WS
    const uint8_t fake_env[8] = {0x35U, 0x29U, 0x01U, 0x00U, 0xAAU, 0xBBU, 0xCCU, 0xDDU};
    net.broadcast_ws_binary(fake_env, sizeof(fake_env));
    std::vector<uint8_t> ws_bin;
    drain_ws(ws_bin, 10U);
    assert(ws_bin.size() == 10U);
    assert(ws_bin[0] == 0x82U && ws_bin[1] == 8U);
    assert(std::memcmp(ws_bin.data() + 2U, fake_env, sizeof(fake_env)) == 0);
    std::printf("  PASS  WebSocket GET /ws -> 101 + status + client get_status + binary broadcast\n");

    // 8) C2 Origin enforcement, H2 Content-Length rejection, and NET-16 HEAD
    auto run_http_once = [&](uint16_t port, const char* req_str) -> std::string {
      uint32_t s = 0x30000001U + port;
      auto syn_p = build_eth_ipv4_tcp(ap_mac, sta_mac, offered_ip, board::kApIp,
                                      port, 80U, s, 0U, 0x02U, 8192U, nullptr,
                                      0U, 1460U);
      assert(sta.send_eth(syn_p.data(), syn_p.size()));
      const size_t sn = wait_tcp(rx, port);
      assert(sn >= 54U);
      const uint8_t* t = rx + 34U;
      uint32_t a = ((static_cast<uint32_t>(t[4]) << 24) |
                    (static_cast<uint32_t>(t[5]) << 16) |
                    (static_cast<uint32_t>(t[6]) << 8) | t[7]) + 1U;
      s++;
      auto rp = build_eth_ipv4_tcp(ap_mac, sta_mac, offered_ip, board::kApIp,
                                   port, 80U, s, a, 0x18U, 8192U,
                                   reinterpret_cast<const uint8_t*>(req_str),
                                   std::strlen(req_str));
      s += static_cast<uint32_t>(std::strlen(req_str));
      assert(sta.send_eth(rp.data(), rp.size()));

      std::string resp;
      bool done = false;
      for (int iter = 0; iter < 60 && !done; iter++) {
        pump(1);
        bool ack = false;
        while (true) {
          const size_t n = sta.recv_eth(rx, sizeof(rx));
          if (n == 0U) break;
          if (n < 54U || rx[12] != 0x08U || rx[13] != 0x00U || rx[23] != 6U) {
            continue;
          }
          const uint8_t* tcp = rx + 34U;
          const uint16_t dp =
              static_cast<uint16_t>((static_cast<uint16_t>(tcp[2]) << 8) | tcp[3]);
          if (dp != port) continue;
          const uint16_t ip_tot =
              static_cast<uint16_t>((static_cast<uint16_t>(rx[16]) << 8) | rx[17]);
          const size_t thlen = static_cast<size_t>((tcp[12] >> 4) & 0x0FU) * 4U;
          const size_t dlen =
              (ip_tot > 20U + thlen) ? static_cast<size_t>(ip_tot - 20U - thlen) : 0U;
          const uint32_t seg_seq = (static_cast<uint32_t>(tcp[4]) << 24) |
                                   (static_cast<uint32_t>(tcp[5]) << 16) |
                                   (static_cast<uint32_t>(tcp[6]) << 8) | tcp[7];
          if (dlen > 0U && seg_seq == a) {
            resp.append(reinterpret_cast<const char*>(tcp + thlen), dlen);
            a += static_cast<uint32_t>(dlen);
            ack = true;
          }
          if ((tcp[13] & 0x01U) != 0U) {
            a++;
            done = true;
            ack = true;
          }
          if ((tcp[13] & 0x04U) != 0U) {
            done = true;
          }
        }
        if (ack) {
          auto apkt = build_eth_ipv4_tcp(ap_mac, sta_mac, offered_ip,
                                         board::kApIp, port, 80U, s, a,
                                         done ? 0x11U : 0x10U, 8192U, nullptr, 0U);
          assert(sta.send_eth(apkt.data(), apkt.size()));
        }
      }
      pump(2);
      return resp;
    };

    // 8a) Disallowed Origin on /ws -> 403 Forbidden (no upgrade)
    const std::string r_evil_ws = run_http_once(
        45020U,
        "GET /ws HTTP/1.1\r\n"
        "Host: 10.65.82.1\r\n"
        "Origin: https://evil.example\r\n"
        "Upgrade: websocket\r\n"
        "Connection: Upgrade\r\n"
        "Sec-WebSocket-Key: dGhlIHNhbXBsZSBub25jZQ==\r\n\r\n");
    assert(r_evil_ws.find("403 Forbidden") != std::string::npos);
    assert(r_evil_ws.find("Access-Control-Allow-Origin: *") == std::string::npos);
    assert(net.ws_client_count() == 1U);  // Still only the legitimate client

    // 8b) Allowed Origin https://twai-bridge.e76.ch on /api/status -> reflected CORS
    const std::string r_ok_cors = run_http_once(
        45021U,
        "GET /api/status HTTP/1.1\r\n"
        "Host: 10.65.82.1\r\n"
        "Origin: https://twai-bridge.e76.ch\r\n\r\n");
    assert(r_ok_cors.find("200 OK") != std::string::npos);
    assert(r_ok_cors.find("Access-Control-Allow-Origin: https://twai-bridge.e76.ch") !=
           std::string::npos);
    assert(r_ok_cors.find("Vary: Origin") != std::string::npos);
    assert(r_ok_cors.find("Access-Control-Allow-Origin: *") == std::string::npos);

    // 8c) H2: Content-Length integer overflow -> 400 Bad Request
    const std::string r_bad_cl = run_http_once(
        45022U,
        "POST /api/config HTTP/1.1\r\n"
        "Host: 10.65.82.1\r\n"
        "Origin: http://10.65.82.1\r\n"
        "Content-Length: 4294967295\r\n\r\n{}");
    assert(r_bad_cl.find("400 Bad Request") != std::string::npos);

    // 8d) NET-16: HEAD / returns headers with Content-Length and empty body
    const std::string r_head = run_http_once(
        45023U, "HEAD / HTTP/1.1\r\nHost: 10.65.82.1\r\n\r\n");
    assert(r_head.find("200 OK") != std::string::npos);
    assert(r_head.find("Content-Encoding: gzip") != std::string::npos);
    const size_t hsep = r_head.find("\r\n\r\n");
    assert(hsep != std::string::npos && hsep + 4U == r_head.size());
    std::printf("  PASS  HTTP C2 Origin allowlist, H2 Content-Length guard, NET-16 HEAD\n");

    // 9) H12 & NET-4: Stalled WS client stops ACKing -> per-slot cap prevents
    //    TCP_SND_QUEUELEN starvation so HTTP /api/status stays responsive and
    //    stalled WS slot is aborted cleanly after ~8 s with zero ASan issues!
    uint8_t burst_env[32]{};
    burst_env[0] = 0x35U;
    burst_env[1] = 0x29U;
    for (int i = 0; i < 300; i++) {
      burst_env[4] = static_cast<uint8_t>(i);
      net.broadcast_ws_binary(burst_env, sizeof(burst_env));
    }
    // HTTP /api/status must STILL succeed immediately while WS #1 is stalled!
    const std::string r_during_stall = run_http_once(
        45024U, "GET /api/status HTTP/1.1\r\nHost: 10.65.82.1\r\n\r\n");
    assert(r_during_stall.find("200 OK") != std::string::npos);
    assert(r_during_stall.find("{\"type\":\"status\",\"ok\":true}") !=
           std::string::npos);

    // Advance virtual clock in 250 ms lwIP timer steps (> 10 s total) without
    // ACKing client #1 -> stall detector aborts it via tcp_abort (ERR_ABRT)!
    for (int i = 0; i < 56 && net.ws_client_count() > 0U; i++) {
      g_test_now_us += 250000ULL;
      net.poll(g_test_now_us);
      sta.poll(g_test_now_us);
    }
    assert(net.ws_client_count() == 0U);
    std::printf("  PASS  H12/NET-4 stalled WS client capped, HTTP responsive, clean stall abort\n");

    // 10) Rapid page reloads (10 unclosed WS upgrades in a row from same IP):
    //     on_accept() must reclaim stale same-IP WS slots cleanly instead of
    //     sending TCP RSTs to the reloaded page!
    for (int reload = 0; reload < 10; reload++) {
      const uint16_t rport = static_cast<uint16_t>(45100U + reload);
      uint32_t rs = 0x40000001U + static_cast<uint32_t>(reload) * 1000U;
      auto syn_r = build_eth_ipv4_tcp(ap_mac, sta_mac, offered_ip, board::kApIp,
                                      rport, 80U, rs, 0U, 0x02U, 8192U, nullptr,
                                      0U, 1460U);
      assert(sta.send_eth(syn_r.data(), syn_r.size()));
      const size_t sn = wait_tcp(rx, rport);
      assert(sn >= 54U);
      const uint8_t* t = rx + 34U;
      assert((t[13] & 0x12U) == 0x12U);  // SYN+ACK (no RST)
      uint32_t ra = ((static_cast<uint32_t>(t[4]) << 24) |
                     (static_cast<uint32_t>(t[5]) << 16) |
                     (static_cast<uint32_t>(t[6]) << 8) | t[7]) + 1U;
      rs++;
      auto wreq = build_eth_ipv4_tcp(
          ap_mac, sta_mac, offered_ip, board::kApIp, rport, 80U, rs, ra, 0x18U,
          8192U, reinterpret_cast<const uint8_t*>(ws_req), std::strlen(ws_req));
      rs += static_cast<uint32_t>(std::strlen(ws_req));
      assert(sta.send_eth(wreq.data(), wreq.size()));
      std::string rresp;
      for (int iter = 0; iter < 40 && rresp.find("101 Switching Protocols") == std::string::npos;
           iter++) {
        pump(1);
        while (true) {
          const size_t n = sta.recv_eth(rx, sizeof(rx));
          if (n == 0U) break;
          if (n < 54U || rx[12] != 0x08U || rx[13] != 0x00U || rx[23] != 6U) continue;
          const uint8_t* tcp = rx + 34U;
          const uint16_t dp =
              static_cast<uint16_t>((static_cast<uint16_t>(tcp[2]) << 8) | tcp[3]);
          if (dp != rport) continue;
          const uint16_t ip_tot =
              static_cast<uint16_t>((static_cast<uint16_t>(rx[16]) << 8) | rx[17]);
          const size_t thlen = static_cast<size_t>((tcp[12] >> 4) & 0x0FU) * 4U;
          const size_t dlen =
              (ip_tot > 20U + thlen) ? static_cast<size_t>(ip_tot - 20U - thlen) : 0U;
          if (dlen > 0U) {
            rresp.append(reinterpret_cast<const char*>(tcp + thlen), dlen);
          }
        }
      }
      assert(rresp.find("101 Switching Protocols") != std::string::npos);
    }
    assert(net.ws_client_count() <= HttpWsServer::kMaxConns);
    std::printf("  PASS  10 rapid unclosed WS reloads reclaimed cleanly with zero RSTs\n");

    // 11) WS binary batch coalescing: push 30 CAN envelopes in a single tight
    //     burst and verify all 30 RFC 6455 binary frames arrive intact in <= 2
    //     coalesced TCP segments (instead of 30 separate 26-byte MPDUs).
    {
      // Let previous unclosed reload sockets time out cleanly first.
      for (int i = 0; i < 60 && net.ws_client_count() > 0U; i++) {
        g_test_now_us += 250000ULL;
        net.poll(g_test_now_us);
        sta.poll(g_test_now_us);
      }
      while (sta.recv_eth(rx, sizeof(rx)) > 0U) {
      }

      const uint16_t bport = 45200U;
      uint32_t bs = 0x50000001U;
      auto syn_b = build_eth_ipv4_tcp(ap_mac, sta_mac, offered_ip, board::kApIp,
                                      bport, 80U, bs, 0U, 0x02U, 16384U,
                                      nullptr, 0U, 1460U);
      assert(sta.send_eth(syn_b.data(), syn_b.size()));
      const size_t sn = wait_tcp(rx, bport);
      assert(sn >= 54U);
      const uint8_t* t = rx + 34U;
      uint32_t ba = ((static_cast<uint32_t>(t[4]) << 24) |
                     (static_cast<uint32_t>(t[5]) << 16) |
                     (static_cast<uint32_t>(t[6]) << 8) | t[7]) + 1U;
      bs++;
      auto wreq = build_eth_ipv4_tcp(
          ap_mac, sta_mac, offered_ip, board::kApIp, bport, 80U, bs, ba, 0x18U,
          16384U, reinterpret_cast<const uint8_t*>(ws_req), std::strlen(ws_req));
      bs += static_cast<uint32_t>(std::strlen(ws_req));
      assert(sta.send_eth(wreq.data(), wreq.size()));

      auto drain_b = [&](std::vector<uint8_t>& out, size_t min_bytes,
                         size_t& seg_count) {
        for (int iter = 0; iter < 60; iter++) {
          pump(1);
          bool ack = false;
          while (true) {
            const size_t n = sta.recv_eth(rx, sizeof(rx));
            if (n == 0U) break;
            if (n < 54U || rx[12] != 0x08U || rx[13] != 0x00U || rx[23] != 6U) {
              continue;
            }
            const uint8_t* tcp = rx + 34U;
            const uint16_t dp = static_cast<uint16_t>(
                (static_cast<uint16_t>(tcp[2]) << 8) | tcp[3]);
            if (dp != bport) continue;
            const uint16_t ip_tot = static_cast<uint16_t>(
                (static_cast<uint16_t>(rx[16]) << 8) | rx[17]);
            const size_t thlen =
                static_cast<size_t>((tcp[12] >> 4) & 0x0FU) * 4U;
            const size_t dlen = (ip_tot > 20U + thlen)
                                    ? static_cast<size_t>(ip_tot - 20U - thlen)
                                    : 0U;
            const uint32_t seg_seq = (static_cast<uint32_t>(tcp[4]) << 24) |
                                     (static_cast<uint32_t>(tcp[5]) << 16) |
                                     (static_cast<uint32_t>(tcp[6]) << 8) |
                                     tcp[7];
            if (dlen > 0U && seg_seq == ba) {
              out.insert(out.end(), tcp + thlen, tcp + thlen + dlen);
              ba += static_cast<uint32_t>(dlen);
              seg_count++;
              ack = true;
            }
          }
          if (ack) {
            auto ack_pkt = build_eth_ipv4_tcp(ap_mac, sta_mac, offered_ip,
                                              board::kApIp, bport, 80U, bs, ba,
                                              0x10U, 16384U, nullptr, 0U);
            assert(sta.send_eth(ack_pkt.data(), ack_pkt.size()));
          }
          if (out.size() >= min_bytes) break;
        }
      };

      std::vector<uint8_t> init_stream;
      size_t init_segs = 0U;
      drain_b(init_stream, 150U, init_segs);
      assert(net.ws_client_count() == 1U);

      // Push 30 x 24-byte envelopes (each WS frame = 26 B, total = 780 B < 1200 B).
      constexpr size_t kNumBurst = 30U;
      constexpr size_t kEnvLen = 24U;
      uint8_t env[kEnvLen]{};
      env[0] = 0x35U;
      env[1] = 0x29U;
      for (size_t i = 0; i < kNumBurst; i++) {
        env[4] = static_cast<uint8_t>(i);
        net.broadcast_ws_binary(env, kEnvLen);
      }

      std::vector<uint8_t> batch_bytes;
      size_t batch_segs = 0U;
      drain_b(batch_bytes, kNumBurst * (kEnvLen + 2U), batch_segs);
      assert(batch_bytes.size() == kNumBurst * (kEnvLen + 2U));
      assert(batch_segs <= 2U);  // Coalesced into 1 segment (780 B)!
      for (size_t i = 0; i < kNumBurst; i++) {
        const size_t off = i * (kEnvLen + 2U);
        assert(batch_bytes[off] == 0x82U);
        assert(batch_bytes[off + 1U] == kEnvLen);
        assert(batch_bytes[off + 2U] == 0x35U &&
               batch_bytes[off + 3U] == 0x29U);
        assert(batch_bytes[off + 6U] == static_cast<uint8_t>(i));
      }
      std::printf("  PASS  WS binary coalescing: %zu CAN frames delivered intact in %zu TCP segment(s)\n",
                  kNumBurst, batch_segs);
    }

    // 12) IGMPv2/v3 snooping gates DroneCAN UDP multicast (239.65.82.0:57732):
    //     zero Wi-Fi multicast until a station joins, delivered once joined,
    //     and stopped cleanly after IGMP Leave + grace window.
    {
      while (sta.recv_eth(rx, sizeof(rx)) > 0U) {
      }
      const uint8_t dummy_udp[20] = {0x01U, 0x02U, 0x03U, 0x04U};
      assert(!net.has_mcast_subscriber());
      assert(!net.send_udp_dronecan(dummy_udp, sizeof(dummy_udp)));

      // Send IGMPv3 Membership Report (type 0x22) joining 239.65.82.0 (TO_EX, 0 srcs).
      const uint8_t mcast_v3_mac[6] = {0x01U, 0x00U, 0x5EU, 0x00U, 0x00U, 0x16U};
      std::vector<uint8_t> igmp_join(14U + 20U + 16U, 0U);
      std::memcpy(igmp_join.data(), mcast_v3_mac, 6U);
      std::memcpy(igmp_join.data() + 6U, sta_mac, 6U);
      igmp_join[12] = 0x08U;
      igmp_join[13] = 0x00U;
      uint8_t* jip = igmp_join.data() + 14U;
      jip[0] = 0x45U;
      jip[3] = 36U;
      jip[8] = 1U;
      jip[9] = 2U;  // IGMP
      std::memcpy(jip + 12U, offered_ip, 4U);
      jip[16] = 224U;
      jip[17] = 0U;
      jip[18] = 0U;
      jip[19] = 22U;
      const uint16_t jip_cs = inet_checksum(jip, 20U);
      jip[10] = static_cast<uint8_t>((jip_cs >> 8) & 0xFFU);
      jip[11] = static_cast<uint8_t>(jip_cs & 0xFFU);
      uint8_t* ig = jip + 20U;
      ig[0] = 0x22U;  // IGMPv3 Membership Report
      ig[7] = 1U;     // 1 group record
      ig[8] = 4U;     // CHANGE_TO_EXCLUDE_MODE (join any-source)
      ig[12] = 239U;
      ig[13] = 65U;
      ig[14] = 82U;
      ig[15] = 0U;
      const uint16_t ig_cs = inet_checksum(ig, 16U);
      ig[2] = static_cast<uint8_t>((ig_cs >> 8) & 0xFFU);
      ig[3] = static_cast<uint8_t>(ig_cs & 0xFFU);
      assert(sta.send_eth(igmp_join.data(), igmp_join.size()));
      pump(4);

      assert(net.has_mcast_subscriber());
      assert(net.send_udp_dronecan(dummy_udp, sizeof(dummy_udp)));
      const size_t mcast_n = wait_eth(rx, 0x0800U, 17U);
      assert(mcast_n >= 14U + 20U + 8U + sizeof(dummy_udp));
      assert(rx[14U + 16U] == 239U && rx[14U + 17U] == 65U &&
             rx[14U + 18U] == 82U && rx[14U + 19U] == 0U);

      // Send IGMPv2 Leave Group (type 0x17) for 239.65.82.0 -> AP queries &
      // expires subscription after 2 s grace window with no re-join.
      const uint8_t mcast_rtr_mac[6] = {0x01U, 0x00U, 0x5EU, 0x00U, 0x00U, 0x02U};
      std::vector<uint8_t> igmp_leave(14U + 20U + 8U, 0U);
      std::memcpy(igmp_leave.data(), mcast_rtr_mac, 6U);
      std::memcpy(igmp_leave.data() + 6U, sta_mac, 6U);
      igmp_leave[12] = 0x08U;
      igmp_leave[13] = 0x00U;
      uint8_t* lip = igmp_leave.data() + 14U;
      lip[0] = 0x45U;
      lip[3] = 28U;
      lip[8] = 1U;
      lip[9] = 2U;
      std::memcpy(lip + 12U, offered_ip, 4U);
      lip[16] = 224U;
      lip[17] = 0U;
      lip[18] = 0U;
      lip[19] = 2U;
      const uint16_t lip_cs = inet_checksum(lip, 20U);
      lip[10] = static_cast<uint8_t>((lip_cs >> 8) & 0xFFU);
      lip[11] = static_cast<uint8_t>(lip_cs & 0xFFU);
      uint8_t* lg = lip + 20U;
      lg[0] = 0x17U;  // IGMPv2 Leave Group
      lg[4] = 239U;
      lg[5] = 65U;
      lg[6] = 82U;
      lg[7] = 0U;
      const uint16_t lg_cs = inet_checksum(lg, 8U);
      lg[2] = static_cast<uint8_t>((lg_cs >> 8) & 0xFFU);
      lg[3] = static_cast<uint8_t>(lg_cs & 0xFFU);
      assert(sta.send_eth(igmp_leave.data(), igmp_leave.size()));
      const size_t q_n = wait_eth(rx, 0x0800U, 2U);
      assert(q_n >= 46U && rx[14U + 24U] == 0x11U);  // IGMPv2 General Query

      for (int i = 0; i < 12; i++) {
        g_test_now_us += 250000ULL;
        net.poll(g_test_now_us);
        sta.poll(g_test_now_us);
      }
      assert(!net.has_mcast_subscriber());
      assert(!net.send_udp_dronecan(dummy_udp, sizeof(dummy_udp)));
      std::printf("  PASS  IGMPv2/v3 snooping gates DroneCAN UDP multicast cleanly\n");
    }
  }

  std::printf("All end-to-end lwIP DHCP/ARP/ICMP/HTTP/WS integration tests passed!\n");
  return 0;
}
