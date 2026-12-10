// Native host C++17 unit test suite for SFWA TWAI-Bridge firmware modules:
//   - Wire protocol (0x2934 UDP, 0x2935 WS envelope, COBS, Base64)
//   - BridgeConfig (default MAC SSID/password, flash_store ping-pong, JSON patch)
//   - WifiAp <-> mucore::wifi::WifiSta full WPA2-PSK 4-way handshake + CCMP + GTK
//   - DhcpServerCore (10.65.82.128..192 pool, sticky leases, NAK, release)
//   - HTTP/1.1 & RFC 6455 WebSocket handshake/frame codec
//   - SerialBridge (512 B UART ring streaming > 600 B JSON without tearing)
//   - DroneCanBridgeNode (TWAI autobaud, 3-stage Allocator <-> Client, GetNodeInfo)
#include <cassert>
#include <cstdio>
#include <cstring>
#include <deque>
#include <vector>

#include "board_config.hpp"
#include "bridge_config.hpp"
#include "dhcp_server.hpp"
#include "dronecan_node.hpp"
#include "http_ws_codec.hpp"
#include "mucore/core/flash_store.hpp"
#include "mucore/hal/interfaces.hpp"
#include "mucore/hal/wifi.hpp"
#include "mucore/wifi/sta.hpp"
#include "serial_bridge.hpp"
#include "wifi_ap.hpp"
#include "wire_protocol.hpp"

namespace {

using namespace twai_bridge;

// ---- Mock FlashStorage ----
class MockFlash final : public mucore::hal::FlashStorage {
 public:
  MockFlash() {
    for (auto& p : pages_) std::memset(p, 0xFF, sizeof(p));
  }
  size_t page_size() const override { return 4096U; }
  size_t page_count() const override { return 2U; }
  bool read(size_t page, size_t offset, uint8_t* out, size_t n) const override {
    if (page >= 2U || offset + n > 4096U) return false;
    std::memcpy(out, pages_[page] + offset, n);
    return true;
  }
  bool erase_page(size_t page) override {
    if (page >= 2U) return false;
    std::memset(pages_[page], 0xFF, 4096U);
    return true;
  }
  bool program(size_t page, size_t offset, const uint8_t* data,
               size_t n) override {
    if (page >= 2U || (offset & 3U) != 0U || offset + n > 4096U) return false;
    std::memcpy(pages_[page] + offset, data, n);
    return true;
  }

 private:
  uint8_t pages_[2][4096]{};
};

// ---- Paired Mock WifiMac Air Medium (AP <-> STA) ----
struct AirPacket {
  uint8_t channel;
  std::vector<uint8_t> mpdu;
};

class MockWifiMac final : public mucore::hal::WifiMac {
 public:
  MockWifiMac* peer = nullptr;
  uint32_t fail_next_ack_tx = 0U;
  mucore::hal::WifiTxRate last_tx_rate = mucore::hal::WifiTxRate::g_6m;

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

  bool transmit(const uint8_t* mpdu, size_t len, mucore::hal::WifiTxRate rate,
                bool wait_for_ack) override {
    if (!open_) return false;
    last_tx_rate = rate;
    if (wait_for_ack && fail_next_ack_tx > 0U) {
      fail_next_ack_tx--;
      tx_fail_++;
      return true;
    }
    tx_count_++;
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
    meta.rssi_dbm = -42;
    return n;
  }

  uint32_t tx_done_count() const override { return tx_count_; }
  uint32_t tx_fail_count() const override { return tx_fail_; }

 private:
  bool open_ = false;
  uint8_t channel_ = 1U;
  uint8_t mac_[6]{};
  uint32_t tx_count_ = 0U;
  uint32_t tx_fail_ = 0U;
  std::deque<AirPacket> rx_q_;
};

// ---- Mock UartPort with 512 B TX ring (mirrors ESP32-C3 UsbSerialJtag) ----
class MockUart512 final : public mucore::hal::UartPort {
 public:
  size_t write(const uint8_t* data, size_t n) override {
    const size_t avail = write_space();
    const size_t take = n < avail ? n : avail;
    for (size_t i = 0; i < take; i++) tx_fifo_.push_back(data[i]);
    return take;
  }
  size_t read(uint8_t* data, size_t max) override {
    size_t n = 0U;
    while (n < max && !rx_fifo_.empty()) {
      data[n++] = rx_fifo_.front();
      rx_fifo_.pop_front();
    }
    return n;
  }
  size_t available() const override { return rx_fifo_.size(); }
  size_t write_space() const override {
    return tx_fifo_.size() < 512U ? (512U - tx_fifo_.size()) : 0U;
  }

  void feed_rx(const uint8_t* data, size_t n) {
    for (size_t i = 0; i < n; i++) rx_fifo_.push_back(data[i]);
  }
  std::vector<uint8_t> drain_tx(size_t max_bytes = 128U) {
    std::vector<uint8_t> out;
    while (out.size() < max_bytes && !tx_fifo_.empty()) {
      out.push_back(tx_fifo_.front());
      tx_fifo_.pop_front();
    }
    return out;
  }

  std::deque<uint8_t> rx_fifo_;
  std::deque<uint8_t> tx_fifo_;
};

// ---- Mock CanBus ----
class MockCanBus final : public mucore::hal::CanBus {
 public:
  MockCanBus* peer = nullptr;
  uint32_t active_rate = 0U;
  mucore::hal::CanMode active_mode = mucore::hal::CanMode::normal;
  bool bus_error_next = false;

  bool open(uint32_t bitrate, mucore::hal::CanMode mode) override {
    active_rate = bitrate;
    active_mode = mode;
    open_ = true;
    return true;
  }
  void close() override { open_ = false; }
  bool is_open() const override { return open_; }
  uint32_t bitrate() const override { return active_rate; }

  bool send(const mucore::hal::CanFrame& frame, bool) override {
    if (!open_ || active_mode == mucore::hal::CanMode::listen_only) return false;
    tx_log.push_back(frame);
    if (peer != nullptr && peer->open_ && peer->active_rate == active_rate) {
      peer->rx_q.push_back(frame);
    }
    return true;
  }
  bool receive(mucore::hal::CanFrame& out) override {
    if (!open_ || rx_q.empty()) return false;
    out = rx_q.front();
    rx_q.pop_front();
    return true;
  }
  bool take_bus_error() override {
    const bool e = bus_error_next;
    bus_error_next = false;
    return e;
  }

  bool open_ = false;
  std::deque<mucore::hal::CanFrame> rx_q;
  std::vector<mucore::hal::CanFrame> tx_log;
};

// ---- Test 1: Wire protocol (0x2934, 0x2935, COBS, Base64) ----
void test_wire_protocol() {
  mucore::hal::CanFrame f{};
  f.id = 0x1801552AU;
  f.extended = true;
  f.len = 7U;
  const uint8_t payload[7] = {0x10, 0x00, 0x00, 0x00, 0x00, 0x00, 0xC0};
  std::memcpy(f.data, payload, 7U);
  f.ts_us = 123456789ULL;

  uint8_t udp[wire::kMaxUdpBytes]{};
  const size_t udp_len = wire::pack_dronecan_udp(f, udp, sizeof(udp));
  assert(udp_len == 17U);
  assert(udp[0] == 0x34U && udp[1] == 0x29U);

  mucore::hal::CanFrame f2{};
  assert(wire::unpack_dronecan_udp(udp, udp_len, f2));
  assert(f2.id == f.id && f2.extended && f2.len == 7U);
  assert(std::memcmp(f2.data, f.data, 7U) == 0);

  // Corrupt CRC -> must reject
  udp[16] ^= 0xFFU;
  assert(!wire::unpack_dronecan_udp(udp, udp_len, f2));
  udp[16] ^= 0xFFU;

  // 0x2935 envelope round-trip
  uint8_t env[wire::kMaxEnvBytes]{};
  const size_t env_len =
      wire::pack_ws_envelope(udp, udp_len, f.ts_us, true, 0U, env, sizeof(env));
  assert(env_len == 12U + udp_len);
  uint64_t ts = 0ULL;
  bool is_tx = false;
  uint8_t iface = 99U;
  const uint8_t* inner = nullptr;
  size_t inner_len = 0U;
  assert(wire::unpack_ws_envelope(env, env_len, f2, &ts, &is_tx, &iface, &inner,
                                  &inner_len));
  assert(ts == f.ts_us && is_tx && iface == 0U && inner_len == udp_len);

  // COBS round-trip including leading/trailing/consecutive zeros
  const uint8_t raw[7] = {0x00, 0x11, 0x00, 0x00, 0x22, 0x33, 0x00};
  uint8_t enc[16]{};
  uint8_t dec[16]{};
  const size_t elen = wire::cobs_encode(raw, sizeof(raw), enc, sizeof(enc));
  assert(elen > 0U);
  for (size_t i = 0; i < elen; i++) assert(enc[i] != 0x00U);
  const size_t dlen = wire::cobs_decode(enc, elen, dec, sizeof(dec));
  assert(dlen == sizeof(raw) && std::memcmp(raw, dec, sizeof(raw)) == 0);

  // Base64 RFC 4648
  char b64[16]{};
  assert(wire::base64_encode(reinterpret_cast<const uint8_t*>("foobar"), 6U,
                             b64, sizeof(b64)) == 8U);
  assert(std::strcmp(b64, "Zm9vYmFy") == 0);
  std::printf("  PASS  wire_protocol (0x2934, 0x2935, COBS, Base64)\n");
}

// ---- Test 2: BridgeConfig defaults, flash persistence, JSON patch ----
void test_bridge_config() {
  const uint8_t mac[6] = {0x34, 0x85, 0x18, 0xA1, 0xB2, 0xC3};
  BridgeConfig cfg = BridgeConfig::defaults_for_mac(mac);
  assert(std::strcmp(cfg.wifi_ssid, "twai-bridge A1B2C3") == 0);
  assert(std::strcmp(cfg.wifi_password, "twai-a1b2c3") == 0);
  assert(cfg.valid());

  MockFlash flash;
  assert(mucore::flash_store::save(flash, cfg));
  BridgeConfig loaded{};
  assert(mucore::flash_store::load(flash, loaded));
  assert(std::strcmp(loaded.wifi_ssid, "twai-bridge A1B2C3") == 0);
  assert(std::strcmp(loaded.wifi_password, "twai-a1b2c3") == 0);

  // Auto bitrate disallowed for allocator -> clamps to 1000000
  ConfigChangeMask ch{};
  const char* p1 =
      R"({"type":"set_config","node_mode":"allocator","can_bitrate":0})";
  assert(apply_config_json_patch(p1, std::strlen(p1), mac, loaded, ch));
  assert(loaded.can_bitrate == 1000000U);

  // Auto bitrate allowed for static + custom Wi-Fi SSID/password
  const char* p2 =
      R"({"type":"set_config","node_mode":"static","static_node_id":42,"can_bitrate":0,"wifi_ssid":"bench-ap","wifi_password":"supersecret"})";
  assert(apply_config_json_patch(p2, std::strlen(p2), mac, loaded, ch));
  assert(loaded.mode() == NodeMode::static_id);
  assert(loaded.static_node_id == 42U);
  assert(loaded.can_bitrate == 0U);
  assert(std::strcmp(loaded.wifi_ssid, "bench-ap") == 0);
  assert(std::strcmp(loaded.wifi_password, "supersecret") == 0);
  assert(ch.can_changed && ch.node_changed && ch.wifi_changed);

  // Reject short WPA2 password (1..7 chars)
  const char* bad_pw = R"({"wifi_password":"short"})";
  assert(!apply_config_json_patch(bad_pw, std::strlen(bad_pw), mac, loaded, ch));

  // Status JSON formatting
  char js[1792]{};
  AllocationEntry a{};
  a.node_id = 42U;
  for (uint8_t i = 0; i < 16U; i++) a.unique_id[i] = i;
  BridgeStats st{10, 5, 1, 0};
  const size_t n =
      format_status_json(loaded, 42U, 500000U, &a, 1U, st, js, sizeof(js));
  assert(n > 100U);
  assert(std::strstr(js, "\"ip\":\"10.65.82.1\"") != nullptr);
  assert(std::strstr(js, "\"dhcp_range\":\"10.65.82.128-10.65.82.192\"") !=
         nullptr);
  assert(std::strstr(js, "\"wifi_ssid\":\"bench-ap\"") != nullptr);
  assert(std::strstr(js, "\"can_bitrate\":0") != nullptr);
  assert(std::strstr(js, "\"can_bitrate_active\":500000") != nullptr);
  std::printf("  PASS  bridge_config (default SSID/pass, flash_store, JSON patch)\n");
}

// ---- Test 3: WifiAp <-> mucore::wifi::WifiSta full WPA2-PSK + CCMP ----
void test_wifi_ap_wpa2_ccmp() {
  MockWifiMac ap_mac_hw;
  MockWifiMac sta_mac_hw;
  ap_mac_hw.peer = &sta_mac_hw;
  sta_mac_hw.peer = &ap_mac_hw;

  const uint8_t ap_mac[6] = {0x36, 0x85, 0x18, 0xA1, 0xB2, 0xC3};
  const uint8_t sta_mac[6] = {0x02, 0x11, 0x22, 0x33, 0x44, 0x55};

  WifiAp ap(ap_mac_hw);
  mucore::wifi::WifiSta sta(sta_mac_hw);

  ApConfig ap_cfg{};
  ap_cfg.ssid = "twai-bridge A1B2C3";
  ap_cfg.passphrase = "twai-a1b2c3";
  ap_cfg.channel = 6U;
  assert(ap.start(ap_mac, ap_cfg, 1000ULL));

  assert(sta.init(sta_mac));
  mucore::wifi::StaConfig sta_cfg{};
  sta_cfg.ssid = "twai-bridge A1B2C3";
  sta_cfg.passphrase = "twai-a1b2c3";
  sta_cfg.channel = 6U;
  assert(sta.connect(sta_cfg, 2000ULL));

  uint64_t now = 2000ULL;
  for (int step = 0; step < 80 && (!sta.is_connected() ||
                                   ap.authorized_client_count() != 1U);
       step++) {
    now += 20000ULL;  // 20 ms steps
    ap.poll(now);
    sta.poll(now);
  }

  assert(sta.is_connected());
  assert(ap.authorized_client_count() == 1U);
  assert(ap.stats().handshakes_ok == 1U);

  // 1) Encrypted unicast STA -> AP
  uint8_t eth_tx[64]{};
  std::memcpy(eth_tx, ap_mac, 6U);
  std::memcpy(eth_tx + 6U, sta_mac, 6U);
  eth_tx[12] = 0x08U;
  eth_tx[13] = 0x00U;
  std::memcpy(eth_tx + 14U, "HELLO-AP-VIA-CCMP", 17U);
  assert(sta.send_eth(eth_tx, 31U));
  ap.poll(now + 1000ULL);

  uint8_t eth_rx[128]{};
  const size_t rx1 = ap.recv_eth(eth_rx, sizeof(eth_rx));
  assert(rx1 == 31U && std::memcmp(eth_rx, eth_tx, 31U) == 0);

  // 2) Encrypted unicast AP -> STA
  std::memcpy(eth_tx, sta_mac, 6U);
  std::memcpy(eth_tx + 6U, ap_mac, 6U);
  std::memcpy(eth_tx + 14U, "HELLO-STA-VIA-PTK", 17U);
  assert(ap.send_eth(eth_tx, 31U));
  sta.poll(now + 2000ULL);
  const size_t rx2 = sta.recv_eth(eth_rx, sizeof(eth_rx));
  assert(rx2 == 31U && std::memcmp(eth_rx, eth_tx, 31U) == 0);

  // 3) Encrypted multicast AP -> STA (DroneCAN 239.65.82.0 MAC 01:00:5E:41:52:00)
  const uint8_t mcast_mac[6] = {0x01, 0x00, 0x5E, 0x41, 0x52, 0x00};
  std::memcpy(eth_tx, mcast_mac, 6U);
  std::memcpy(eth_tx + 6U, ap_mac, 6U);
  std::memcpy(eth_tx + 14U, "DRONECAN-MCAST-GTK", 18U);
  assert(ap.send_eth(eth_tx, 32U));
  sta.poll(now + 3000ULL);
  const size_t rx3 = sta.recv_eth(eth_rx, sizeof(eth_rx));
  assert(rx3 == 32U && std::memcmp(eth_rx, eth_tx, 32U) == 0);

  // 3b) IEEE 802.11 Power Save (PM=1 buffering -> TIM AID bit -> PM=0 flush)
  {
    uint8_t null_pm1[24]{};
    null_pm1[0] = 0x48U;  // Data, Subtype=4 (Null)
    null_pm1[1] = 0x11U;  // ToDS=1, PM=1
    std::memcpy(null_pm1 + 4U, ap_mac, 6U);
    std::memcpy(null_pm1 + 10U, sta_mac, 6U);
    std::memcpy(null_pm1 + 16U, ap_mac, 6U);
    assert(sta_mac_hw.transmit(null_pm1, sizeof(null_pm1),
                               mucore::hal::WifiTxRate::g_6m, false));
    ap.poll(now + 3100ULL);
    assert(ap.stats().pm_sleep_rx == 1U);

    // Send 2 unicast frames while STA is sleeping -> must buffer, NOT transmit.
    const uint32_t tx_before = ap.stats().data_tx;
    std::memcpy(eth_tx, sta_mac, 6U);
    std::memcpy(eth_tx + 6U, ap_mac, 6U);
    std::memcpy(eth_tx + 14U, "PS-BUFFERED-PKT-1", 17U);
    assert(ap.send_eth(eth_tx, 31U));
    std::memcpy(eth_tx + 14U, "PS-BUFFERED-PKT-2", 17U);
    assert(ap.send_eth(eth_tx, 31U));
    assert(ap.stats().ps_buffered == 2U);
    assert(ap.stats().data_tx == tx_before);

    // Next Beacon must advertise AID=1 (bit 1 -> 0x02) in TIM IE (ID=5).
    mucore::hal::WifiRxMeta meta{};
    uint8_t bcn[256]{};
    while (sta_mac_hw.receive(bcn, sizeof(bcn), meta) > 0U) {}
    ap.poll(now + 120000ULL);
    bool saw_tim_aid1 = false;
    while (true) {
      const size_t blen = sta_mac_hw.receive(bcn, sizeof(bcn), meta);
      if (blen == 0U) break;
      if (blen > 36U && bcn[0] == 0x80U) {
        size_t p = 36U;
        while (p + 2U <= blen) {
          const uint8_t id = bcn[p];
          const uint8_t ilen = bcn[p + 1U];
          p += 2U;
          if (p + ilen > blen) break;
          if (id == 5U && ilen == 4U && (bcn[p + 3U] & 0x02U) != 0U) {
            saw_tim_aid1 = true;
          }
          p += ilen;
        }
      }
    }
    assert(saw_tim_aid1);

    // PS-Poll pulls exactly 1 buffered frame (with More Data set).
    uint8_t ps_poll[16]{};
    ps_poll[0] = 0xA4U;  // Control (1), Subtype=10 (PS-Poll)
    ps_poll[2] = 0x01U;
    ps_poll[3] = 0xC0U;
    std::memcpy(ps_poll + 4U, ap_mac, 6U);
    std::memcpy(ps_poll + 10U, sta_mac, 6U);
    assert(sta_mac_hw.transmit(ps_poll, sizeof(ps_poll),
                               mucore::hal::WifiTxRate::g_6m, false));
    ap.poll(now + 121000ULL);
    assert(ap.stats().ps_flushed == 1U);
    sta.poll(now + 121000ULL);
    assert(sta.recv_eth(eth_rx, sizeof(eth_rx)) == 31U);
    assert(std::memcmp(eth_rx + 14U, "PS-BUFFERED-PKT-1", 17U) == 0);

    // Null Data (PM=0) wakes STA and flushes the remaining buffered frame.
    uint8_t null_pm0[24]{};
    null_pm0[0] = 0x48U;
    null_pm0[1] = 0x01U;  // ToDS=1, PM=0
    std::memcpy(null_pm0 + 4U, ap_mac, 6U);
    std::memcpy(null_pm0 + 10U, sta_mac, 6U);
    std::memcpy(null_pm0 + 16U, ap_mac, 6U);
    assert(sta_mac_hw.transmit(null_pm0, sizeof(null_pm0),
                               mucore::hal::WifiTxRate::g_6m, false));
    ap.poll(now + 122000ULL);
    assert(ap.stats().pm_wake_rx == 1U);
    assert(ap.stats().ps_flushed == 2U);
    sta.poll(now + 122000ULL);
    assert(sta.recv_eth(eth_rx, sizeof(eth_rx)) == 31U);
    assert(std::memcmp(eth_rx + 14U, "PS-BUFFERED-PKT-2", 17U) == 0);

    // 3c) L2 hardware TX failure triggers immediate Retry=1 + rate fallback
    //     (24M -> 12M -> 6M) and delivers the exact frame without TCP loss!
    ap_mac_hw.fail_next_ack_tx = 2U;  // Fail 24M and 12M attempts; 6M succeeds.
    std::memcpy(eth_tx, sta_mac, 6U);
    std::memcpy(eth_tx + 6U, ap_mac, 6U);
    std::memcpy(eth_tx + 14U, "L2-RETRY-FALLBACK", 17U);
    assert(ap.send_eth(eth_tx, 31U));
    assert(ap.stats().tx_retries == 2U);
    assert(ap.stats().tx_retry_drops == 0U);
    assert(ap_mac_hw.last_tx_rate == mucore::hal::WifiTxRate::g_6m);
    sta.poll(now + 123000ULL);
    assert(sta.recv_eth(eth_rx, sizeof(eth_rx)) == 31U);
    assert(std::memcmp(eth_rx + 14U, "L2-RETRY-FALLBACK", 17U) == 0);
  }

  // 4) Live AP reconfigure deauths client cleanly
  ApConfig ap_cfg2 = ap_cfg;
  ap_cfg2.ssid = "twai-custom";
  ap_cfg2.passphrase = "newpass123";
  assert(ap.reconfigure(ap_cfg2, now + 4000ULL));
  assert(ap.authorized_client_count() == 0U);

  // 5) Class 3 Data frame from non-associated STA triggers Deauth (Reason 7)
  //    so clients auto-reconnect cleanly after an AP reboot.
  {
    const uint8_t stale_sta[6] = {0x02, 0x99, 0x88, 0x77, 0x66, 0x55};
    uint8_t null_mpdu[24]{};
    null_mpdu[0] = 0x48U;  // Data, Subtype=4 (Null)
    null_mpdu[1] = 0x11U;  // ToDS=1, PM=1
    std::memcpy(null_mpdu + 4U, ap_mac, 6U);
    std::memcpy(null_mpdu + 10U, stale_sta, 6U);
    std::memcpy(null_mpdu + 16U, ap_mac, 6U);
    // Drain any prior STA RX queue first, then inject stale Null Data to AP.
    mucore::hal::WifiRxMeta meta{};
    uint8_t drain[128]{};
    while (sta_mac_hw.receive(drain, sizeof(drain), meta) > 0U) {}
    assert(sta_mac_hw.transmit(null_mpdu, sizeof(null_mpdu),
                               mucore::hal::WifiTxRate::g_6m, false));
    ap.poll(now + 10000ULL);
    const size_t dlen = sta_mac_hw.receive(drain, sizeof(drain), meta);
    assert(dlen == 26U);
    assert(drain[0] == 0xC0U);  // Mgmt Deauth (subtype 12)
    assert(std::memcmp(drain + 4U, stale_sta, 6U) == 0);
    assert(drain[24] == 7U && drain[25] == 0U);  // Reason 7
  }
  std::printf("  PASS  wifi_ap <-> mucore::WifiSta (WPA2-PSK 4-way, PTK & GTK CCMP, PS/TIM, Class 3 Deauth)\n");
}

// ---- Test 4: DhcpServerCore (10.65.82.128..192) ----
void test_dhcp_server() {
  DhcpServerCore dhcp;
  dhcp.init(board::kApIp, board::kApNetmask, board::kDhcpPoolStart,
            board::kDhcpPoolEnd);

  auto make_dhcp_req = [](uint8_t msg_type, const uint8_t mac[6],
                          const uint8_t* req_ip) {
    std::vector<uint8_t> pkt(300U, 0U);
    pkt[0] = 1U;  // BOOTREQUEST
    pkt[1] = 1U;  // Ethernet
    pkt[2] = 6U;
    pkt[4] = 0xDE;
    pkt[5] = 0xAD;
    pkt[6] = 0xBE;
    pkt[7] = 0xEF;
    std::memcpy(pkt.data() + 28U, mac, 6U);
    pkt[236] = 99;
    pkt[237] = 130;
    pkt[238] = 83;
    pkt[239] = 99;
    size_t p = 240U;
    pkt[p++] = 53U;
    pkt[p++] = 1U;
    pkt[p++] = msg_type;
    if (req_ip != nullptr) {
      pkt[p++] = 50U;
      pkt[p++] = 4U;
      std::memcpy(pkt.data() + p, req_ip, 4U);
      p += 4U;
    }
    pkt[p++] = 255U;
    return pkt;
  };

  const uint8_t mac1[6] = {0xAA, 0xBB, 0xCC, 0x11, 0x22, 0x01};
  uint8_t reply[360]{};

  // DISCOVER -> OFFER in 10.65.82.128..192
  auto disc = make_dhcp_req(1U, mac1, nullptr);
  const size_t r1 =
      dhcp.process_packet(disc.data(), disc.size(), 100U, reply, sizeof(reply));
  assert(r1 >= 300U);
  assert(reply[0] == 2U);
  assert(reply[16] == 10U && reply[17] == 65U && reply[18] == 82U);
  const uint8_t offered = reply[19];
  assert(offered >= 128U && offered <= 192U);
  assert(reply[240] == 53U && reply[242] == 2U);  // DHCPOFFER

  // REQUEST -> ACK commits lease
  const uint8_t req_ip[4] = {10U, 65U, 82U, offered};
  auto req = make_dhcp_req(3U, mac1, req_ip);
  const size_t r2 =
      dhcp.process_packet(req.data(), req.size(), 101U, reply, sizeof(reply));
  assert(r2 >= 300U && reply[242] == 5U);  // DHCPACK
  assert(reply[19] == offered);
  assert(dhcp.active_lease_count(102U) == 1U);

  // Wrong subnet REQUEST -> NAK
  const uint8_t bad_ip[4] = {192U, 168U, 1U, 50U};
  auto bad_req = make_dhcp_req(3U, mac1, bad_ip);
  const size_t r3 = dhcp.process_packet(bad_req.data(), bad_req.size(), 102U,
                                        reply, sizeof(reply));
  assert(r3 >= 300U && reply[242] == 6U);  // DHCPNAK

  // RELEASE frees lease
  auto rel = make_dhcp_req(7U, mac1, nullptr);
  assert(dhcp.process_packet(rel.data(), rel.size(), 103U, reply,
                             sizeof(reply)) == 0U);
  assert(dhcp.active_lease_count(104U) == 0U);
  std::printf("  PASS  dhcp_server (10.65.82.128..192 pool, OFFER/ACK/NAK/RELEASE)\n");
}

// ---- Test 5: HTTP/1.1 & RFC 6455 WebSocket codec ----
void test_http_ws_codec() {
  // RFC 6455 §1.3 official Sec-WebSocket-Accept test vector
  char accept[32]{};
  assert(http_ws::compute_ws_accept("dGhlIHNhbXBsZSBub25jZQ==", accept,
                                    sizeof(accept)));
  assert(std::strcmp(accept, "s3pPLMBiTxaQ9kYGzzhZRbK+xOo=") == 0);

  const char* raw_req =
      "GET /ws?v=1 HTTP/1.1\r\n"
      "Host: 10.65.82.1\r\n"
      "Upgrade: websocket\r\n"
      "Connection: Upgrade\r\n"
      "Sec-WebSocket-Key: dGhlIHNhbXBsZSBub25jZQ==\r\n\r\n";
  http_ws::HttpRequest req{};
  assert(http_ws::parse_http_request(raw_req, std::strlen(raw_req), req) ==
         http_ws::ParseStatus::complete);
  assert(req.method == http_ws::HttpMethod::get);
  assert(std::strcmp(req.path, "/ws") == 0);
  assert(req.is_ws_upgrade);

  // Masked WS client frame decode
  uint8_t ws_in[32]{};
  const char* msg = "hello";
  ws_in[0] = 0x81U;  // FIN + text
  ws_in[1] = 0x85U;  // MASK + len=5
  const uint8_t mask[4] = {0x37, 0xFA, 0x21, 0x3D};
  std::memcpy(ws_in + 2U, mask, 4U);
  for (size_t i = 0; i < 5U; i++) {
    ws_in[6U + i] = static_cast<uint8_t>(msg[i]) ^ mask[i & 3U];
  }
  http_ws::WsFrameView fv{};
  assert(http_ws::decode_ws_frame_inplace(ws_in, 11U, 256U, fv) ==
         http_ws::ParseStatus::complete);
  assert(fv.opcode == 0x01U && fv.payload_len == 5U && fv.consumed == 11U);
  assert(std::memcmp(ws_in + fv.payload_offset, "hello", 5U) == 0);
  std::printf("  PASS  http_ws_codec (HTTP parse, RFC 6455 Sec-WebSocket-Accept, mask)\n");
}

// ---- Test 6: SerialBridge (> 512 B JSON through 512 B UART ring) ----
void test_serial_bridge() {
  MockUart512 uart;
  SerialBridge sb;
  struct Ctx {
    std::vector<uint8_t> last_json;
    std::vector<uint8_t> last_env;
  } ctx;

  sb.init(
      uart,
      [](const char* j, size_t n, void* u) {
        auto* c = static_cast<Ctx*>(u);
        c->last_json.assign(reinterpret_cast<const uint8_t*>(j),
                            reinterpret_cast<const uint8_t*>(j) + n);
      },
      [](const uint8_t* e, size_t n, void* u) {
        auto* c = static_cast<Ctx*>(u);
        c->last_env.assign(e, e + n);
      },
      &ctx);

  // Stream a 900-byte JSON message through a 512-byte UART TX FIFO
  std::vector<char> big_json(900U, 'A');
  big_json[0] = '{';
  big_json[899] = '}';
  assert(sb.send_json(big_json.data(), big_json.size()));
  assert(sb.tx_pending() > 0U);  // Remainder buffered in SerialBridge TX ring

  std::vector<uint8_t> wire_out;
  for (int i = 0; i < 20; i++) {
    auto chunk = uart.drain_tx(128U);
    wire_out.insert(wire_out.end(), chunk.begin(), chunk.end());
    sb.poll();
  }
  assert(sb.tx_pending() == 0U);
  assert(!wire_out.empty() && wire_out.back() == 0x00U);

  // Loop wire_out back into RX and confirm intact COBS JSON delivery
  uart.feed_rx(wire_out.data(), wire_out.size());
  for (int i = 0; i < 16; i++) sb.poll();
  assert(ctx.last_json.size() == big_json.size());
  assert(std::memcmp(ctx.last_json.data(), big_json.data(), big_json.size()) ==
         0);
  std::printf("  PASS  serial_bridge (900 B COBS JSON over 512 B UART ring)\n");
}

// ---- Test 7: DroneCanBridgeNode (Autobaud + Allocator <-> Client) ----
void test_dronecan_autobaud_and_allocator() {
  // 7a) TWAI Autobaud when can_bitrate == 0 on static mode
  {
    MockCanBus can;
    const uint8_t mac[6] = {0x34, 0x85, 0x18, 0x00, 0x00, 0x01};
    BridgeConfig cfg = BridgeConfig::defaults_for_mac(mac);
    cfg.node_mode = static_cast<uint8_t>(NodeMode::static_id);
    cfg.static_node_id = 42U;
    cfg.can_bitrate = 0U;  // auto

    DroneCanBridgeNode node;
    assert(node.init(can, mac, cfg, 0ULL));
    assert(!node.is_autobaud_locked());
    assert(can.active_rate == 1000000U);
    assert(can.active_mode == mucore::hal::CanMode::listen_only);

    // Simulate bus error at 1 Mbps -> advances to 500 kbps
    can.bus_error_next = true;
    node.poll(50000ULL, nullptr, nullptr);
    assert(can.active_rate == 500000U);

    // Feed 2 valid extended frames at 500 kbps -> locks into normal mode!
    mucore::hal::CanFrame valid_f{};
    valid_f.id = 0x18015512U;
    valid_f.extended = true;
    valid_f.len = 7U;
    node.on_rx_frame(valid_f, 60000ULL);
    node.on_rx_frame(valid_f, 70000ULL);
    node.poll(80000ULL, nullptr, nullptr);
    assert(node.is_autobaud_locked());
    assert(node.active_bitrate() == 500000U);
    assert(can.active_mode == mucore::hal::CanMode::normal);
  }

  // 7b) End-to-end 3-stage Dynamic Node ID Allocation (Server <-> Client)
  {
    MockCanBus bus_srv;
    MockCanBus bus_cli;
    bus_srv.peer = &bus_cli;
    bus_cli.peer = &bus_srv;

    const uint8_t mac_srv[6] = {0x34, 0x85, 0x18, 0x00, 0x00, 0x01};
    const uint8_t mac_cli[6] = {0x34, 0x85, 0x18, 0xAA, 0xBB, 0xCC};

    BridgeConfig cfg_srv = BridgeConfig::defaults_for_mac(mac_srv);
    cfg_srv.node_mode = static_cast<uint8_t>(NodeMode::allocator);
    cfg_srv.static_node_id = 127U;

    BridgeConfig cfg_cli = BridgeConfig::defaults_for_mac(mac_cli);
    cfg_cli.node_mode = static_cast<uint8_t>(NodeMode::dynamic_client);
    cfg_cli.preferred_node_id = 42U;

    DroneCanBridgeNode srv;
    DroneCanBridgeNode cli;
    assert(srv.init(bus_srv, mac_srv, cfg_srv, 0ULL));
    assert(cli.init(bus_cli, mac_cli, cfg_cli, 0ULL));
    assert(srv.active_node_id() == 127U);
    assert(cli.active_node_id() == 0U);

    uint64_t now = 0ULL;
    for (int step = 0; step < 300 && cli.active_node_id() == 0U; step++) {
      now += 20000ULL;  // 20 ms
      mucore::hal::CanFrame f{};
      while (bus_srv.receive(f)) srv.on_rx_frame(f, now);
      while (bus_cli.receive(f)) cli.on_rx_frame(f, now);
      srv.poll(now, nullptr, nullptr);
      cli.poll(now, nullptr, nullptr);
    }

    assert(cli.active_node_id() == 42U);
    // Verify allocator server recorded #42 with client's 16-byte UID
    bool found = false;
    for (size_t i = 0; i < srv.allocation_count(); i++) {
      if (srv.allocations()[i].node_id == 42U &&
          std::memcmp(srv.allocations()[i].unique_id, cli.unique_id_16(),
                      16U) == 0) {
        found = true;
      }
    }
    assert(found);
  }
  std::printf("  PASS  dronecan_node (TWAI autobaud + 3-stage dynamic allocation)\n");
}

}  // namespace

int main() {
  std::printf("Running SFWA TWAI-Bridge firmware host unit tests...\n");
  test_wire_protocol();
  test_bridge_config();
  test_wifi_ap_wpa2_ccmp();
  test_dhcp_server();
  test_http_ws_codec();
  test_serial_bridge();
  test_dronecan_autobaud_and_allocator();
  std::printf("All 7 firmware host unit test suites passed!\n");
  return 0;
}
