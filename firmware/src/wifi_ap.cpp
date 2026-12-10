#include "wifi_ap.hpp"

#include <cstring>

#if defined(MUCORE_ESP32C3)
#include "mucore/arch/riscv32/mmio.hpp"
#include "soc/wdev_reg.h"
#endif

namespace twai_bridge {

namespace {

using namespace mucore::wifi;

constexpr uint8_t kBcastMac[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
constexpr uint8_t kSupportedRates[8] = {0x82, 0x84, 0x8B, 0x96,
                                        0x0C, 0x12, 0x18, 0x24};
constexpr uint8_t kExtSupportedRates[4] = {0x30, 0x48, 0x60, 0x6C};

constexpr uint64_t kEapolRetryUs = 500000ULL;
constexpr uint8_t kMaxEapolRetries = 5U;
constexpr uint64_t kClientIdleTimeoutUs = 120000000ULL;  // 120 s
constexpr uint64_t kClientAuthTimeoutUs = 15000000ULL;   // 15 s
constexpr uint64_t kPhyPollIntervalUs = 100000ULL;       // 100 ms
constexpr uint64_t kPsFrameMaxAgeUs = 5000000ULL;        // 5 s

inline bool mac_equal(const uint8_t a[6], const uint8_t b[6]) {
  return std::memcmp(a, b, 6U) == 0;
}

inline uint16_t load_le16(const uint8_t* p) {
  return static_cast<uint16_t>(static_cast<uint16_t>(p[0]) |
                               (static_cast<uint16_t>(p[1]) << 8));
}

inline void store_le16(uint8_t* p, uint16_t v) {
  p[0] = static_cast<uint8_t>(v & 0xFFU);
  p[1] = static_cast<uint8_t>((v >> 8) & 0xFFU);
}

inline void store_le64(uint8_t* p, uint64_t v) {
  for (int i = 0; i < 8; i++) {
    p[i] = static_cast<uint8_t>(v & 0xFFU);
    v >>= 8;
  }
}

inline uint16_t load_be16(const uint8_t* p) {
  return static_cast<uint16_t>((static_cast<uint16_t>(p[0]) << 8) |
                               static_cast<uint16_t>(p[1]));
}

inline bool append_ie(uint8_t* buf, size_t cap, size_t& pos, uint8_t id,
                      const uint8_t* data, size_t len) {
  if (len > 255U || pos + 2U + len > cap) return false;
  buf[pos++] = id;
  buf[pos++] = static_cast<uint8_t>(len);
  if (len > 0U && data != nullptr) {
    std::memcpy(buf + pos, data, len);
    pos += len;
  }
  return true;
}

void write_mgmt_hdr(uint8_t* out, uint8_t subtype, const uint8_t addr1[6],
                    const uint8_t addr2[6], const uint8_t addr3[6],
                    uint16_t seq_num) {
  out[0] = static_cast<uint8_t>((subtype & 0x0FU) << 4);
  out[1] = 0x00U;
  store_le16(out + 2U, 0x003CU);
  std::memcpy(out + 4U, addr1, 6U);
  std::memcpy(out + 10U, addr2, 6U);
  std::memcpy(out + 16U, addr3, 6U);
  store_le16(out + 22U, static_cast<uint16_t>((seq_num & 0x0FFFU) << 4));
}

}  // namespace

WifiAp::WifiAp(mucore::hal::WifiMac& mac, crypto::Aes128BlockFn aes_fn)
    : mac_(mac),
      aes_fn_(aes_fn != nullptr ? aes_fn : crypto::default_aes128_encrypt_fn()) {}

bool WifiAp::start(const uint8_t ap_mac[6], const ApConfig& cfg,
                   uint64_t now_us) {
  if (ap_mac == nullptr || cfg.ssid == nullptr || cfg.ssid[0] == '\0') {
    return false;
  }
  if (running_) stop();

  std::memcpy(ap_mac_, ap_mac, 6U);
  if (!mac_.open(ap_mac_)) return false;

  running_ = true;
  mac_tx_submitted_ = mac_.tx_done_count() + mac_.tx_fail_count();
  last_mac_tx_fail_ = mac_.tx_fail_count();
  inflight_ = TxInFlight{};
  if (!reconfigure(cfg, now_us)) {
    stop();
    return false;
  }
  return true;
}

bool WifiAp::reconfigure(const ApConfig& cfg, uint64_t now_us) {
  if (!running_ || cfg.ssid == nullptr || cfg.ssid[0] == '\0') return false;

  const size_t slen = std::strlen(cfg.ssid);
  if (slen == 0U || slen > 32U) return false;

  const size_t plen =
      cfg.passphrase != nullptr ? std::strlen(cfg.passphrase) : 0U;
  if (plen > 0U && (plen < 8U || plen > 63U)) return false;

  for (auto& c : clients_) {
    if (c.state != ClientState::unused) {
      drop_client(c, true, 3U);
    }
  }
  eth_rx_.clear();
  for (auto& pf : ps_q_) pf.valid = false;
  mcast_q_count_ = 0U;
  inflight_ = TxInFlight{};
  now_us_ = now_us;

  std::memset(ssid_, 0, sizeof(ssid_));
  std::memcpy(ssid_, cfg.ssid, slen);
  ssid_len_ = slen;
  channel_ = (cfg.channel >= 1U && cfg.channel <= 13U) ? cfg.channel : 6U;
  beacon_interval_tu_ =
      cfg.beacon_interval_tu >= 20U ? cfg.beacon_interval_tu : 100U;
  data_rate_ = cfg.data_rate;
  use_wpa2_ = (plen >= 8U);

  if (use_wpa2_) {
    crypto::derive_pmk(cfg.passphrase, plen,
                       reinterpret_cast<const uint8_t*>(ssid_), ssid_len_,
                       pmk_);
    generate_gtk(now_us);
  } else {
    std::memset(pmk_, 0, sizeof(pmk_));
    std::memset(gtk_, 0, sizeof(gtk_));
  }

  // SoftAP RX filter: RA = ap_mac_ (programmed by mac_.open), BSSID filter OFF
  // so wildcard-BSSID Probe Requests arrive, mgmt_and_data = true.
  (void)mac_.set_channel(channel_, 0U);
  mac_.set_bssid_filter(nullptr, false);
  mac_.set_scan_filter(false, true);

  const uint64_t beacon_us = static_cast<uint64_t>(beacon_interval_tu_) * 1024ULL;
  next_beacon_us_ = now_us + beacon_us;
  last_phy_poll_us_ = now_us;
  send_beacon(now_us);
  return true;
}

void WifiAp::stop() {
  if (!running_) return;
  for (auto& c : clients_) {
    if (c.state != ClientState::unused) {
      drop_client(c, true, 3U);
    }
  }
  mac_.close();
  eth_rx_.clear();
  for (auto& pf : ps_q_) pf.valid = false;
  mcast_q_count_ = 0U;
  inflight_ = TxInFlight{};
  running_ = false;
}

size_t WifiAp::authorized_client_count() const {
  size_t n = 0U;
  for (const auto& c : clients_) {
    if (c.state == ClientState::authorized) n++;
  }
  return n;
}

bool WifiAp::has_authorized_client(const uint8_t mac[6]) const {
  if (mac == nullptr) return false;
  for (const auto& c : clients_) {
    if (c.state == ClientState::authorized && mac_equal(c.mac, mac)) {
      return true;
    }
  }
  return false;
}

bool WifiAp::any_client_sleeping() const {
  for (const auto& c : clients_) {
    if (c.state == ClientState::authorized && c.ps_sleeping) return true;
  }
  return false;
}

WifiAp::Client* WifiAp::find_client(const uint8_t mac[6]) {
  for (auto& c : clients_) {
    if (c.state != ClientState::unused && mac_equal(c.mac, mac)) {
      return &c;
    }
  }
  return nullptr;
}

WifiAp::Client* WifiAp::alloc_client(const uint8_t mac[6], uint64_t now_us) {
  if (Client* existing = find_client(mac)) {
    existing->last_seen_us = now_us;
    return existing;
  }
  // WIFI-8: prefer an unused slot; if none, only evict the oldest
  // non-authorized (incomplete auth/handshake) slot — NEVER evict an
  // authorized client for an unauthenticated Auth/Assoc frame!
  size_t victim = kMaxClients;
  uint64_t oldest_unauth_us = UINT64_MAX;
  for (size_t i = 0; i < kMaxClients; i++) {
    if (clients_[i].state == ClientState::unused) {
      victim = i;
      break;
    }
    if (clients_[i].state != ClientState::authorized &&
        clients_[i].last_seen_us < oldest_unauth_us) {
      oldest_unauth_us = clients_[i].last_seen_us;
      victim = i;
    }
  }
  if (victim >= kMaxClients) {
    return nullptr;  // All slots held by authorized STAs.
  }
  if (clients_[victim].state != ClientState::unused) {
    drop_client(clients_[victim], true, 5U);
  }
  Client& c = clients_[victim];
  c = Client{};
  std::memcpy(c.mac, mac, 6U);
  c.aid = static_cast<uint16_t>(victim + 1U);
  c.last_seen_us = now_us;
  return &c;
}

bool WifiAp::mac_tx(const uint8_t* mpdu, size_t len,
                    mucore::hal::WifiTxRate rate, bool wait_for_ack) {
  const bool ok = mac_.transmit(mpdu, len, rate, wait_for_ack);
  if (ok) mac_tx_submitted_++;
  return ok;
}

void WifiAp::drop_client(Client& c, bool send_deauth_frame, uint16_t reason) {
  if (c.state != ClientState::unused) {
    purge_ps_for(c.mac);
  }
  if (send_deauth_frame && c.state != ClientState::unused) {
    uint8_t frame[32]{};
    const size_t flen = build_deauth(frame, sizeof(frame), c.mac, ap_mac_,
                                     ap_mac_, ++tx_seq_, reason);
    if (flen > 0U) {
      (void)mac_tx(frame, flen, mucore::hal::WifiTxRate::g_6m, false);
    }
  }
  c = Client{};
}

void WifiAp::send_rate_limited_deauth(const uint8_t dst_mac[6], uint16_t reason,
                                      uint64_t now_us) {
  if (last_class3_deauth_us_ == 0ULL ||
      (now_us - last_class3_deauth_us_) >= 500000ULL) {
    uint8_t frame[32]{};
    const size_t flen = build_deauth(frame, sizeof(frame), dst_mac, ap_mac_,
                                     ap_mac_, ++tx_seq_, reason);
    if (flen > 0U) {
      (void)mac_tx(frame, flen, mucore::hal::WifiTxRate::g_6m, false);
    }
    last_class3_deauth_us_ = now_us;
  }
}

void WifiAp::derive_random_bytes(uint8_t* out, size_t n, uint64_t now_us) {
  // Hardware TRNG (ESP32-C3 WDEV_RND_REG) + SHA-1 CTR DRBG (zero heap).
  uint8_t seed[56]{};
  std::memcpy(seed, ap_mac_, 6U);
  std::memcpy(seed + 6U, pmk_, 16U);
  store_le64(seed + 22U, now_us);
  size_t seed_len = 34U;
#if defined(MUCORE_ESP32C3)
  for (size_t i = 0U; i < 5U; i++) {
    for (volatile int spin = 0; spin < 32; spin++) {
    }
    const uint32_t r = mucore::mmio::read(WDEV_RND_REG);
    std::memcpy(seed + 34U + i * 4U, &r, 4U);
  }
  seed_len = 54U;
#endif
  size_t done = 0U;
  while (done < n) {
    const uint32_t ctr = rng_counter_++;
    seed[30] = static_cast<uint8_t>(ctr & 0xFFU);
    seed[31] = static_cast<uint8_t>((ctr >> 8) & 0xFFU);
    seed[32] = static_cast<uint8_t>((ctr >> 16) & 0xFFU);
    seed[33] = static_cast<uint8_t>((ctr >> 24) & 0xFFU);
    uint8_t digest[20]{};
    crypto::sha1(seed, seed_len, digest);
    const size_t take = (n - done) < 20U ? (n - done) : 20U;
    std::memcpy(out + done, digest, take);
    done += take;
  }
}

void WifiAp::generate_gtk(uint64_t now_us) {
  gtk_id_ = (gtk_id_ == 1U) ? 2U : 1U;
  gtk_tx_pn_ = 1ULL;
  derive_random_bytes(gtk_, sizeof(gtk_), now_us ^ 0xA55A12345678ULL);
}

size_t WifiAp::build_beacon_or_probe_body(uint8_t* out, size_t cap,
                                          uint8_t subtype,
                                          const uint8_t dst_mac[6],
                                          uint64_t now_us, bool include_tim) {
  if (cap < 64U) return 0U;
  write_mgmt_hdr(out, subtype, dst_mac, ap_mac_, ap_mac_, ++tx_seq_);
  size_t pos = 24U;
  // Fixed parameters (12 bytes): Timestamp (8) + Beacon Interval (2) + Cap (2)
  store_le64(out + pos, now_us);
  pos += 8U;
  store_le16(out + pos, beacon_interval_tu_);
  pos += 2U;
  const uint16_t cap_info =
      static_cast<uint16_t>(0x0421U | (use_wpa2_ ? 0x0010U : 0x0000U));
  store_le16(out + pos, cap_info);
  pos += 2U;

  if (!append_ie(out, cap, pos, 0U, reinterpret_cast<const uint8_t*>(ssid_),
                 ssid_len_)) {
    return 0U;
  }
  if (!append_ie(out, cap, pos, 1U, kSupportedRates, sizeof(kSupportedRates))) {
    return 0U;
  }
  if (!append_ie(out, cap, pos, 3U, &channel_, 1U)) {
    return 0U;
  }
  if (include_tim) {
    // IEEE 802.11 §9.4.2.5 TIM IE: DTIM Count=0, DTIM Period=1.
    // Bitmap Control bit 0 = buffered group (multicast/broadcast) traffic;
    // Partial Virtual Bitmap bit `c.aid` = buffered unicast traffic.
    uint8_t pvb = 0U;
    for (const auto& c : clients_) {
      if (c.state == ClientState::authorized && c.ps_sleeping &&
          c.aid >= 1U && c.aid <= 7U && ps_count_for(c.mac) > 0U) {
        pvb |= static_cast<uint8_t>(1U << c.aid);
      }
    }
    const uint8_t bmc = (mcast_q_count_ > 0U) ? 0x01U : 0x00U;
    const uint8_t tim[4] = {0x00U, 0x01U, bmc, pvb};
    if (!append_ie(out, cap, pos, 5U, tim, sizeof(tim))) return 0U;
  }
  static constexpr uint8_t kErp[1] = {0x00U};
  if (!append_ie(out, cap, pos, 42U, kErp, sizeof(kErp))) return 0U;
  if (!append_ie(out, cap, pos, 50U, kExtSupportedRates,
                 sizeof(kExtSupportedRates))) {
    return 0U;
  }
  if (use_wpa2_) {
    const size_t rsn_len = build_wpa2_rsn_ie(out + pos, cap - pos, 4U);
    if (rsn_len == 0U) return 0U;
    pos += rsn_len;
  }
  return pos;
}

void WifiAp::flush_dtim_mcast() {
  if (mcast_q_count_ == 0U) return;
  if (authorized_client_count() == 0U) {
    mcast_q_count_ = 0U;
    return;
  }
  // Transmit at most 3 group frames per DTIM beacon so we never fill
  // WifiMac::tx_ring_ (depth 8) and starve unicast TCP ACKs / WebSockets.
  const size_t send_n = mcast_q_count_ < 3U ? mcast_q_count_ : 3U;
  for (size_t i = 0; i < send_n; i++) {
    const EthSlot& s = mcast_q_[i];
    if (s.len < 14U) continue;
    const uint8_t* dst = s.data;
    const uint8_t* src = s.data + 6U;
    const uint16_t ethertype = load_be16(s.data + 12U);
    const uint8_t* payload = s.data + 14U;
    const size_t payload_len = s.len - 14U;
    const bool more_data = (i + 1U < send_n);
    if (transmit_data_to(dst, src, ethertype, payload, payload_len, gtk_,
                         gtk_id_, gtk_tx_pn_, use_wpa2_, false,
                         mucore::hal::WifiTxRate::g_6m, more_data)) {
      stats_.data_tx++;
      stats_.ps_flushed++;
    }
  }
  const size_t rem = mcast_q_count_ - send_n;
  for (size_t i = 0; i < rem; i++) {
    const EthSlot& src = mcast_q_[send_n + i];
    mcast_q_[i].len = src.len;
    if (src.len > 0U) {
      std::memcpy(mcast_q_[i].data, src.data, src.len);
    }
  }
  mcast_q_count_ = rem;
}

void WifiAp::send_beacon(uint64_t now_us) {
  const size_t len = build_beacon_or_probe_body(
      tx_mpdu_buf_, sizeof(tx_mpdu_buf_), kMgmtBeacon, kBcastMac, now_us, true);
  if (len > 0U &&
      mac_tx(tx_mpdu_buf_, len, mucore::hal::WifiTxRate::b_1m, false)) {
    stats_.beacons_tx++;
  }
  // Release any group-addressed frames buffered for sleeping STAs immediately
  // after the DTIM beacon (H13 / IEEE 802.11 §11.2.3.2).
  flush_dtim_mcast();
}

void WifiAp::send_probe_resp(const uint8_t dst_mac[6], uint64_t now_us) {
  const size_t len = build_beacon_or_probe_body(
      tx_mpdu_buf_, sizeof(tx_mpdu_buf_), kMgmtProbeResp, dst_mac, now_us,
      false);
  if (len > 0U &&
      mac_tx(tx_mpdu_buf_, len, mucore::hal::WifiTxRate::b_1m, false)) {
    stats_.probe_resp_tx++;
  }
}

void WifiAp::send_auth_resp(const uint8_t dst_mac[6], uint16_t status) {
  uint8_t frame[32]{};
  write_mgmt_hdr(frame, kMgmtAuth, dst_mac, ap_mac_, ap_mac_, ++tx_seq_);
  store_le16(frame + 24U, 0U);  // Open System
  store_le16(frame + 26U, 2U);  // Auth sequence #2 (AP -> STA)
  store_le16(frame + 28U, status);
  (void)mac_tx(frame, 30U, mucore::hal::WifiTxRate::g_6m, true);
}

void WifiAp::send_assoc_resp(const uint8_t dst_mac[6], bool reassoc,
                             uint16_t aid, uint16_t status) {
  uint8_t frame[96]{};
  const uint8_t sub = reassoc ? 3U : kMgmtAssocResp;
  write_mgmt_hdr(frame, sub, dst_mac, ap_mac_, ap_mac_, ++tx_seq_);
  const uint16_t cap_info =
      static_cast<uint16_t>(0x0421U | (use_wpa2_ ? 0x0010U : 0x0000U));
  store_le16(frame + 24U, cap_info);
  store_le16(frame + 26U, status);
  store_le16(frame + 28U, static_cast<uint16_t>(0xC000U | (aid & 0x3FFFU)));
  size_t pos = 30U;
  (void)append_ie(frame, sizeof(frame), pos, 1U, kSupportedRates,
                  sizeof(kSupportedRates));
  (void)append_ie(frame, sizeof(frame), pos, 50U, kExtSupportedRates,
                  sizeof(kExtSupportedRates));
  (void)mac_tx(frame, pos, mucore::hal::WifiTxRate::g_6m, true);
}

bool WifiAp::transmit_data_to(const uint8_t addr1[6], const uint8_t src_mac[6],
                              uint16_t ethertype, const uint8_t* payload,
                              size_t payload_len, const uint8_t* tk_or_gtk,
                              uint8_t key_id, uint64_t& pn, bool encrypt,
                              bool wait_for_ack, mucore::hal::WifiTxRate rate,
                              bool more_data, bool retry_flag,
                              const uint16_t* explicit_seq,
                              const uint64_t* explicit_pn) {
  uint8_t hdr[24]{};
  const uint16_t seq = (explicit_seq != nullptr) ? *explicit_seq : ++tx_seq_;
  const uint64_t use_pn = (explicit_pn != nullptr) ? *explicit_pn : pn;
  // FromDS = 1, ToDS = 0: addr1 = DA, addr2 = BSSID (AP), addr3 = SA.
  if (build_data_header(hdr, sizeof(hdr), false, true, addr1, ap_mac_, src_mac,
                        seq) != 24U) {
    return false;
  }
  if (!wait_for_ack) {
    // IEEE 802.11 §9.2.4.2: Duration = 0 for group-addressed (no ACK) frames.
    hdr[2] = 0x00U;
    hdr[3] = 0x00U;
  }
  if (more_data) {
    hdr[1] |= 0x20U;  // Frame Control More Data bit (IEEE 802.11 §9.2.4.1.8)
  }
  if (retry_flag) {
    hdr[1] |= 0x08U;  // Frame Control Retry bit (IEEE 802.11 §9.2.4.1.5)
  }
  const size_t llc_len = build_llc_snap(llc_scratch_, sizeof(llc_scratch_),
                                        ethertype, payload, payload_len);
  if (llc_len == 0U) return false;

  size_t mpdu_len = 0U;
  if (encrypt) {
    if (tk_or_gtk == nullptr) return false;
    mpdu_len = crypto::ccmp_encrypt(tk_or_gtk, key_id, use_pn, hdr, 24U,
                                    llc_scratch_, llc_len, tx_mpdu_buf_,
                                    sizeof(tx_mpdu_buf_), aes_fn_);
    if (mpdu_len == 0U) return false;
  } else {
    if (24U + llc_len > sizeof(tx_mpdu_buf_)) return false;
    std::memcpy(tx_mpdu_buf_, hdr, 24U);
    std::memcpy(tx_mpdu_buf_ + 24U, llc_scratch_, llc_len);
    mpdu_len = 24U + llc_len;
  }

  const bool ok = mac_tx(tx_mpdu_buf_, mpdu_len, rate, wait_for_ack);
  if (ok && encrypt && explicit_pn == nullptr) {
    pn++;
  }
  return ok;
}

bool WifiAp::send_eapol_to_client(Client& c, const uint8_t* eapol,
                                  size_t eapol_len, bool encrypt) {
  return transmit_data_to(c.mac, ap_mac_, kEtherTypeEapol, eapol, eapol_len,
                          c.tk, 0U, c.tx_pn, encrypt, true,
                          mucore::hal::WifiTxRate::g_6m);
}

void WifiAp::send_eapol_m1(Client& c, uint64_t now_us) {
  uint8_t m1[160]{};
  const uint16_t info = static_cast<uint16_t>(
      kKeyInfoVersionAes | kKeyInfoPairwise | kKeyInfoAck);
  const size_t len = build_eapol_key(m1, sizeof(m1), info, 16U,
                                     c.replay_counter, c.anonce, nullptr, 0U,
                                     nullptr);
  if (len > 0U) {
    (void)send_eapol_to_client(c, m1, len, false);
    c.last_eapol_tx_us = now_us;
  }
}

void WifiAp::send_eapol_m3(Client& c, uint64_t now_us) {
  // Key Data plaintext = RSN IE (22 B) + GTK KDE (24 B) + 0xDD 0x00 pad (2 B) = 48 B.
  uint8_t plain_kd[64]{};
  size_t pos = build_wpa2_rsn_ie(plain_kd, sizeof(plain_kd), 4U);
  if (pos != 22U) return;

  // GTK KDE (IEEE 802.11i Table 12-6): Type=0xDD, Len=22, OUI=00:0F:AC, DataType=1.
  plain_kd[pos++] = 0xDDU;
  plain_kd[pos++] = 22U;
  plain_kd[pos++] = 0x00U;
  plain_kd[pos++] = 0x0FU;
  plain_kd[pos++] = 0xACU;
  plain_kd[pos++] = 0x01U;
  plain_kd[pos++] = static_cast<uint8_t>(gtk_id_ & 0x03U);
  plain_kd[pos++] = 0x00U;
  std::memcpy(plain_kd + pos, gtk_, 16U);
  pos += 16U;

  // Pad to 8-byte boundary with 0xDD followed by 0x00s (RFC 3394 / 802.11i).
  if ((pos & 7U) != 0U) {
    plain_kd[pos++] = 0xDDU;
    while ((pos & 7U) != 0U) {
      plain_kd[pos++] = 0x00U;
    }
  }

  uint8_t wrapped_kd[80]{};
  size_t wrapped_len = 0U;
  if (!crypto::aes_key_wrap(c.kek, plain_kd, pos, wrapped_kd,
                            sizeof(wrapped_kd), wrapped_len, aes_fn_)) {
    return;
  }

  uint8_t m3[256]{};
  const uint16_t info = static_cast<uint16_t>(
      kKeyInfoVersionAes | kKeyInfoPairwise | kKeyInfoInstall | kKeyInfoAck |
      kKeyInfoMic | kKeyInfoSecure | kKeyInfoEncrypted);
  // Build with MIC zeroed first so we can stamp Key RSC = current GTK PN
  // before computing the HMAC-SHA1 MIC (WIFI-5 / IEEE 802.11i §12.7.2).
  const size_t m3_len =
      build_eapol_key(m3, sizeof(m3), info, 16U, c.replay_counter, c.anonce,
                      wrapped_kd, static_cast<uint16_t>(wrapped_len), nullptr);
  if (m3_len >= 99U) {
    const uint64_t rsc = gtk_tx_pn_ > 1ULL ? (gtk_tx_pn_ - 1ULL) : 0ULL;
    for (int i = 0; i < 6; i++) {
      m3[4U + 61U + i] = static_cast<uint8_t>((rsc >> (i * 8)) & 0xFFU);
    }
    uint8_t hmac[20]{};
    crypto::hmac_sha1(c.kck, 16U, m3, m3_len, hmac);
    std::memcpy(m3 + 4U + 77U, hmac, 16U);

    (void)send_eapol_to_client(c, m3, m3_len, false);
    c.last_eapol_tx_us = now_us;
  }
}

void WifiAp::handle_eapol(Client& c, const uint8_t* eapol, size_t eapol_len,
                          uint64_t now_us) {
  if (!use_wpa2_) return;
  EapolKeyFrame kf{};
  if (!parse_eapol_key(eapol, eapol_len, kf)) return;

  const bool pairwise = (kf.key_info & kKeyInfoPairwise) != 0U;
  const bool ack = (kf.key_info & kKeyInfoAck) != 0U;
  const bool mic = (kf.key_info & kKeyInfoMic) != 0U;
  const bool secure = (kf.key_info & kKeyInfoSecure) != 0U;
  if (!pairwise || ack || !mic) return;

  // Message 2 of 4-way handshake (STA -> AP): Pairwise=1, Mic=1, Secure=0.
  if (c.state == ClientState::eapol_m1 && !secure) {
    if (kf.replay_counter != c.replay_counter) return;
    uint8_t ptk[48]{};
    crypto::derive_ptk_384(pmk_, ap_mac_, c.mac, c.anonce, kf.key_nonce, ptk);
    if (!verify_eapol_mic(ptk, eapol, eapol_len)) {
      // WIFI-12: discard bad-MIC M2 silently instead of immediate deauth
      // (prevents off-path handshake DoS; wrong PSK still times out cleanly).
      stats_.handshakes_fail++;
      return;
    }
    std::memcpy(c.kck, ptk, 16U);
    std::memcpy(c.kek, ptk + 16U, 16U);
    std::memcpy(c.tk, ptk + 32U, 16U);
    c.replay_counter++;
    c.state = ClientState::eapol_m3;
    c.eapol_retries = 0U;
    c.last_seen_us = now_us;
    send_eapol_m3(c, now_us);
    return;
  }

  // Message 4 of 4-way handshake (STA -> AP): Pairwise=1, Mic=1, Secure=1.
  if (c.state == ClientState::eapol_m3 && secure) {
    if (kf.replay_counter != c.replay_counter) return;
    if (!verify_eapol_mic(c.kck, eapol, eapol_len)) {
      stats_.handshakes_fail++;
      return;
    }
    c.ptk_installed = true;
    c.tx_pn = 1ULL;
    std::memset(c.rx_pn, 0, sizeof(c.rx_pn));
    c.state = ClientState::authorized;
    c.last_seen_us = now_us;
    stats_.handshakes_ok++;
  }
}

void WifiAp::handle_mgmt(const MacHeader& hdr, const uint8_t* mpdu, size_t len,
                         uint64_t now_us) {
  if (hdr.subtype == kMgmtProbeReq) {
    bool match = true;
    size_t pos = hdr.header_len;
    while (pos + 2U <= len) {
      const uint8_t id = mpdu[pos];
      const uint8_t ie_len = mpdu[pos + 1U];
      pos += 2U;
      if (pos + ie_len > len) break;
      if (id == 0U) {
        match = (ie_len == 0U) ||
                (ie_len == ssid_len_ &&
                 std::memcmp(mpdu + pos, ssid_, ssid_len_) == 0);
        break;
      }
      pos += ie_len;
    }
    if (match) {
      send_probe_resp(hdr.addr2, now_us);
    }
    return;
  }

  // Remaining management frames must address our AP MAC.
  if (!mac_equal(hdr.addr1, ap_mac_)) return;

  if (hdr.subtype == kMgmtAuth) {
    if (len < hdr.header_len + 6U) return;
    const uint16_t alg = load_le16(mpdu + hdr.header_len);
    const uint16_t seq = load_le16(mpdu + hdr.header_len + 2U);
    if (alg != 0U || seq != 1U) {
      send_auth_resp(hdr.addr2, 13U);  // Unsupported auth algorithm
      return;
    }
    Client* c = alloc_client(hdr.addr2, now_us);
    if (c == nullptr) {
      send_auth_resp(hdr.addr2, 17U);  // AP unable to handle additional STAs
      return;
    }
    // If an already-authorized client re-authenticates, reset its session.
    c->state = ClientState::authenticated;
    c->ptk_installed = false;
    c->ps_sleeping = false;
    c->ps_poll_credits = 0U;
    c->has_rx_seq = false;
    c->last_seen_us = now_us;
    stats_.auth_ok++;
    send_auth_resp(hdr.addr2, 0U);
    return;
  }

  if (hdr.subtype == kMgmtAssocReq || hdr.subtype == 2U /* ReassocReq */) {
    // WIFI-8: Reject Association without prior Authentication (Class 2).
    Client* c = find_client(hdr.addr2);
    if (c == nullptr || c->state == ClientState::unused) {
      send_rate_limited_deauth(hdr.addr2, 6U, now_us);
      return;
    }
    c->last_seen_us = now_us;

    // WIFI-12: If a retried AssocReq arrives while we already sent M1,
    // acknowledge AssocResp without rotating ANonce and resetting the handshake.
    const bool is_retry = (mpdu[1] & 0x08U) != 0U;
    if (is_retry && c->state == ClientState::eapol_m1) {
      send_assoc_resp(c->mac, hdr.subtype == 2U, c->aid, 0U);
      return;
    }

    stats_.assoc_ok++;
    send_assoc_resp(c->mac, hdr.subtype == 2U, c->aid, 0U);

    if (!use_wpa2_) {
      c->state = ClientState::authorized;
      c->ptk_installed = false;
    } else {
      c->state = ClientState::eapol_m1;
      c->ptk_installed = false;
      c->eapol_retries = 0U;
      c->replay_counter = 1ULL;
      derive_random_bytes(c->anonce, sizeof(c->anonce),
                          now_us ^ (static_cast<uint64_t>(c->aid) << 40));
      send_eapol_m1(*c, now_us);
    }
    return;
  }

  if (hdr.subtype == kMgmtDeauth || hdr.subtype == kMgmtDisassoc) {
    if (Client* c = find_client(hdr.addr2)) {
      drop_client(*c, false);
    }
  }
}

bool WifiAp::send_or_queue_group(const uint8_t dst[6], const uint8_t src[6],
                                 uint16_t ethertype, const uint8_t* payload,
                                 size_t payload_len) {
  if (authorized_client_count() == 0U) return false;
  if (14U + payload_len > kMaxEthFrameBytes) return false;

  if (any_client_sleeping()) {
    // H13: Buffer group-addressed frames for delivery right after next DTIM
    // beacon when at least one authorized station is in Power Save (PM=1).
    const bool was_full = (mcast_q_count_ >= kMcastQueueDepth);
    if (was_full) {
      for (size_t i = 0; i + 1U < kMcastQueueDepth; i++) {
        const EthSlot& src_slot = mcast_q_[i + 1U];
        mcast_q_[i].len = src_slot.len;
        if (src_slot.len > 0U) {
          std::memcpy(mcast_q_[i].data, src_slot.data, src_slot.len);
        }
      }
      mcast_q_count_ = kMcastQueueDepth - 1U;
    }
    EthSlot& s = mcast_q_[mcast_q_count_++];
    s.len = static_cast<uint16_t>(14U + payload_len);
    std::memcpy(s.data, dst, 6U);
    std::memcpy(s.data + 6U, src, 6U);
    s.data[12] = static_cast<uint8_t>((ethertype >> 8) & 0xFFU);
    s.data[13] = static_cast<uint8_t>(ethertype & 0xFFU);
    if (payload_len > 0U) {
      std::memcpy(s.data + 14U, payload, payload_len);
    }
    if (!was_full) stats_.ps_buffered++;
    return true;
  }

  // Keep WifiMac::tx_ring_ responsive for unicast TCP/HTTP/WS: drop best-effort
  // IPv4 multicast if 3+ frames are already pending on the radio (never drop ARP).
  if (ethertype == 0x0800U) {
    const uint32_t completed = mac_.tx_done_count() + mac_.tx_fail_count();
    const int32_t queued = static_cast<int32_t>(mac_tx_submitted_ - completed);
    if (queued >= 3) return false;
  }

  const bool ok = transmit_data_to(dst, src, ethertype, payload, payload_len,
                                   gtk_, gtk_id_, gtk_tx_pn_, use_wpa2_, false,
                                   mucore::hal::WifiTxRate::g_6m);
  if (ok) stats_.data_tx++;
  return ok;
}

void WifiAp::handle_data(const MacHeader& hdr, const uint8_t* mpdu, size_t len,
                         uint64_t now_us) {
  if (!hdr.to_ds || hdr.from_ds) return;
  if (!mac_equal(hdr.addr1, ap_mac_)) return;

  Client* c = find_client(hdr.addr2);
  if (c == nullptr || c->state == ClientState::unused) {
    send_rate_limited_deauth(hdr.addr2, 7U, now_us);
    return;
  }
  c->last_seen_us = now_us;

  // Track IEEE 802.11 Power Management bit (FC1 bit 4 = 0x10) on every Data /
  // Null Data / QoS Null frame from this client.
  const bool pm = (mpdu[1] & 0x10U) != 0U;
  if (c->state == ClientState::authorized) {
    if (pm && !c->ps_sleeping) {
      c->ps_sleeping = true;
      stats_.pm_sleep_rx++;
    } else if (!pm && c->ps_sleeping) {
      c->ps_sleeping = false;
      c->ps_poll_credits = 0U;
      stats_.pm_wake_rx++;
      pump_tx(now_us);
    }
  }

  // Ignore Null Data / QoS Null keepalive frames (subtype bit 2 set) after
  // updating activity timestamp and Power-Save state.
  if ((hdr.subtype & 0x04U) != 0U) return;

  // WIFI-11: Deduplicate MAC retransmissions on open APs via Sequence Control.
  const uint16_t seq_ctrl = load_le16(mpdu + 22U);
  if (!hdr.protected_frame) {
    if ((mpdu[1] & 0x08U) != 0U && c->has_rx_seq &&
        seq_ctrl == c->last_rx_seq_ctrl) {
      stats_.replay_drop++;
      return;
    }
    c->last_rx_seq_ctrl = seq_ctrl;
    c->has_rx_seq = true;
  }

  const uint8_t* llc_body = nullptr;
  size_t llc_len = 0U;

  if (hdr.protected_frame) {
    if (!use_wpa2_ || !c->ptk_installed) return;
    uint64_t pn = 0ULL;
    uint8_t key_id = 0U;
    if (!crypto::ccmp_peek_header(mpdu, len, pn, key_id) || key_id != 0U) {
      return;
    }
    const size_t tid_slot =
        hdr.is_qos ? static_cast<size_t>(hdr.qos_tid & 0x0FU) : 16U;
    if (pn <= c->rx_pn[tid_slot]) {
      stats_.replay_drop++;
      return;
    }
    size_t pt_len = 0U;
    if (!crypto::ccmp_decrypt(c->tk, mpdu, len, llc_scratch_,
                              sizeof(llc_scratch_), pt_len, pn, key_id,
                              aes_fn_)) {
      stats_.decrypt_fail++;
      return;
    }
    c->rx_pn[tid_slot] = pn;
    llc_body = llc_scratch_;
    llc_len = pt_len;
  } else {
    if (len <= hdr.header_len) return;
    llc_body = mpdu + hdr.header_len;
    llc_len = len - hdr.header_len;
  }

  uint16_t ethertype = 0U;
  const uint8_t* payload = nullptr;
  size_t payload_len = 0U;
  if (!parse_llc_snap(llc_body, llc_len, ethertype, payload, payload_len)) {
    return;
  }

  if (ethertype == kEtherTypeEapol) {
    handle_eapol(*c, payload, payload_len, now_us);
    return;
  }

  if (c->state != ClientState::authorized) return;
  if (use_wpa2_ && !hdr.protected_frame) return;

  // Deliver Ethernet II frame (dst=addr3, src=addr2, ethertype, payload) to
  // lwIP RX queue.
  if (14U + payload_len > kMaxEthFrameBytes) return;
  EthSlot slot;
  slot.len = static_cast<uint16_t>(14U + payload_len);
  std::memcpy(slot.data, hdr.addr3, 6U);
  std::memcpy(slot.data + 6U, hdr.addr2, 6U);
  slot.data[12] = static_cast<uint8_t>((ethertype >> 8) & 0xFFU);
  slot.data[13] = static_cast<uint8_t>(ethertype & 0xFFU);
  if (payload_len > 0U) {
    std::memcpy(slot.data + 14U, payload, payload_len);
  }
  (void)eth_rx_.push(slot);
  stats_.data_rx++;

  // Intra-BSS relay: forward unicast frames addressed to another associated
  // client, and forward multicast/broadcast frames to other stations when >1
  // authorized client is connected (WIFI-7).
  const bool is_mcast = (hdr.addr3[0] & 0x01U) != 0U;
  if (is_mcast) {
    if (authorized_client_count() > 1U) {
      (void)send_or_queue_group(hdr.addr3, hdr.addr2, ethertype, payload,
                                payload_len);
    }
  } else if (!mac_equal(hdr.addr3, ap_mac_)) {
    if (Client* dst_c = find_client(hdr.addr3)) {
      if (dst_c != c && dst_c->state == ClientState::authorized) {
        (void)enqueue_unicast_frame(dst_c->mac, slot.data, slot.len,
                                    dst_c->ps_sleeping);
        pump_tx(now_us);
      }
    }
  }
}

void WifiAp::handle_rx_mpdu(const uint8_t* mpdu, size_t len, uint64_t now_us) {
  if (mpdu == nullptr || len < 16U) return;
  const uint8_t type = static_cast<uint8_t>((mpdu[0] >> 2) & 0x03U);
  const uint8_t subtype = static_cast<uint8_t>((mpdu[0] >> 4) & 0x0FU);
  // IEEE 802.11 Control PS-Poll (16 bytes: FC[2], AID[2], BSSID[6], TA[6]).
  if (type == 1U && subtype == 10U) {
    if (mac_equal(mpdu + 4U, ap_mac_)) {
      if (Client* c = find_client(mpdu + 10U)) {
        if (c->state == ClientState::authorized) {
          c->last_seen_us = now_us;
          if (c->ps_poll_credits < 8U) c->ps_poll_credits++;
          pump_tx(now_us);
        }
      }
    }
    return;
  }

  MacHeader hdr{};
  if (!parse_mac_header(mpdu, len, hdr)) return;
  if (hdr.type == kFrameTypeMgmt) {
    handle_mgmt(hdr, mpdu, len, now_us);
  } else if (hdr.type == kFrameTypeData) {
    handle_data(hdr, mpdu, len, now_us);
  }
}

bool WifiAp::enqueue_unicast_frame(const uint8_t dst_mac[6],
                                   const uint8_t* eth_frame, size_t len,
                                   bool ps_buffered) {
  if (eth_frame == nullptr || len < 14U || len > kMaxEthFrameBytes) {
    return false;
  }
  for (auto& pf : ps_q_) {
    if (!pf.valid) {
      pf.valid = true;
      pf.was_ps_buffered = ps_buffered;
      pf.has_mpdu_seq = false;
      pf.mpdu_seq = 0U;
      pf.mpdu_pn = 0ULL;
      pf.retries = 0U;
      std::memcpy(pf.dst_mac, dst_mac, 6U);
      pf.enqueued_us = now_us_;
      pf.len = static_cast<uint16_t>(len);
      std::memcpy(pf.data, eth_frame, len);
      if (ps_buffered) stats_.ps_buffered++;
      return true;
    }
  }
  return false;
}

size_t WifiAp::ps_count_for(const uint8_t mac[6]) const {
  size_t n = 0U;
  for (const auto& pf : ps_q_) {
    if (pf.valid && mac_equal(pf.dst_mac, mac)) n++;
  }
  return n;
}

void WifiAp::remove_queue_index(size_t idx) {
  if (idx >= kPsQueueDepth) return;
  if (inflight_.active) {
    if (inflight_.q_index == idx) {
      inflight_.cancelled = true;
    } else if (inflight_.q_index > idx) {
      inflight_.q_index--;
    }
  }
  // Compact only populated slots and copy only `len` bytes per frame (avoids
  // shifting 15 x 1.5 KiB empty slots on every unicast TX completion).
  size_t last = idx;
  for (size_t j = idx; j + 1U < kPsQueueDepth; j++) {
    const PsFrame& src = ps_q_[j + 1U];
    if (!src.valid) {
      last = j;
      break;
    }
    PsFrame& dst = ps_q_[j];
    dst.valid = true;
    dst.was_ps_buffered = src.was_ps_buffered;
    dst.has_mpdu_seq = src.has_mpdu_seq;
    dst.mpdu_seq = src.mpdu_seq;
    dst.mpdu_pn = src.mpdu_pn;
    dst.retries = src.retries;
    std::memcpy(dst.dst_mac, src.dst_mac, 6U);
    dst.enqueued_us = src.enqueued_us;
    dst.len = src.len;
    if (src.len > 0U) {
      std::memcpy(dst.data, src.data, src.len);
    }
    last = j + 1U;
  }
  ps_q_[last].valid = false;
}

void WifiAp::pump_tx(uint64_t now_us) {
  for (int step = 0; step < 8; step++) {
    const uint32_t done = mac_.tx_done_count();
    const uint32_t fail = mac_.tx_fail_count();
    const uint32_t completed = done + fail;

    if (inflight_.active) {
      const bool finished =
          static_cast<int32_t>(completed - inflight_.target_completed) >= 0;
      const bool timed_out = (now_us - inflight_.started_us) >= 100000ULL;
      if (!finished && !timed_out) {
        return;
      }
      const bool failed = finished && (fail != inflight_.fail_before);
      const bool cancelled = inflight_.cancelled;
      const size_t idx = inflight_.q_index;
      inflight_.active = false;
      inflight_.cancelled = false;

      if (!cancelled && idx < kPsQueueDepth && ps_q_[idx].valid) {
        Client* c = find_client(ps_q_[idx].dst_mac);
        if (!failed || c == nullptr || c->state != ClientState::authorized) {
          if (!failed) {
            stats_.data_tx++;
            if (ps_q_[idx].was_ps_buffered) stats_.ps_flushed++;
          }
          remove_queue_index(idx);
        } else if (c->ps_sleeping) {
          if (!ps_q_[idx].was_ps_buffered) {
            ps_q_[idx].was_ps_buffered = true;
            stats_.ps_buffered++;
          }
          ps_q_[idx].retries = 0U;
        } else if (ps_q_[idx].retries < kMaxTxRetries) {
          ps_q_[idx].retries++;
          stats_.tx_retries++;
        } else {
          stats_.tx_retry_drops++;
          remove_queue_index(idx);
        }
      }
    }

    if (static_cast<int32_t>(completed - mac_tx_submitted_) < 0) {
      return;
    }

    size_t pick = kPsQueueDepth;
    Client* pick_client = nullptr;
    for (size_t i = 0; i < kPsQueueDepth;) {
      if (!ps_q_[i].valid) {
        i++;
        continue;
      }
      Client* c = find_client(ps_q_[i].dst_mac);
      if (c == nullptr || c->state != ClientState::authorized) {
        remove_queue_index(i);
        continue;
      }
      if (!c->ps_sleeping || c->ps_poll_credits > 0U) {
        pick = i;
        pick_client = c;
        break;
      }
      i++;
    }
    if (pick >= kPsQueueDepth || pick_client == nullptr) return;

    PsFrame& pf = ps_q_[pick];
    const bool has_more = ps_count_for(pick_client->mac) > 1U;
    const bool is_retry = pf.retries > 0U;

    if (!pf.has_mpdu_seq) {
      pf.mpdu_seq = ++tx_seq_;
      pf.mpdu_pn = use_wpa2_ ? pick_client->tx_pn++ : 0ULL;
      pf.has_mpdu_seq = true;
    }

    mucore::hal::WifiTxRate rate = data_rate_;
    if (pf.retries == 1U) {
      rate = mucore::hal::WifiTxRate::g_12m;
    } else if (pf.retries >= 2U) {
      rate = mucore::hal::WifiTxRate::g_6m;
    }

    const uint8_t* eth = pf.data;
    const uint8_t* src = eth + 6U;
    const uint16_t ethertype = load_be16(eth + 12U);
    const uint8_t* payload = eth + 14U;
    const size_t payload_len = pf.len - 14U;
    const uint32_t fail_before = mac_.tx_fail_count();

    if (!transmit_data_to(pick_client->mac, src, ethertype, payload,
                          payload_len, pick_client->tk, 0U, pick_client->tx_pn,
                          use_wpa2_, true, rate, has_more, is_retry,
                          &pf.mpdu_seq, &pf.mpdu_pn)) {
      return;
    }

    if (pick_client->ps_sleeping && pick_client->ps_poll_credits > 0U) {
      pick_client->ps_poll_credits--;
    }
    inflight_.active = true;
    inflight_.cancelled = false;
    inflight_.q_index = pick;
    inflight_.target_completed = mac_tx_submitted_;
    inflight_.fail_before = fail_before;
    inflight_.started_us = now_us;
  }
}

void WifiAp::purge_ps_for(const uint8_t mac[6]) {
  size_t i = 0U;
  while (i < kPsQueueDepth) {
    if (ps_q_[i].valid && mac_equal(ps_q_[i].dst_mac, mac)) {
      remove_queue_index(i);
    } else {
      i++;
    }
  }
}

void WifiAp::expire_ps_frames(uint64_t now_us) {
  size_t i = 0U;
  while (i < kPsQueueDepth) {
    if (ps_q_[i].valid &&
        !(inflight_.active && !inflight_.cancelled && inflight_.q_index == i) &&
        (now_us - ps_q_[i].enqueued_us) >= kPsFrameMaxAgeUs) {
      remove_queue_index(i);
    } else {
      i++;
    }
  }
}

void WifiAp::poll(uint64_t now_us) {
  if (!running_) return;
  now_us_ = now_us;

  // Drain received MPDUs from MAC ring.
  mucore::hal::WifiRxMeta meta{};
  for (int i = 0; i < 16; i++) {
    const size_t n = mac_.receive(rx_mpdu_buf_, sizeof(rx_mpdu_buf_), meta);
    if (n == 0U) break;
    handle_rx_mpdu(rx_mpdu_buf_, n, now_us);
  }

  expire_ps_frames(now_us);
  pump_tx(now_us);

  const uint32_t tf = mac_.tx_fail_count();
  if (tf != last_mac_tx_fail_) {
    last_mac_tx_fail_ = tf;
#if defined(MUCORE_ESP32C3)
    stats_.last_tx_pmd = mucore::mmio::read(0x60033000U + 0x11F0U + 4U * 0x4CU);
#endif
  }

  // Periodic Beacon TX on a fixed TBTT phase grid (102.4 ms, zero drift).
  const uint64_t beacon_us = static_cast<uint64_t>(beacon_interval_tu_) * 1024ULL;
  if (next_beacon_us_ == 0ULL) {
    send_beacon(now_us);
    next_beacon_us_ = now_us + beacon_us;
  } else if (now_us >= next_beacon_us_) {
    send_beacon(now_us);
    next_beacon_us_ += beacon_us;
    if (now_us >= next_beacon_us_ + beacon_us) {
      next_beacon_us_ = now_us + beacon_us;
    }
  }

  // EAPOL retries & client timeouts.
  for (auto& c : clients_) {
    if (c.state == ClientState::unused) continue;
    if (c.state == ClientState::eapol_m1 || c.state == ClientState::eapol_m3) {
      if ((now_us - c.last_eapol_tx_us) >= kEapolRetryUs) {
        if (c.eapol_retries >= kMaxEapolRetries) {
          stats_.handshakes_fail++;
          drop_client(c, true, 15U);  // 4-way handshake timeout
        } else {
          c.eapol_retries++;
          // WIFI-5: Increment Replay Counter on every EAPOL-Key retransmission
          // per IEEE 802.11i §12.7.6.2 so compliant clients do not ignore it!
          c.replay_counter++;
          if (c.state == ClientState::eapol_m1) send_eapol_m1(c, now_us);
          else send_eapol_m3(c, now_us);
        }
      }
    } else if (c.state == ClientState::authenticated) {
      if ((now_us - c.last_seen_us) >= kClientAuthTimeoutUs) {
        // H14: send explicit Deauth on authenticated-state timeout.
        drop_client(c, true, 15U);
      }
    } else if (c.state == ClientState::authorized) {
      if ((now_us - c.last_seen_us) >= kClientIdleTimeoutUs) {
        drop_client(c, true, 4U);  // Disassociated due to inactivity
      }
    }
  }

  if ((now_us - last_phy_poll_us_) >= kPhyPollIntervalUs) {
    last_phy_poll_us_ = now_us;
    mac_.poll();
  }
}

bool WifiAp::send_eth(const uint8_t* eth_frame, size_t len) {
  if (!running_ || eth_frame == nullptr || len < 14U || len > kMaxEthFrameBytes) {
    return false;
  }
  const uint8_t* dst = eth_frame;
  const uint8_t* src = eth_frame + 6U;
  const uint16_t ethertype = load_be16(eth_frame + 12U);
  const uint8_t* payload = eth_frame + 14U;
  const size_t payload_len = len - 14U;

  if ((dst[0] & 0x01U) != 0U) {
    return send_or_queue_group(dst, src, ethertype, payload, payload_len);
  }

  Client* c = find_client(dst);
  if (c == nullptr || c->state != ClientState::authorized) return false;
  if (!enqueue_unicast_frame(c->mac, eth_frame, len, c->ps_sleeping)) {
    return false;
  }
  pump_tx(now_us_);
  return true;
}

size_t WifiAp::recv_eth(uint8_t* out, size_t max_len) {
  if (out == nullptr || max_len == 0U) return 0U;
  EthSlot slot{};
  if (!eth_rx_.pop(slot)) return 0U;
  const size_t n = slot.len < max_len ? slot.len : max_len;
  std::memcpy(out, slot.data, n);
  return n;
}

}  // namespace twai_bridge
