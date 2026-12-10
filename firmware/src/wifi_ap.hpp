// Zero-heap IEEE 802.11g/n WPA2-PSK CCMP SoftAP (Access Point) state machine
// running over mucore::hal::WifiMac + mucore::wifi::{crypto,frame} and exposing
// an L2 Ethernet II frame interface for lwIP.
#pragma once

#include <cstddef>
#include <cstdint>

#include "mucore/core/spsc_ring.hpp"
#include "mucore/hal/wifi.hpp"
#include "mucore/wifi/crypto.hpp"
#include "mucore/wifi/frame.hpp"

namespace twai_bridge {

struct ApConfig {
  const char* ssid = nullptr;
  const char* passphrase = nullptr;  // nullptr or "" = open AP; 8..63 = WPA2-PSK
  uint8_t channel = 6U;
  uint16_t beacon_interval_tu = 100U;  // 102.4 ms
  mucore::hal::WifiTxRate data_rate = mucore::hal::WifiTxRate::g_24m;
};

struct ApStats {
  uint32_t beacons_tx = 0;
  uint32_t probe_resp_tx = 0;
  uint32_t auth_ok = 0;
  uint32_t assoc_ok = 0;
  uint32_t handshakes_ok = 0;
  uint32_t handshakes_fail = 0;
  uint32_t data_rx = 0;
  uint32_t data_tx = 0;
  uint32_t decrypt_fail = 0;
  uint32_t replay_drop = 0;
  uint32_t pm_sleep_rx = 0;
  uint32_t pm_wake_rx = 0;
  uint32_t ps_buffered = 0;
  uint32_t ps_flushed = 0;
  uint32_t tx_retries = 0;
  uint32_t tx_retry_drops = 0;
  uint32_t last_tx_pmd = 0;
};

class WifiAp {
 public:
  static constexpr size_t kMaxClients = 4U;
  static constexpr size_t kMaxEthFrameBytes = 1522U;
  static constexpr size_t kEthRxQueueDepth = 16U;
  static constexpr size_t kPsQueueDepth = 16U;
  static constexpr size_t kMcastQueueDepth = 6U;
  static constexpr uint8_t kMaxTxRetries = 4U;

  explicit WifiAp(mucore::hal::WifiMac& mac,
                  mucore::wifi::crypto::Aes128BlockFn aes_fn = nullptr);

  // Start the SoftAP with BSSID/MAC `ap_mac` and configuration `cfg`.
  bool start(const uint8_t ap_mac[6], const ApConfig& cfg, uint64_t now_us);

  // Live reconfigure SSID/passphrase/channel (deauths existing clients cleanly).
  bool reconfigure(const ApConfig& cfg, uint64_t now_us);

  void stop();
  bool is_running() const { return running_; }

  // Drive RX MPDU processing, periodic beacons, EAPOL handshake retries, and
  // client inactivity timeouts. Call at >= 50 Hz (e.g. every 2..10 ms).
  void poll(uint64_t now_us);

  // L2 Ethernet II TX/RX interface for lwIP netif:
  // `eth_frame` = [dst6][src6][ethertype2][payload].
  bool send_eth(const uint8_t* eth_frame, size_t len);
  size_t recv_eth(uint8_t* out, size_t max_len);

  const uint8_t* mac_addr() const { return ap_mac_; }
  uint8_t channel() const { return channel_; }
  size_t authorized_client_count() const;
  bool has_authorized_client(const uint8_t mac[6]) const;
  const ApStats& stats() const { return stats_; }

 private:
  enum class ClientState : uint8_t {
    unused = 0,
    authenticated,
    eapol_m1,
    eapol_m3,
    authorized,
  };

  struct Client {
    ClientState state = ClientState::unused;
    uint8_t mac[6]{};
    uint16_t aid = 0U;
    uint64_t last_seen_us = 0ULL;
    uint64_t last_eapol_tx_us = 0ULL;
    uint8_t eapol_retries = 0U;
    uint64_t replay_counter = 0ULL;
    uint8_t anonce[32]{};
    uint8_t kck[16]{};
    uint8_t kek[16]{};
    uint8_t tk[16]{};
    bool ptk_installed = false;
    bool ps_sleeping = false;
    uint8_t ps_poll_credits = 0U;
    bool has_rx_seq = false;
    uint16_t last_rx_seq_ctrl = 0U;
    uint64_t tx_pn = 1ULL;
    uint64_t rx_pn[17]{};  // QoS TID 0..15 + non-QoS slot 16
  };

  struct EthSlot {
    uint16_t len = 0U;
    uint8_t data[kMaxEthFrameBytes]{};
  };

  struct PsFrame {
    bool valid = false;
    bool was_ps_buffered = false;
    bool has_mpdu_seq = false;
    uint16_t mpdu_seq = 0U;
    uint64_t mpdu_pn = 0ULL;
    uint8_t retries = 0U;
    uint8_t dst_mac[6]{};
    uint64_t enqueued_us = 0ULL;
    uint16_t len = 0U;
    uint8_t data[kMaxEthFrameBytes]{};
  };

  struct TxInFlight {
    bool active = false;
    bool cancelled = false;
    size_t q_index = 0U;
    uint32_t target_completed = 0U;
    uint32_t fail_before = 0U;
    uint64_t started_us = 0ULL;
  };

  Client* find_client(const uint8_t mac[6]);
  Client* alloc_client(const uint8_t mac[6], uint64_t now_us);
  void drop_client(Client& c, bool send_deauth_frame, uint16_t reason = 3U);
  bool any_client_sleeping() const;

  void derive_random_bytes(uint8_t* out, size_t n, uint64_t now_us);
  void generate_gtk(uint64_t now_us);
  void send_beacon(uint64_t now_us);
  void flush_dtim_mcast();
  bool send_or_queue_group(const uint8_t dst[6], const uint8_t src[6],
                           uint16_t ethertype, const uint8_t* payload,
                           size_t payload_len);
  void send_probe_resp(const uint8_t dst_mac[6], uint64_t now_us);
  size_t build_beacon_or_probe_body(uint8_t* out, size_t cap, uint8_t subtype,
                                    const uint8_t dst_mac[6], uint64_t now_us,
                                    bool include_tim);
  void send_auth_resp(const uint8_t dst_mac[6], uint16_t status);
  void send_assoc_resp(const uint8_t dst_mac[6], bool reassoc, uint16_t aid,
                       uint16_t status);
  void send_rate_limited_deauth(const uint8_t dst_mac[6], uint16_t reason,
                                uint64_t now_us);
  bool send_eapol_to_client(Client& c, const uint8_t* eapol, size_t eapol_len,
                            bool encrypt);
  void send_eapol_m1(Client& c, uint64_t now_us);
  void send_eapol_m3(Client& c, uint64_t now_us);

  void handle_rx_mpdu(const uint8_t* mpdu, size_t len, uint64_t now_us);
  void handle_mgmt(const mucore::wifi::MacHeader& hdr, const uint8_t* mpdu,
                   size_t len, uint64_t now_us);
  void handle_data(const mucore::wifi::MacHeader& hdr, const uint8_t* mpdu,
                   size_t len, uint64_t now_us);
  void handle_eapol(Client& c, const uint8_t* eapol, size_t eapol_len,
                    uint64_t now_us);

  bool mac_tx(const uint8_t* mpdu, size_t len, mucore::hal::WifiTxRate rate,
              bool wait_for_ack);
  bool transmit_data_to(const uint8_t addr1[6], const uint8_t src_mac[6],
                        uint16_t ethertype, const uint8_t* payload,
                        size_t payload_len, const uint8_t* tk_or_gtk,
                        uint8_t key_id, uint64_t& pn, bool encrypt,
                        bool wait_for_ack, mucore::hal::WifiTxRate rate,
                        bool more_data = false, bool retry_flag = false,
                        const uint16_t* explicit_seq = nullptr,
                        const uint64_t* explicit_pn = nullptr);
  bool enqueue_unicast_frame(const uint8_t dst_mac[6], const uint8_t* eth_frame,
                             size_t len, bool ps_buffered);
  size_t ps_count_for(const uint8_t mac[6]) const;
  void remove_queue_index(size_t idx);
  void pump_tx(uint64_t now_us);
  void purge_ps_for(const uint8_t mac[6]);
  void expire_ps_frames(uint64_t now_us);

  mucore::hal::WifiMac& mac_;
  mucore::wifi::crypto::Aes128BlockFn aes_fn_;
  bool running_ = false;
  uint8_t ap_mac_[6]{};
  char ssid_[33]{};
  size_t ssid_len_ = 0U;
  bool use_wpa2_ = false;
  uint8_t pmk_[32]{};
  uint8_t gtk_[16]{};
  uint8_t gtk_id_ = 1U;
  uint64_t gtk_tx_pn_ = 1ULL;
  uint8_t channel_ = 6U;
  uint16_t beacon_interval_tu_ = 100U;
  mucore::hal::WifiTxRate data_rate_ = mucore::hal::WifiTxRate::g_24m;

  uint16_t tx_seq_ = 0U;
  uint32_t rng_counter_ = 1U;
  uint64_t now_us_ = 0ULL;
  uint64_t next_beacon_us_ = 0ULL;
  uint64_t last_phy_poll_us_ = 0ULL;
  uint64_t last_class3_deauth_us_ = 0ULL;
  uint32_t mac_tx_submitted_ = 0U;
  uint32_t last_mac_tx_fail_ = 0U;
  TxInFlight inflight_{};

  Client clients_[kMaxClients]{};
  mucore::SpscRing<EthSlot, kEthRxQueueDepth> eth_rx_{};
  PsFrame ps_q_[kPsQueueDepth]{};
  EthSlot mcast_q_[kMcastQueueDepth]{};
  size_t mcast_q_count_ = 0U;
  ApStats stats_{};

  uint8_t rx_mpdu_buf_[mucore::hal::WifiMac::max_mpdu_bytes]{};
  uint8_t tx_mpdu_buf_[mucore::hal::WifiMac::max_mpdu_bytes]{};
  uint8_t llc_scratch_[kMaxEthFrameBytes + 16U]{};
};

}  // namespace twai_bridge
