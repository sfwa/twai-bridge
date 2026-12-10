// Persistent SPI flash configuration & JSON control serializer/parser for
// SFWA TWAI-Bridge ESP32-C3 firmware (zero heap, compatible with
// mucore::flash_store).
#pragma once

#include <cstddef>
#include <cstdint>

namespace twai_bridge {

enum class NodeMode : uint8_t {
  allocator = 0,
  static_id = 1,
  dynamic_client = 2,
};

struct AllocationEntry {
  uint8_t node_id = 0;
  uint8_t unique_id[16]{};
};

struct BridgeStats {
  uint32_t rx_frames = 0;
  uint32_t tx_frames = 0;
  uint32_t tx_drops = 0;
  uint32_t fd_rejected = 0;
  uint32_t bus_errors = 0;
  uint32_t rx_drops = 0;
  uint32_t wifi_beacons_tx = 0;
  uint32_t wifi_probe_resp_tx = 0;
  uint32_t wifi_clients = 0;
  uint32_t wifi_auth_ok = 0;
  uint32_t wifi_assoc_ok = 0;
  uint32_t wifi_hs_ok = 0;
  uint32_t wifi_hs_fail = 0;
  uint32_t wifi_data_rx = 0;
  uint32_t wifi_data_tx = 0;
  uint32_t wifi_decrypt_fail = 0;
  uint32_t wifi_replay_drop = 0;
  uint32_t wifi_tx_done = 0;
  uint32_t wifi_tx_fail = 0;
  uint32_t wifi_rx_drops = 0;
  uint32_t dhcp_rx = 0;
  uint32_t dhcp_tx = 0;
  uint32_t dhcp_leases = 0;
  uint32_t http_reqs = 0;
  uint32_t http_bytes = 0;
  uint32_t ws_clients = 0;
  uint32_t ws_rx = 0;
  uint32_t ws_tx = 0;
  uint32_t wifi_pm_sleep = 0;
  uint32_t wifi_pm_wake = 0;
  uint32_t wifi_ps_buf = 0;
  uint32_t wifi_ps_tx = 0;
  uint32_t wifi_tx_retries = 0;
  uint32_t wifi_tx_retry_drops = 0;
  uint32_t wifi_tx_pmd = 0;
};

struct BridgeConfig {
  static constexpr uint32_t kMagic = 0x54574149U;  // 'TWAI'
  static constexpr uint16_t kVersion = 1U;

  uint32_t magic = kMagic;
  uint32_t seq = 0U;
  uint16_t version = kVersion;
  uint8_t node_mode = static_cast<uint8_t>(NodeMode::static_id);
  uint8_t static_node_id = 127U;
  uint8_t preferred_node_id = 0U;
  uint8_t allocator_min_id = 1U;
  uint8_t allocator_max_id = 125U;
  uint8_t wifi_channel = 6U;
  uint32_t can_bitrate = 1000000U;  // 0 = auto (only when node_mode != allocator)
  char wifi_ssid[33]{};
  char wifi_password[65]{};
  uint8_t reserved[2]{};
  uint32_t crc = 0U;

  static BridgeConfig defaults();
  static BridgeConfig defaults_for_mac(const uint8_t mac[6],
                                       const uint8_t* entropy = nullptr,
                                       size_t entropy_len = 0U);

  NodeMode mode() const { return static_cast<NodeMode>(node_mode); }
  void set_default_ssid_from_mac(const uint8_t mac[6]);
  void set_random_wifi_password(const uint8_t* entropy, size_t entropy_len);
  void clamp();
  void update_crc();
  bool valid() const;
};

struct ConfigChangeMask {
  bool can_changed = false;
  bool node_changed = false;
  bool wifi_changed = false;
  bool any() const { return can_changed || node_changed || wifi_changed; }
};

const char* node_mode_to_str(NodeMode mode);

// Apply a JSON `set_config` / `/api/config` patch object onto `cfg` (using
// `chip_mac` if an empty SSID is supplied to restore the chip default).
// Returns false on any invalid value (strictly rejects out-of-range fields,
// invalid bitrates, invalid WPA2 password length 1..7 or >63, or SSID >32 B).
// Note: an empty `"wifi_password":""` does NOT open the AP unless
// `"wifi_open":true` is explicitly included in the patch.
bool apply_config_json_patch(const char* json, size_t len,
                             const uint8_t chip_mac[6], BridgeConfig& cfg,
                             ConfigChangeMask& changed);

// Serialize live bridge status + config + allocation table + stats to JSON.
// Set `include_wifi_password = true` ONLY on trusted physical USB Serial;
// Wi-Fi HTTP/WebSocket callers must pass `false` (emitting `wifi_password_set`
// without revealing the passphrase).
// Returns byte length written (excluding NUL), or 0 on overflow.
size_t format_status_json(const BridgeConfig& cfg, uint8_t active_node_id,
                          uint32_t active_bitrate,
                          const AllocationEntry* allocs, size_t alloc_count,
                          const BridgeStats& stats, char* out, size_t out_cap,
                          bool include_wifi_password = false);

}  // namespace twai_bridge
