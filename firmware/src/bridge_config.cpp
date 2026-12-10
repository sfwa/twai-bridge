#include "bridge_config.hpp"

#include <cstdio>
#include <cstring>

#include "board_config.hpp"
#include "mucore/core/crc.hpp"
#include "mucore/wifi/crypto.hpp"
#include "version.hpp"

namespace twai_bridge {

namespace {

bool is_valid_fixed_bitrate(uint32_t br) {
  return br == 1000000U || br == 500000U || br == 250000U || br == 125000U;
}

bool is_json_delim(char c) {
  return c == ',' || c == '}' || c == ']' || c == ' ' || c == '\t' ||
         c == '\r' || c == '\n';
}

bool json_find_value(const char* json, size_t len, const char* key,
                     const char*& val_out, size_t& rem_out) {
  if (json == nullptr || key == nullptr) return false;
  const size_t klen = std::strlen(key);
  size_t i = 0U;
  while (i + klen + 2U < len) {
    if (json[i] == '"') {
      const size_t start = i + 1U;
      size_t end = start;
      while (end < len && json[end] != '"') {
        if (json[end] == '\\' && end + 1U < len) end += 2U;
        else end++;
      }
      if (end < len && (end - start) == klen &&
          std::memcmp(json + start, key, klen) == 0) {
        size_t p = end + 1U;
        while (p < len && (json[p] == ' ' || json[p] == '\t' ||
                           json[p] == '\r' || json[p] == '\n')) {
          p++;
        }
        if (p < len && json[p] == ':') {
          p++;
          while (p < len && (json[p] == ' ' || json[p] == '\t' ||
                             json[p] == '\r' || json[p] == '\n')) {
            p++;
          }
          val_out = json + p;
          rem_out = len - p;
          return true;
        }
      }
      i = end + 1U;
    } else {
      i++;
    }
  }
  return false;
}

enum class JsonFieldStatus : uint8_t {
  absent = 0,
  ok,
  invalid,
};

// Overflow-safe, strict integer parser (rejects floats, exponents like `1e2`,
// trailing garbage, and signed/unsigned overflow).
JsonFieldStatus json_get_int_strict(const char* json, size_t len,
                                    const char* key, int32_t& out_val) {
  const char* p = nullptr;
  size_t rem = 0U;
  if (!json_find_value(json, len, key, p, rem)) return JsonFieldStatus::absent;
  if (rem == 0U) return JsonFieldStatus::invalid;
  bool neg = false;
  size_t i = 0U;
  if (p[i] == '-') {
    neg = true;
    i++;
  }
  if (i >= rem || p[i] < '0' || p[i] > '9') return JsonFieldStatus::invalid;
  uint64_t acc = 0ULL;
  const uint64_t limit = neg ? 2147483648ULL : 2147483647ULL;
  while (i < rem && p[i] >= '0' && p[i] <= '9') {
    acc = acc * 10ULL + static_cast<uint64_t>(p[i] - '0');
    if (acc > limit) return JsonFieldStatus::invalid;
    i++;
  }
  if (i < rem && !is_json_delim(p[i])) {
    return JsonFieldStatus::invalid;  // Rejects 1e2, 7.5, 12abc
  }
  if (neg) {
    out_val = (acc == 2147483648ULL) ? (-2147483647 - 1)
                                     : -static_cast<int32_t>(acc);
  } else {
    out_val = static_cast<int32_t>(acc);
  }
  return JsonFieldStatus::ok;
}

JsonFieldStatus json_get_bool_strict(const char* json, size_t len,
                                     const char* key, bool& out_val) {
  const char* p = nullptr;
  size_t rem = 0U;
  if (!json_find_value(json, len, key, p, rem)) return JsonFieldStatus::absent;
  if (rem >= 4U && std::memcmp(p, "true", 4U) == 0 &&
      (rem == 4U || is_json_delim(p[4]))) {
    out_val = true;
    return JsonFieldStatus::ok;
  }
  if (rem >= 5U && std::memcmp(p, "false", 5U) == 0 &&
      (rem == 5U || is_json_delim(p[5]))) {
    out_val = false;
    return JsonFieldStatus::ok;
  }
  return JsonFieldStatus::invalid;
}

// Strict JSON string parser: returns `invalid` on non-string value,
// unterminated string, unsupported `\u` escape, or string longer than
// `out_cap - 1` bytes (no silent truncation).
JsonFieldStatus json_get_string_strict(const char* json, size_t len,
                                       const char* key, char* out,
                                       size_t out_cap) {
  const char* p = nullptr;
  size_t rem = 0U;
  if (!json_find_value(json, len, key, p, rem)) return JsonFieldStatus::absent;
  if (rem < 2U || p[0] != '"') return JsonFieldStatus::invalid;
  size_t i = 1U;
  size_t w = 0U;
  while (i < rem && p[i] != '"') {
    char ch = p[i++];
    if (ch == '\\') {
      if (i >= rem) return JsonFieldStatus::invalid;
      const char esc = p[i++];
      if (esc == '"' || esc == '\\' || esc == '/') ch = esc;
      else if (esc == 'n') ch = '\n';
      else if (esc == 'r') ch = '\r';
      else if (esc == 't') ch = '\t';
      else if (esc == 'b') ch = '\b';
      else if (esc == 'f') ch = '\f';
      else if (esc == 'u') {
        // Parse 4-hex ASCII BMP escape (\u0020..\u007E) cleanly; reject
        // malformed or control/non-ASCII escapes rather than mangling.
        if (i + 4U > rem) return JsonFieldStatus::invalid;
        uint32_t cp = 0U;
        for (int k = 0; k < 4; k++) {
          const char h = p[i++];
          uint32_t nib = 0U;
          if (h >= '0' && h <= '9') nib = static_cast<uint32_t>(h - '0');
          else if (h >= 'a' && h <= 'f') nib = static_cast<uint32_t>(h - 'a' + 10);
          else if (h >= 'A' && h <= 'F') nib = static_cast<uint32_t>(h - 'A' + 10);
          else return JsonFieldStatus::invalid;
          cp = (cp << 4) | nib;
        }
        if (cp < 0x20U || cp > 0x7EU) return JsonFieldStatus::invalid;
        ch = static_cast<char>(cp);
      } else {
        return JsonFieldStatus::invalid;
      }
    }
    if (w + 1U >= out_cap) {
      return JsonFieldStatus::invalid;  // Reject oversize strings (no silent truncation)
    }
    out[w++] = ch;
  }
  if (i >= rem || p[i] != '"') return JsonFieldStatus::invalid;
  out[w] = '\0';
  return JsonFieldStatus::ok;
}

bool append_json_escaped(char* out, size_t cap, size_t& pos, const char* s) {
  if (pos + 2U >= cap) return false;
  out[pos++] = '"';
  if (s != nullptr) {
    for (size_t i = 0; s[i] != '\0'; i++) {
      const char c = s[i];
      if (c == '"' || c == '\\') {
        if (pos + 3U >= cap) return false;
        out[pos++] = '\\';
        out[pos++] = c;
      } else if (static_cast<uint8_t>(c) >= 0x20U) {
        if (pos + 2U >= cap) return false;
        out[pos++] = c;
      }
    }
  }
  if (pos + 2U >= cap) return false;
  out[pos++] = '"';
  out[pos] = '\0';
  return true;
}

bool append_fmt(char* out, size_t cap, size_t& pos, const char* s) {
  const size_t n = std::strlen(s);
  if (pos + n + 1U > cap) return false;
  std::memcpy(out + pos, s, n + 1U);
  pos += n;
  return true;
}

}  // namespace

const char* node_mode_to_str(NodeMode mode) {
  switch (mode) {
    case NodeMode::allocator:
      return "allocator";
    case NodeMode::static_id:
      return "static";
    case NodeMode::dynamic_client:
      return "dynamic";
  }
  return "static";
}

void BridgeConfig::set_default_ssid_from_mac(const uint8_t mac[6]) {
  static constexpr char kHexUp[17] = "0123456789ABCDEF";
  const uint8_t b3 = mac != nullptr ? mac[3] : 0U;
  const uint8_t b4 = mac != nullptr ? mac[4] : 0U;
  const uint8_t b5 = mac != nullptr ? mac[5] : 0U;

  std::memset(wifi_ssid, 0, sizeof(wifi_ssid));
  // "twai-bridge XXXXXX" (18 chars)
  std::memcpy(wifi_ssid, "twai-bridge ", 12U);
  wifi_ssid[12] = kHexUp[(b3 >> 4) & 0x0FU];
  wifi_ssid[13] = kHexUp[b3 & 0x0FU];
  wifi_ssid[14] = kHexUp[(b4 >> 4) & 0x0FU];
  wifi_ssid[15] = kHexUp[b4 & 0x0FU];
  wifi_ssid[16] = kHexUp[(b5 >> 4) & 0x0FU];
  wifi_ssid[17] = kHexUp[b5 & 0x0FU];
  wifi_ssid[18] = '\0';
}

void BridgeConfig::set_random_wifi_password(const uint8_t* entropy,
                                            size_t entropy_len) {
  // 32-character unambiguous alphabet (5 bits/char x 12 chars = 60 bits of
  // entropy), formatted as "xxxx-xxxx-xxxx" (14 chars, >= 8 char WPA2 min).
  static constexpr char kAlphabet[33] = "abcdefghijkmnpqrstuvwxyz23456789";

  // Stretch/whiten raw TRNG entropy via SHA-1 so every output character has
  // uniform distribution even if hardware bits have slight bias.
  uint8_t digest[20]{};
  uint8_t domain[8] = {'T', 'W', 'A', 'I', 'P', 'S', 'K', '1'};
  mucore::wifi::crypto::Sha1Ctx sha{};
  mucore::wifi::crypto::sha1_init(sha);
  mucore::wifi::crypto::sha1_update(sha, domain, sizeof(domain));
  mucore::wifi::crypto::sha1_update(
      sha, reinterpret_cast<const uint8_t*>(wifi_ssid), std::strlen(wifi_ssid));
  if (entropy != nullptr && entropy_len > 0U) {
    mucore::wifi::crypto::sha1_update(sha, entropy, entropy_len);
  }
  mucore::wifi::crypto::sha1_final(sha, digest);

  std::memset(wifi_password, 0, sizeof(wifi_password));
  size_t w = 0U;
  for (size_t i = 0U; i < 12U; i++) {
    if (i == 4U || i == 8U) {
      wifi_password[w++] = '-';
    }
    wifi_password[w++] = kAlphabet[digest[i] & 0x1FU];
  }
  wifi_password[w] = '\0';
}

BridgeConfig BridgeConfig::defaults() {
  static constexpr uint8_t kZeroMac[6] = {0, 0, 0, 0, 0, 0};
  return defaults_for_mac(kZeroMac);
}

BridgeConfig BridgeConfig::defaults_for_mac(const uint8_t mac[6],
                                            const uint8_t* entropy,
                                            size_t entropy_len) {
  BridgeConfig c{};
  c.magic = kMagic;
  c.seq = 0U;
  c.version = kVersion;
  // Default to `static` (not `allocator`) so plugging into an existing vehicle
  // CAN bus never conflicts with the flight controller's node ID allocator.
  c.node_mode = static_cast<uint8_t>(NodeMode::static_id);
  c.static_node_id = 127U;
  c.preferred_node_id = 0U;
  c.allocator_min_id = 1U;
  c.allocator_max_id = 125U;
  c.wifi_channel = 6U;
  c.can_bitrate = 1000000U;
  c.set_default_ssid_from_mac(mac);
  c.set_random_wifi_password(entropy, entropy_len);
  c.update_crc();
  return c;
}

void BridgeConfig::clamp() {
  magic = kMagic;
  version = kVersion;
  if (node_mode > static_cast<uint8_t>(NodeMode::dynamic_client)) {
    node_mode = static_cast<uint8_t>(NodeMode::static_id);
  }
  if (static_node_id < 1U || static_node_id > 127U) static_node_id = 127U;
  if (preferred_node_id > 125U) preferred_node_id = 0U;
  if (allocator_min_id < 1U || allocator_min_id > 125U) allocator_min_id = 1U;
  if (allocator_max_id < allocator_min_id || allocator_max_id > 125U) {
    allocator_max_id = 125U;
  }
  if (wifi_channel < 1U || wifi_channel > 13U) wifi_channel = 6U;

  if (can_bitrate == 0U) {
    // Auto-bitrate is only permitted when not acting as the node ID allocator.
    if (mode() == NodeMode::allocator) {
      can_bitrate = 1000000U;
    }
  } else if (!is_valid_fixed_bitrate(can_bitrate)) {
    can_bitrate = 1000000U;
  }

  wifi_ssid[sizeof(wifi_ssid) - 1U] = '\0';
  wifi_password[sizeof(wifi_password) - 1U] = '\0';
  const size_t pw_len = std::strlen(wifi_password);
  if (pw_len > 0U && pw_len < 8U) {
    wifi_password[0] = '\0';
  }
}

void BridgeConfig::update_crc() {
  magic = kMagic;
  version = kVersion;
  crc = mucore::crc32(reinterpret_cast<const uint8_t*>(this),
                      sizeof(*this) - sizeof(crc));
}

bool BridgeConfig::valid() const {
  return magic == kMagic && version == kVersion &&
         crc == mucore::crc32(reinterpret_cast<const uint8_t*>(this),
                              sizeof(*this) - sizeof(crc));
}

bool apply_config_json_patch(const char* json, size_t len,
                             const uint8_t chip_mac[6], BridgeConfig& cfg,
                             ConfigChangeMask& changed) {
  changed = ConfigChangeMask{};
  if (json == nullptr || len == 0U) return false;

  BridgeConfig next = cfg;
  char str_buf[65]{};
  int32_t iv = 0;

  // node_mode
  {
    const auto st =
        json_get_string_strict(json, len, "node_mode", str_buf, sizeof(str_buf));
    if (st == JsonFieldStatus::invalid) return false;
    if (st == JsonFieldStatus::ok) {
      if (std::strcmp(str_buf, "allocator") == 0) {
        next.node_mode = static_cast<uint8_t>(NodeMode::allocator);
      } else if (std::strcmp(str_buf, "static") == 0) {
        next.node_mode = static_cast<uint8_t>(NodeMode::static_id);
      } else if (std::strcmp(str_buf, "dynamic") == 0) {
        next.node_mode = static_cast<uint8_t>(NodeMode::dynamic_client);
      } else {
        return false;
      }
    }
  }

  // static_node_id (1..127)
  {
    const auto st = json_get_int_strict(json, len, "static_node_id", iv);
    if (st == JsonFieldStatus::invalid) return false;
    if (st == JsonFieldStatus::ok) {
      if (iv < 1 || iv > 127) return false;
      next.static_node_id = static_cast<uint8_t>(iv);
    }
  }

  // preferred_node_id (0..125)
  {
    const auto st = json_get_int_strict(json, len, "preferred_node_id", iv);
    if (st == JsonFieldStatus::invalid) return false;
    if (st == JsonFieldStatus::ok) {
      if (iv < 0 || iv > 125) return false;
      next.preferred_node_id = static_cast<uint8_t>(iv);
    }
  }

  // allocator_min_id / allocator_max_id (1..125, min <= max)
  {
    const auto st = json_get_int_strict(json, len, "allocator_min_id", iv);
    if (st == JsonFieldStatus::invalid) return false;
    if (st == JsonFieldStatus::ok) {
      if (iv < 1 || iv > 125) return false;
      next.allocator_min_id = static_cast<uint8_t>(iv);
    }
  }
  {
    const auto st = json_get_int_strict(json, len, "allocator_max_id", iv);
    if (st == JsonFieldStatus::invalid) return false;
    if (st == JsonFieldStatus::ok) {
      if (iv < 1 || iv > 125) return false;
      next.allocator_max_id = static_cast<uint8_t>(iv);
    }
  }
  if (next.allocator_min_id > next.allocator_max_id) return false;

  // can_bitrate (0 = auto unless allocator, or 125k/250k/500k/1M)
  {
    const auto st = json_get_int_strict(json, len, "can_bitrate", iv);
    if (st == JsonFieldStatus::invalid) return false;
    if (st == JsonFieldStatus::ok) {
      if (iv < 0) return false;
      const auto br = static_cast<uint32_t>(iv);
      if (br != 0U && !is_valid_fixed_bitrate(br)) return false;
      if (br == 0U && next.mode() == NodeMode::allocator) return false;
      next.can_bitrate = br;
    }
  }
  if (next.can_bitrate == 0U && next.mode() == NodeMode::allocator) {
    return false;
  }

  // can_fd (ESP32-C3 TWAI is classic CAN only; reject can_fd: true)
  {
    bool fd = false;
    const auto st = json_get_bool_strict(json, len, "can_fd", fd);
    if (st == JsonFieldStatus::invalid) return false;
    if (st == JsonFieldStatus::ok && fd) return false;
  }

  // wifi_channel (1..13)
  {
    const auto st = json_get_int_strict(json, len, "wifi_channel", iv);
    if (st == JsonFieldStatus::invalid) return false;
    if (st == JsonFieldStatus::ok) {
      if (iv < 1 || iv > 13) return false;
      next.wifi_channel = static_cast<uint8_t>(iv);
    }
  }

  // wifi_ssid (empty resets to MAC default; otherwise 1..32 UTF-8 bytes)
  {
    const auto st = json_get_string_strict(json, len, "wifi_ssid", str_buf,
                                           sizeof(next.wifi_ssid));
    if (st == JsonFieldStatus::invalid) return false;
    if (st == JsonFieldStatus::ok) {
      if (str_buf[0] == '\0') {
        next.set_default_ssid_from_mac(chip_mac);
      } else {
        std::memset(next.wifi_ssid, 0, sizeof(next.wifi_ssid));
        std::memcpy(next.wifi_ssid, str_buf, std::strlen(str_buf));
      }
    }
  }

  // wifi_open (must be explicitly true to clear WPA2 password)
  bool wifi_open = false;
  {
    const auto st = json_get_bool_strict(json, len, "wifi_open", wifi_open);
    if (st == JsonFieldStatus::invalid) return false;
  }

  // wifi_password (8..63 bytes; empty string leaves password UNCHANGED unless
  // wifi_open == true, preventing accidental open-AP downgrades!)
  {
    const auto st = json_get_string_strict(json, len, "wifi_password", str_buf,
                                           sizeof(next.wifi_password));
    if (st == JsonFieldStatus::invalid) return false;
    if (st == JsonFieldStatus::ok) {
      const size_t pw_len = std::strlen(str_buf);
      if (pw_len == 0U) {
        if (wifi_open) {
          std::memset(next.wifi_password, 0, sizeof(next.wifi_password));
        }
      } else {
        if (pw_len < 8U || pw_len > 63U) return false;
        std::memset(next.wifi_password, 0, sizeof(next.wifi_password));
        std::memcpy(next.wifi_password, str_buf, pw_len);
      }
    } else if (wifi_open) {
      std::memset(next.wifi_password, 0, sizeof(next.wifi_password));
    }
  }

  next.clamp();
  if (next.wifi_ssid[0] == '\0') {
    next.set_default_ssid_from_mac(chip_mac);
  }
  next.update_crc();

  changed.can_changed = (next.can_bitrate != cfg.can_bitrate);
  changed.node_changed =
      (next.node_mode != cfg.node_mode) ||
      (next.static_node_id != cfg.static_node_id) ||
      (next.preferred_node_id != cfg.preferred_node_id) ||
      (next.allocator_min_id != cfg.allocator_min_id) ||
      (next.allocator_max_id != cfg.allocator_max_id);
  changed.wifi_changed =
      (next.wifi_channel != cfg.wifi_channel) ||
      (std::strcmp(next.wifi_ssid, cfg.wifi_ssid) != 0) ||
      (std::strcmp(next.wifi_password, cfg.wifi_password) != 0);

  cfg = next;
  return true;
}

size_t format_status_json(const BridgeConfig& cfg, uint8_t active_node_id,
                          uint32_t active_bitrate,
                          const AllocationEntry* allocs, size_t alloc_count,
                          const BridgeStats& stats, char* out, size_t out_cap,
                          bool include_wifi_password) {
  if (out == nullptr || out_cap < 512U) return 0U;
  size_t pos = 0U;
  char tmp[832];

  std::snprintf(
      tmp, sizeof(tmp),
      "{\"type\":\"status\",\"device\":\"twai-bridge\",\"hardware\":\"ESP32-C3\","
      "\"firmware_version\":\"" TWAI_BRIDGE_VERSION_STRING "\",\"ip\":\"%u.%u.%u.%u\","
      "\"dhcp_range\":\"%u.%u.%u.%u-%u.%u.%u.%u\","
      "\"udp_mcast\":\"239.65.82.%u:%u\",\"transport\":\"wifi-ap+usb-serial\","
      "\"wifi_ssid\":",
      board::kApIp[0], board::kApIp[1], board::kApIp[2], board::kApIp[3],
      board::kApIp[0], board::kApIp[1], board::kApIp[2], board::kDhcpPoolStart,
      board::kApIp[0], board::kApIp[1], board::kApIp[2], board::kDhcpPoolEnd,
      board::kDroneCanMcastBus, board::kDroneCanUdpPort);
  if (!append_fmt(out, out_cap, pos, tmp)) return 0U;
  if (!append_json_escaped(out, out_cap, pos, cfg.wifi_ssid)) return 0U;

  const bool pw_set = (cfg.wifi_password[0] != '\0');
  if (include_wifi_password) {
    if (!append_fmt(out, out_cap, pos, ",\"wifi_password\":")) return 0U;
    if (!append_json_escaped(out, out_cap, pos, cfg.wifi_password)) return 0U;
    if (!append_fmt(out, out_cap, pos,
                    pw_set ? ",\"wifi_password_set\":true,\"wifi_password_visible\":true"
                           : ",\"wifi_password_set\":false,\"wifi_password_visible\":true")) {
      return 0U;
    }
  } else {
    if (!append_fmt(out, out_cap, pos,
                    pw_set ? ",\"wifi_password_set\":true,\"wifi_password_visible\":false"
                           : ",\"wifi_password_set\":false,\"wifi_password_visible\":false")) {
      return 0U;
    }
  }

  std::snprintf(
      tmp, sizeof(tmp),
      ",\"wifi_channel\":%u,\"can_bitrate\":%lu,\"can_bitrate_active\":%lu,"
      "\"can_fd\":false,\"node_mode\":\"%s\",\"node_id\":%u,"
      "\"static_node_id\":%u,\"preferred_node_id\":%u,"
      "\"allocator_min_id\":%u,\"allocator_max_id\":%u,\"allocations\":[",
      static_cast<unsigned>(cfg.wifi_channel),
      static_cast<unsigned long>(cfg.can_bitrate),
      static_cast<unsigned long>(active_bitrate), node_mode_to_str(cfg.mode()),
      static_cast<unsigned>(active_node_id),
      static_cast<unsigned>(cfg.static_node_id),
      static_cast<unsigned>(cfg.preferred_node_id),
      static_cast<unsigned>(cfg.allocator_min_id),
      static_cast<unsigned>(cfg.allocator_max_id));
  if (!append_fmt(out, out_cap, pos, tmp)) return 0U;

  // Format stats tail into `tmp` first so we know its exact byte size and
  // gracefully cap the allocation array instead of ever failing with 0 bytes.
  const int stats_len_i = std::snprintf(
      tmp, sizeof(tmp),
      "\"stats\":{\"rx_frames\":%lu,\"tx_frames\":%lu,\"tx_drops\":%lu,"
      "\"fd_rejected\":%lu,\"bus_errors\":%lu,\"rx_drops\":%lu,"
      "\"wifi_beacons_tx\":%lu,\"wifi_probe_resp_tx\":%lu,"
      "\"wifi_clients\":%lu,\"wifi_auth_ok\":%lu,\"wifi_assoc_ok\":%lu,"
      "\"wifi_hs_ok\":%lu,\"wifi_hs_fail\":%lu,\"wifi_data_rx\":%lu,"
      "\"wifi_data_tx\":%lu,\"wifi_decrypt_fail\":%lu,\"wifi_replay_drop\":%lu,"
      "\"wifi_tx_done\":%lu,\"wifi_tx_fail\":%lu,\"wifi_rx_drops\":%lu,"
      "\"dhcp_rx\":%lu,\"dhcp_tx\":%lu,\"dhcp_leases\":%lu,"
      "\"http_reqs\":%lu,\"http_bytes\":%lu,\"ws_clients\":%lu,"
      "\"ws_rx\":%lu,\"ws_tx\":%lu,\"wifi_pm_sleep\":%lu,\"wifi_pm_wake\":%lu,"
      "\"wifi_ps_buf\":%lu,\"wifi_ps_tx\":%lu,\"wifi_tx_retries\":%lu,"
      "\"wifi_tx_retry_drops\":%lu,\"wifi_tx_pmd\":%lu}}",
      static_cast<unsigned long>(stats.rx_frames),
      static_cast<unsigned long>(stats.tx_frames),
      static_cast<unsigned long>(stats.tx_drops),
      static_cast<unsigned long>(stats.fd_rejected),
      static_cast<unsigned long>(stats.bus_errors),
      static_cast<unsigned long>(stats.rx_drops),
      static_cast<unsigned long>(stats.wifi_beacons_tx),
      static_cast<unsigned long>(stats.wifi_probe_resp_tx),
      static_cast<unsigned long>(stats.wifi_clients),
      static_cast<unsigned long>(stats.wifi_auth_ok),
      static_cast<unsigned long>(stats.wifi_assoc_ok),
      static_cast<unsigned long>(stats.wifi_hs_ok),
      static_cast<unsigned long>(stats.wifi_hs_fail),
      static_cast<unsigned long>(stats.wifi_data_rx),
      static_cast<unsigned long>(stats.wifi_data_tx),
      static_cast<unsigned long>(stats.wifi_decrypt_fail),
      static_cast<unsigned long>(stats.wifi_replay_drop),
      static_cast<unsigned long>(stats.wifi_tx_done),
      static_cast<unsigned long>(stats.wifi_tx_fail),
      static_cast<unsigned long>(stats.wifi_rx_drops),
      static_cast<unsigned long>(stats.dhcp_rx),
      static_cast<unsigned long>(stats.dhcp_tx),
      static_cast<unsigned long>(stats.dhcp_leases),
      static_cast<unsigned long>(stats.http_reqs),
      static_cast<unsigned long>(stats.http_bytes),
      static_cast<unsigned long>(stats.ws_clients),
      static_cast<unsigned long>(stats.ws_rx),
      static_cast<unsigned long>(stats.ws_tx),
      static_cast<unsigned long>(stats.wifi_pm_sleep),
      static_cast<unsigned long>(stats.wifi_pm_wake),
      static_cast<unsigned long>(stats.wifi_ps_buf),
      static_cast<unsigned long>(stats.wifi_ps_tx),
      static_cast<unsigned long>(stats.wifi_tx_retries),
      static_cast<unsigned long>(stats.wifi_tx_retry_drops),
      static_cast<unsigned long>(stats.wifi_tx_pmd));
  if (stats_len_i <= 0) return 0U;
  const size_t tail_reserve = static_cast<size_t>(stats_len_i) + 40U;

  static constexpr char kHex[17] = "0123456789ABCDEF";
  bool allocs_truncated = false;
  char entry[80];
  for (size_t i = 0; i < alloc_count && allocs != nullptr; i++) {
    char uid_hex[33]{};
    for (size_t b = 0; b < 16U; b++) {
      uid_hex[b * 2U] = kHex[(allocs[i].unique_id[b] >> 4) & 0x0FU];
      uid_hex[b * 2U + 1U] = kHex[allocs[i].unique_id[b] & 0x0FU];
    }
    const int elen = std::snprintf(
        entry, sizeof(entry), "%s{\"node_id\":%u,\"unique_id\":\"%s\"}",
        i > 0U ? "," : "", static_cast<unsigned>(allocs[i].node_id), uid_hex);
    if (elen <= 0 ||
        pos + static_cast<size_t>(elen) + tail_reserve >= out_cap) {
      allocs_truncated = true;
      break;
    }
    if (!append_fmt(out, out_cap, pos, entry)) {
      allocs_truncated = true;
      break;
    }
  }

  if (!append_fmt(out, out_cap, pos,
                  allocs_truncated ? "],\"allocations_truncated\":true,"
                                   : "],\"allocations_truncated\":false,")) {
    return 0U;
  }
  if (!append_fmt(out, out_cap, pos, tmp)) return 0U;

  return pos;
}

}  // namespace twai_bridge
