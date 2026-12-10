#include "http_ws_codec.hpp"

#include <cstdio>
#include <cstring>

#include "mucore/wifi/crypto.hpp"
#include "wire_protocol.hpp"

namespace twai_bridge::http_ws {

namespace {

constexpr char kWsGuid[] = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11";

char to_lower_ascii(char c) {
  return (c >= 'A' && c <= 'Z') ? static_cast<char>(c + ('a' - 'A')) : c;
}

bool iequals_n(const char* a, size_t alen, const char* b) {
  const size_t blen = std::strlen(b);
  if (alen != blen) return false;
  for (size_t i = 0; i < alen; i++) {
    if (to_lower_ascii(a[i]) != to_lower_ascii(b[i])) return false;
  }
  return true;
}

bool iequals_cstr(const char* a, const char* b) {
  if (a == nullptr || b == nullptr) return false;
  return iequals_n(a, std::strlen(a), b);
}

bool icontains(const char* hay, size_t hlen, const char* needle) {
  const size_t nlen = std::strlen(needle);
  if (nlen == 0U || nlen > hlen) return false;
  for (size_t i = 0; i + nlen <= hlen; i++) {
    bool ok = true;
    for (size_t j = 0; j < nlen; j++) {
      if (to_lower_ascii(hay[i + j]) != to_lower_ascii(needle[j])) {
        ok = false;
        break;
      }
    }
    if (ok) return true;
  }
  return false;
}

void trim_slice(const char*& p, size_t& n) {
  while (n > 0U && (*p == ' ' || *p == '\t')) {
    p++;
    n--;
  }
  while (n > 0U &&
         (p[n - 1U] == ' ' || p[n - 1U] == '\t' || p[n - 1U] == '\r')) {
    n--;
  }
}

}  // namespace

bool is_allowed_origin(const char* origin, const uint8_t ap_ip[4]) {
  if (origin == nullptr || origin[0] == '\0') return false;
  if (iequals_cstr(origin, "https://twai-bridge.e76.ch") ||
      iequals_cstr(origin, "https://twai-bridge.e76.ch:443")) {
    return true;
  }
  if (ap_ip != nullptr) {
    char ip_plain[40]{};
    char ip_port80[44]{};
    std::snprintf(ip_plain, sizeof(ip_plain), "http://%u.%u.%u.%u",
                  static_cast<unsigned>(ap_ip[0]),
                  static_cast<unsigned>(ap_ip[1]),
                  static_cast<unsigned>(ap_ip[2]),
                  static_cast<unsigned>(ap_ip[3]));
    std::snprintf(ip_port80, sizeof(ip_port80), "http://%u.%u.%u.%u:80",
                  static_cast<unsigned>(ap_ip[0]),
                  static_cast<unsigned>(ap_ip[1]),
                  static_cast<unsigned>(ap_ip[2]),
                  static_cast<unsigned>(ap_ip[3]));
    if (iequals_cstr(origin, ip_plain) || iequals_cstr(origin, ip_port80)) {
      return true;
    }
  }
  return false;
}

ParseStatus parse_http_request(const char* buf, size_t len, HttpRequest& out) {
  if (buf == nullptr || len == 0U) return ParseStatus::incomplete;

  // Locate "\r\n\r\n" end-of-headers marker.
  size_t hdr_end = 0U;
  for (size_t i = 0; i + 3U < len; i++) {
    if (buf[i] == '\r' && buf[i + 1U] == '\n' && buf[i + 2U] == '\r' &&
        buf[i + 3U] == '\n') {
      hdr_end = i + 4U;
      break;
    }
  }
  if (hdr_end == 0U) {
    return len >= 2048U ? ParseStatus::invalid : ParseStatus::incomplete;
  }

  out = HttpRequest{};
  out.header_end_offset = hdr_end;

  // Request line: METHOD SP TARGET SP HTTP/1.x\r\n
  size_t line_end = 0U;
  while (line_end < hdr_end && buf[line_end] != '\r' && buf[line_end] != '\n') {
    line_end++;
  }
  size_t sp1 = 0U;
  while (sp1 < line_end && buf[sp1] != ' ') sp1++;
  if (sp1 == 0U || sp1 >= line_end) return ParseStatus::invalid;

  if (sp1 == 3U && std::memcmp(buf, "GET", 3U) == 0) {
    out.method = HttpMethod::get;
  } else if (sp1 == 4U && std::memcmp(buf, "HEAD", 4U) == 0) {
    out.method = HttpMethod::head;
  } else if (sp1 == 4U && std::memcmp(buf, "POST", 4U) == 0) {
    out.method = HttpMethod::post;
  } else if (sp1 == 7U && std::memcmp(buf, "OPTIONS", 7U) == 0) {
    out.method = HttpMethod::options;
  } else {
    out.method = HttpMethod::unknown;
  }

  size_t target_start = sp1 + 1U;
  size_t target_end = target_start;
  while (target_end < line_end && buf[target_end] != ' ') target_end++;
  if (target_end <= target_start) return ParseStatus::invalid;

  // Strip query string (?...) when storing canonical path.
  size_t path_len = target_end - target_start;
  for (size_t i = 0; i < path_len; i++) {
    if (buf[target_start + i] == '?') {
      path_len = i;
      break;
    }
  }
  const size_t copy_path =
      path_len < (sizeof(out.path) - 1U) ? path_len : (sizeof(out.path) - 1U);
  std::memcpy(out.path, buf + target_start, copy_path);
  out.path[copy_path] = '\0';

  // Parse headers.
  bool has_upgrade_ws = false;
  bool has_conn_upgrade = false;
  size_t pos = line_end;
  while (pos < hdr_end && (buf[pos] == '\r' || buf[pos] == '\n')) pos++;

  while (pos < hdr_end) {
    size_t eol = pos;
    while (eol < hdr_end && buf[eol] != '\r' && buf[eol] != '\n') eol++;
    if (eol == pos) break;

    size_t colon = pos;
    while (colon < eol && buf[colon] != ':') colon++;
    if (colon < eol) {
      const char* k = buf + pos;
      const size_t klen = colon - pos;
      const char* v = buf + colon + 1U;
      size_t vlen = eol - (colon + 1U);
      trim_slice(v, vlen);

      if (iequals_n(k, klen, "upgrade") && icontains(v, vlen, "websocket")) {
        has_upgrade_ws = true;
      } else if (iequals_n(k, klen, "connection") &&
                 icontains(v, vlen, "upgrade")) {
        has_conn_upgrade = true;
      } else if (iequals_n(k, klen, "sec-websocket-key")) {
        const size_t c =
            vlen < (sizeof(out.ws_key) - 1U) ? vlen : (sizeof(out.ws_key) - 1U);
        std::memcpy(out.ws_key, v, c);
        out.ws_key[c] = '\0';
      } else if (iequals_n(k, klen, "origin")) {
        if (vlen >= sizeof(out.origin)) {
          // Oversize Origin cannot match any allowed origin; store sentinel.
          std::memcpy(out.origin, "invalid", 8U);
        } else {
          std::memcpy(out.origin, v, vlen);
          out.origin[vlen] = '\0';
        }
      } else if (iequals_n(k, klen, "if-none-match")) {
        const size_t c = vlen < (sizeof(out.if_none_match) - 1U)
                             ? vlen
                             : (sizeof(out.if_none_match) - 1U);
        std::memcpy(out.if_none_match, v, c);
        out.if_none_match[c] = '\0';
      } else if (iequals_n(k, klen, "content-length")) {
        // Strict, overflow-safe decimal parsing (H2 / NET-3): reject empty,
        // non-digit, duplicate-conflicting, or > kMaxContentLength values.
        if (vlen == 0U) return ParseStatus::invalid;
        size_t cl = 0U;
        for (size_t i = 0; i < vlen; i++) {
          if (v[i] < '0' || v[i] > '9') return ParseStatus::invalid;
          const size_t digit = static_cast<size_t>(v[i] - '0');
          if (cl > (HttpRequest::kMaxContentLength - digit) / 10U) {
            return ParseStatus::invalid;
          }
          cl = cl * 10U + digit;
        }
        if (out.has_content_length && out.content_length != cl) {
          return ParseStatus::invalid;
        }
        out.has_content_length = true;
        out.content_length = cl;
      }
    }
    pos = eol;
    while (pos < hdr_end && (buf[pos] == '\r' || buf[pos] == '\n')) pos++;
  }

  out.is_ws_upgrade =
      has_upgrade_ws && has_conn_upgrade && (out.ws_key[0] != '\0');
  return ParseStatus::complete;
}

bool compute_ws_accept(const char* ws_key, char* out_accept, size_t cap) {
  if (ws_key == nullptr || out_accept == nullptr || cap < 29U) return false;
  const size_t klen = std::strlen(ws_key);
  if (klen == 0U || klen > 60U) return false;

  mucore::wifi::crypto::Sha1Ctx sha{};
  mucore::wifi::crypto::sha1_init(sha);
  mucore::wifi::crypto::sha1_update(
      sha, reinterpret_cast<const uint8_t*>(ws_key), klen);
  mucore::wifi::crypto::sha1_update(
      sha, reinterpret_cast<const uint8_t*>(kWsGuid), sizeof(kWsGuid) - 1U);
  uint8_t digest[20]{};
  mucore::wifi::crypto::sha1_final(sha, digest);
  return wire::base64_encode(digest, sizeof(digest), out_accept, cap) == 28U;
}

size_t encode_ws_frame(uint8_t opcode, const uint8_t* payload,
                       size_t payload_len, uint8_t* out, size_t out_cap) {
  if (out == nullptr) return 0U;
  if (payload == nullptr && payload_len > 0U) return 0U;

  size_t hdr_len = 2U;
  if (payload_len >= 126U && payload_len <= 65535U) {
    hdr_len = 4U;
  } else if (payload_len > 65535U) {
    return 0U;
  }
  if (hdr_len + payload_len > out_cap) return 0U;

  out[0] = static_cast<uint8_t>(0x80U | (opcode & 0x0FU));
  if (payload_len < 126U) {
    out[1] = static_cast<uint8_t>(payload_len);
  } else {
    out[1] = 126U;
    out[2] = static_cast<uint8_t>((payload_len >> 8) & 0xFFU);
    out[3] = static_cast<uint8_t>(payload_len & 0xFFU);
  }
  if (payload_len > 0U) {
    std::memcpy(out + hdr_len, payload, payload_len);
  }
  return hdr_len + payload_len;
}

ParseStatus decode_ws_frame_inplace(uint8_t* buf, size_t len,
                                    size_t max_payload, WsFrameView& out) {
  if (buf == nullptr || len < 2U) return ParseStatus::incomplete;

  const uint8_t b0 = buf[0];
  const uint8_t b1 = buf[1];
  // RFC 6455 §5.2: RSV1..3 must be 0 when no extensions are negotiated.
  if ((b0 & 0x70U) != 0U) return ParseStatus::invalid;
  const bool fin = (b0 & 0x80U) != 0U;
  const uint8_t opcode = static_cast<uint8_t>(b0 & 0x0FU);
  const bool masked = (b1 & 0x80U) != 0U;
  // RFC 6455 §5.1: All client->server frames MUST be masked.
  if (!masked) return ParseStatus::invalid;

  // Accept only unfragmented Text/Binary/Close/Ping/Pong opcodes.
  const bool is_ctrl = (opcode & 0x08U) != 0U;
  if (opcode != 0x01U && opcode != 0x02U && opcode != 0x08U &&
      opcode != 0x09U && opcode != 0x0AU) {
    return ParseStatus::invalid;
  }
  if (!fin) return ParseStatus::invalid;

  size_t plen = static_cast<size_t>(b1 & 0x7FU);
  size_t pos = 2U;

  if (plen == 126U) {
    if (len < 4U) return ParseStatus::incomplete;
    plen = (static_cast<size_t>(buf[2]) << 8) | buf[3];
    if (plen < 126U) return ParseStatus::invalid;  // Non-minimal encoding
    pos = 4U;
  } else if (plen == 127U) {
    return ParseStatus::invalid;
  }

  if (is_ctrl && plen > 125U) return ParseStatus::invalid;
  if (plen > max_payload) return ParseStatus::invalid;

  if (len < pos + 4U + plen) return ParseStatus::incomplete;

  uint8_t mask[4]{};
  std::memcpy(mask, buf + pos, 4U);
  pos += 4U;
  for (size_t i = 0; i < plen; i++) {
    buf[pos + i] ^= mask[i & 3U];
  }

  out.fin = fin;
  out.opcode = opcode;
  out.payload_offset = pos;
  out.payload_len = plen;
  out.consumed = pos + plen;
  return ParseStatus::complete;
}

}  // namespace twai_bridge::http_ws
