#include "wire_protocol.hpp"

#include <cstring>

namespace twai_bridge::wire {

namespace {

inline uint16_t load_le16(const uint8_t* p) {
  return static_cast<uint16_t>(static_cast<uint16_t>(p[0]) |
                               (static_cast<uint16_t>(p[1]) << 8));
}

inline uint32_t load_le32(const uint8_t* p) {
  return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) |
         (static_cast<uint32_t>(p[2]) << 16) |
         (static_cast<uint32_t>(p[3]) << 24);
}

inline uint64_t load_le64(const uint8_t* p) {
  return static_cast<uint64_t>(load_le32(p)) |
         (static_cast<uint64_t>(load_le32(p + 4U)) << 32);
}

inline void store_le16(uint8_t* p, uint16_t v) {
  p[0] = static_cast<uint8_t>(v & 0xFFU);
  p[1] = static_cast<uint8_t>((v >> 8) & 0xFFU);
}

inline void store_le32(uint8_t* p, uint32_t v) {
  p[0] = static_cast<uint8_t>(v & 0xFFU);
  p[1] = static_cast<uint8_t>((v >> 8) & 0xFFU);
  p[2] = static_cast<uint8_t>((v >> 16) & 0xFFU);
  p[3] = static_cast<uint8_t>((v >> 24) & 0xFFU);
}

inline void store_le64(uint8_t* p, uint64_t v) {
  store_le32(p, static_cast<uint32_t>(v & 0xFFFFFFFFULL));
  store_le32(p + 4U, static_cast<uint32_t>((v >> 32) & 0xFFFFFFFFULL));
}

}  // namespace

uint16_t crc16_ccitt_false(const uint8_t* data, size_t len, uint16_t seed) {
  uint16_t crc = seed;
  for (size_t i = 0; i < len; i++) {
    crc ^= static_cast<uint16_t>(static_cast<uint16_t>(data[i]) << 8);
    for (int b = 0; b < 8; b++) {
      if ((crc & 0x8000U) != 0U) {
        crc = static_cast<uint16_t>((crc << 1) ^ 0x1021U);
      } else {
        crc = static_cast<uint16_t>(crc << 1);
      }
    }
  }
  return crc;
}

size_t pack_dronecan_udp(const mucore::hal::CanFrame& frame, uint8_t* out,
                         size_t cap) {
  if (out == nullptr || frame.len > 8U) return 0U;
  const size_t total = kUdpHeaderBytes + frame.len;
  if (cap < total) return 0U;

  store_le16(out + 0U, kUdpMagic);
  store_le16(out + 4U, 0x0000U);  // Classic CAN (flags bit 0 = 0)
  const uint32_t msg_id = (frame.id & 0x1FFFFFFFU) |
                          (frame.extended ? (1U << 31) : 0U) |
                          (frame.remote ? (1U << 30) : 0U);
  store_le32(out + 6U, msg_id);
  if (frame.len > 0U) {
    std::memcpy(out + kUdpHeaderBytes, frame.data, frame.len);
  }
  const uint16_t crc = crc16_ccitt_false(out + 4U, total - 4U);
  store_le16(out + 2U, crc);
  return total;
}

bool unpack_dronecan_udp(const uint8_t* pkt, size_t len,
                         mucore::hal::CanFrame& out, bool* is_canfd) {
  if (pkt == nullptr || len < kUdpHeaderBytes || len > kMaxUdpBytes) {
    return false;
  }
  if (load_le16(pkt + 0U) != kUdpMagic) return false;
  const uint16_t expected_crc = load_le16(pkt + 2U);
  if (crc16_ccitt_false(pkt + 4U, len - 4U) != expected_crc) return false;

  const uint16_t flags = load_le16(pkt + 4U);
  const bool fd = (flags & 0x0001U) != 0U;
  if (is_canfd != nullptr) *is_canfd = fd;
  // Classic TWAI hardware cannot transmit CAN FD frames; rejecting FD-flagged
  // envelopes prevents TAO-off FD payloads from being misinterpreted by classic
  // DroneCAN receivers as corrupted values.
  if (fd) return false;

  const size_t payload_len = len - kUdpHeaderBytes;
  if (payload_len > 8U) return false;  // Classic TWAI supports 0..8 bytes.

  const uint32_t raw_id = load_le32(pkt + 6U);
  // Reject error/reserved bit 29 and out-of-range standard (11-bit) IDs.
  if ((raw_id & (1U << 29)) != 0U) return false;
  const bool extended = (raw_id & (1U << 31)) != 0U;
  if (!extended && (raw_id & 0x1FFFF800U) != 0U) return false;

  out = mucore::hal::CanFrame{};
  out.extended = extended;
  out.remote = (raw_id & (1U << 30)) != 0U;
  out.id = raw_id & (out.extended ? 0x1FFFFFFFU : 0x7FFU);
  out.len = static_cast<uint8_t>(payload_len);
  if (payload_len > 0U) {
    std::memcpy(out.data, pkt + kUdpHeaderBytes, payload_len);
  }
  return true;
}

size_t pack_ws_envelope(const uint8_t* udp_pkt, size_t udp_len, uint64_t ts_us,
                        bool is_tx, uint8_t iface, uint8_t* out, size_t cap) {
  if (udp_pkt == nullptr || out == nullptr || udp_len < kUdpHeaderBytes ||
      udp_len > kMaxUdpBytes) {
    return 0U;
  }
  const size_t total = kEnvHeaderBytes + udp_len;
  if (cap < total) return 0U;

  store_le16(out + 0U, kEnvMagic);
  out[2] = static_cast<uint8_t>((is_tx ? 0x80U : 0x00U) | (iface & 0x7FU));
  out[3] = 0x00U;
  store_le64(out + 4U, ts_us);
  std::memcpy(out + kEnvHeaderBytes, udp_pkt, udp_len);
  return total;
}

size_t pack_ws_envelope_from_frame(const mucore::hal::CanFrame& frame,
                                   bool is_tx, uint8_t iface, uint8_t* out,
                                   size_t cap) {
  uint8_t udp[kMaxUdpBytes]{};
  const size_t udp_len = pack_dronecan_udp(frame, udp, sizeof(udp));
  if (udp_len == 0U) return 0U;
  return pack_ws_envelope(udp, udp_len, frame.ts_us, is_tx, iface, out, cap);
}

bool unpack_ws_envelope(const uint8_t* env, size_t len,
                        mucore::hal::CanFrame& out_frame, uint64_t* out_ts_us,
                        bool* out_is_tx, uint8_t* out_iface,
                        const uint8_t** out_inner_udp, size_t* out_inner_len) {
  if (env == nullptr || len < kEnvHeaderBytes + kUdpHeaderBytes ||
      len > kMaxEnvBytes) {
    return false;
  }
  if (load_le16(env + 0U) != kEnvMagic) return false;
  const uint8_t meta = env[2];
  const uint64_t ts_us = load_le64(env + 4U);
  const uint8_t* inner = env + kEnvHeaderBytes;
  const size_t inner_len = len - kEnvHeaderBytes;

  if (!unpack_dronecan_udp(inner, inner_len, out_frame)) return false;
  out_frame.ts_us = ts_us;

  if (out_ts_us != nullptr) *out_ts_us = ts_us;
  if (out_is_tx != nullptr) *out_is_tx = (meta & 0x80U) != 0U;
  if (out_iface != nullptr) *out_iface = static_cast<uint8_t>(meta & 0x7FU);
  if (out_inner_udp != nullptr) *out_inner_udp = inner;
  if (out_inner_len != nullptr) *out_inner_len = inner_len;
  return true;
}

size_t cobs_encode(const uint8_t* src, size_t src_len, uint8_t* dst,
                   size_t dst_cap) {
  if (dst == nullptr || dst_cap == 0U) return 0U;
  if (src == nullptr && src_len > 0U) return 0U;

  size_t code_idx = 0U;
  size_t write_idx = 1U;
  uint8_t code = 1U;
  if (write_idx > dst_cap) return 0U;

  for (size_t i = 0; i < src_len; i++) {
    if (src[i] == 0x00U) {
      dst[code_idx] = code;
      code_idx = write_idx++;
      if (write_idx > dst_cap) return 0U;
      code = 1U;
    } else {
      if (write_idx >= dst_cap) return 0U;
      dst[write_idx++] = src[i];
      code++;
      if (code == 0xFFU) {
        dst[code_idx] = code;
        code_idx = write_idx++;
        if (write_idx > dst_cap && i + 1U < src_len) return 0U;
        code = 1U;
      }
    }
  }
  if (code_idx >= dst_cap) return 0U;
  dst[code_idx] = code;
  return write_idx;
}

size_t cobs_decode(const uint8_t* src, size_t src_len, uint8_t* dst,
                   size_t dst_cap) {
  if (src == nullptr || dst == nullptr || src_len == 0U) return 0U;

  size_t read_idx = 0U;
  size_t write_idx = 0U;
  while (read_idx < src_len) {
    const uint8_t code = src[read_idx++];
    if (code == 0U) return 0U;
    const size_t copy_len = static_cast<size_t>(code - 1U);
    if (read_idx + copy_len > src_len) return 0U;
    for (size_t i = 0; i < copy_len; i++) {
      const uint8_t b = src[read_idx++];
      if (b == 0U || write_idx >= dst_cap) return 0U;
      dst[write_idx++] = b;
    }
    if (code < 0xFFU && read_idx < src_len) {
      if (write_idx >= dst_cap) return 0U;
      dst[write_idx++] = 0x00U;
    }
  }
  return write_idx;
}

size_t pack_serial_frame(uint8_t frame_type, const uint8_t* payload,
                         size_t payload_len, uint8_t* out, size_t out_cap) {
  if (out == nullptr || out_cap < 3U) return 0U;
  if (payload == nullptr && payload_len > 0U) return 0U;

  // Encode [frame_type][payload] inline without large temporary buffer.
  size_t code_idx = 0U;
  size_t write_idx = 1U;
  uint8_t code = 1U;

  auto emit_byte = [&](uint8_t b, bool has_more) -> bool {
    if (b == 0x00U) {
      out[code_idx] = code;
      code_idx = write_idx++;
      if (write_idx >= out_cap) return false;
      code = 1U;
    } else {
      if (write_idx + 1U >= out_cap) return false;
      out[write_idx++] = b;
      code++;
      if (code == 0xFFU) {
        out[code_idx] = code;
        code_idx = write_idx++;
        if (has_more && write_idx >= out_cap) return false;
        code = 1U;
      }
    }
    return true;
  };

  if (!emit_byte(frame_type, payload_len > 0U)) return 0U;
  for (size_t i = 0; i < payload_len; i++) {
    if (!emit_byte(payload[i], i + 1U < payload_len)) return 0U;
  }
  if (code_idx >= out_cap || write_idx >= out_cap) return 0U;
  out[code_idx] = code;
  out[write_idx++] = 0x00U;
  return write_idx;
}

size_t base64_encode(const uint8_t* src, size_t src_len, char* out,
                     size_t out_cap) {
  static constexpr char kTab[65] =
      "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
  const size_t needed = ((src_len + 2U) / 3U) * 4U;
  if (out == nullptr || out_cap < needed + 1U) return 0U;

  size_t j = 0U;
  for (size_t i = 0; i < src_len; i += 3U) {
    const uint32_t a = src[i];
    const uint32_t b = (i + 1U < src_len) ? src[i + 1U] : 0U;
    const uint32_t c = (i + 2U < src_len) ? src[i + 2U] : 0U;
    const uint32_t triple = (a << 16) | (b << 8) | c;
    out[j++] = kTab[(triple >> 18) & 0x3FU];
    out[j++] = kTab[(triple >> 12) & 0x3FU];
    out[j++] = (i + 1U < src_len) ? kTab[(triple >> 6) & 0x3FU] : '=';
    out[j++] = (i + 2U < src_len) ? kTab[triple & 0x3FU] : '=';
  }
  out[j] = '\0';
  return j;
}

}  // namespace twai_bridge::wire
