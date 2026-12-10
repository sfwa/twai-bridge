// Portable zero-heap wire protocol codecs shared across ESP32-C3 firmware and
// host unit tests:
//   - DroneCAN Chapter 4.2 UDP packet (magic 0x2934, CRC-16-CCITT-FALSE)
//   - TWAI-Bridge WebSocket / WebSerial timestamped envelope (magic 0x2935)
//   - COBS + 0x00 framing for USB Serial / WebSerial (0x01=JSON, 0x02=0x2935)
//   - Base64 encoder for RFC 6455 Sec-WebSocket-Accept
#pragma once

#include <cstddef>
#include <cstdint>

#include "mucore/hal/interfaces.hpp"

namespace twai_bridge::wire {

inline constexpr uint16_t kUdpMagic = 0x2934U;
inline constexpr uint16_t kEnvMagic = 0x2935U;
inline constexpr size_t kUdpHeaderBytes = 10U;
inline constexpr size_t kEnvHeaderBytes = 12U;
inline constexpr size_t kMaxUdpBytes = kUdpHeaderBytes + 64U;
inline constexpr size_t kMaxEnvBytes = kEnvHeaderBytes + kMaxUdpBytes;

inline constexpr uint8_t kSerialTypeJson = 0x01U;
inline constexpr uint8_t kSerialTypeCanEnv = 0x02U;

uint16_t crc16_ccitt_false(const uint8_t* data, size_t len,
                           uint16_t seed = 0xFFFFU);

// Pack a classic CAN (or up to 64-byte) frame into a Chapter 4.2 0x2934 UDP
// packet. Returns byte length written (10..74), or 0 on error.
size_t pack_dronecan_udp(const mucore::hal::CanFrame& frame, uint8_t* out,
                         size_t cap);

// Validate and unpack a Chapter 4.2 0x2934 UDP packet into a classic CAN frame.
// Rejects malformed CRC, wrong magic, or payloads > 8 bytes (classic TWAI).
bool unpack_dronecan_udp(const uint8_t* pkt, size_t len,
                         mucore::hal::CanFrame& out, bool* is_canfd = nullptr);

// Pack a 12-byte 0x2935 envelope around an existing 0x2934 UDP packet.
size_t pack_ws_envelope(const uint8_t* udp_pkt, size_t udp_len, uint64_t ts_us,
                        bool is_tx, uint8_t iface, uint8_t* out, size_t cap);

// Convenience: pack a CanFrame directly into a 0x2935 envelope.
size_t pack_ws_envelope_from_frame(const mucore::hal::CanFrame& frame,
                                   bool is_tx, uint8_t iface, uint8_t* out,
                                   size_t cap);

// Validate a 0x2935 envelope AND its inner 0x2934 packet; outputs the frame,
// inner UDP pointer/length, direction, and interface index.
bool unpack_ws_envelope(const uint8_t* env, size_t len,
                        mucore::hal::CanFrame& out_frame, uint64_t* out_ts_us,
                        bool* out_is_tx, uint8_t* out_iface,
                        const uint8_t** out_inner_udp = nullptr,
                        size_t* out_inner_len = nullptr);

// Consistent Overhead Byte Stuffing (COBS), zero-free output without trailing
// 0x00 delimiter. Returns encoded length, or 0 on overflow.
size_t cobs_encode(const uint8_t* src, size_t src_len, uint8_t* dst,
                   size_t dst_cap);

// Decode a COBS block (excluding trailing 0x00). Returns decoded length, or 0
// on invalid framing / overflow (empty input is rejected).
size_t cobs_decode(const uint8_t* src, size_t src_len, uint8_t* dst,
                   size_t dst_cap);

// Pack [frame_type][payload] with COBS + trailing 0x00 delimiter.
size_t pack_serial_frame(uint8_t frame_type, const uint8_t* payload,
                         size_t payload_len, uint8_t* out, size_t out_cap);

// Streaming COBS decoder with fixed static buffer.
template <size_t kMaxEncoded>
class CobsStreamDecoder {
 public:
  using PacketCb = void (*)(uint8_t frame_type, const uint8_t* payload,
                            size_t len, void* ctx);

  void reset() {
    len_ = 0U;
    overflow_ = false;
  }

  void push(const uint8_t* data, size_t n, PacketCb cb, void* ctx) {
    for (size_t i = 0; i < n; i++) {
      const uint8_t b = data[i];
      if (b == 0x00U) {
        if (!overflow_ && len_ > 0U) {
          uint8_t dec[kMaxEncoded]{};
          const size_t dlen = cobs_decode(buf_, len_, dec, sizeof(dec));
          if (dlen >= 1U && cb != nullptr) {
            cb(dec[0], dec + 1U, dlen - 1U, ctx);
          }
        }
        len_ = 0U;
        overflow_ = false;
      } else if (!overflow_) {
        if (len_ < kMaxEncoded) {
          buf_[len_++] = b;
        } else {
          overflow_ = true;
        }
      }
    }
  }

 private:
  uint8_t buf_[kMaxEncoded]{};
  size_t len_ = 0U;
  bool overflow_ = false;
};

// RFC 4648 Base64 encoding (null-terminated). Returns length excluding NUL.
size_t base64_encode(const uint8_t* src, size_t src_len, char* out,
                     size_t out_cap);

}  // namespace twai_bridge::wire
