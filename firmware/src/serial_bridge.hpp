// COBS-framed WebSerial bridge running over any mucore::hal::UartPort (e.g.
// ESP32-C3 hardware USB Serial/JTAG). Carries the exact same payloads as the
// WebSocket endpoint:
//   frame_type 0x01 : UTF-8 JSON control/status (get_status, set_config, status)
//   frame_type 0x02 : binary 0x2935 timestamped CAN envelope
//
// Maintains its own 2 KiB static TX ring so status JSON responses > 512 B
// stream smoothly through UsbSerialJtag's 512 B hardware TX ring without
// ever tearing a COBS packet boundary.
#pragma once

#include <cstddef>
#include <cstdint>

#include "mucore/hal/interfaces.hpp"
#include "wire_protocol.hpp"

namespace twai_bridge {

class SerialBridge {
 public:
  static constexpr size_t kTxRingBytes = 4096U;

  using ControlJsonCb = void (*)(const char* json, size_t len, void* ctx);
  using CanEnvelopeCb = void (*)(const uint8_t* env, size_t len, void* ctx);

  void init(mucore::hal::UartPort& port, ControlJsonCb on_json,
            CanEnvelopeCb on_env, void* ctx);

  void poll();

  bool send_json(const char* json, size_t len);
  bool send_can_envelope(const uint8_t* env, size_t len);

  size_t tx_pending() const { return tx_count_; }

 private:
  static void on_packet_trampoline(uint8_t frame_type, const uint8_t* payload,
                                   size_t len, void* ctx);

  bool enqueue_framed(uint8_t frame_type, const uint8_t* payload, size_t len);
  void flush_tx();

  mucore::hal::UartPort* port_ = nullptr;
  ControlJsonCb on_json_ = nullptr;
  CanEnvelopeCb on_env_ = nullptr;
  void* ctx_ = nullptr;
  wire::CobsStreamDecoder<1024U> decoder_{};

  uint8_t tx_ring_[kTxRingBytes]{};
  size_t tx_head_ = 0U;
  size_t tx_tail_ = 0U;
  size_t tx_count_ = 0U;
  uint8_t tx_scratch_[3840]{};
};

}  // namespace twai_bridge
