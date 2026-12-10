#include "serial_bridge.hpp"

namespace twai_bridge {

void SerialBridge::init(mucore::hal::UartPort& port, ControlJsonCb on_json,
                        CanEnvelopeCb on_env, void* ctx) {
  port_ = &port;
  on_json_ = on_json;
  on_env_ = on_env;
  ctx_ = ctx;
  decoder_.reset();
  tx_head_ = 0U;
  tx_tail_ = 0U;
  tx_count_ = 0U;
}

void SerialBridge::on_packet_trampoline(uint8_t frame_type,
                                        const uint8_t* payload, size_t len,
                                        void* ctx) {
  auto* self = static_cast<SerialBridge*>(ctx);
  if (self == nullptr) return;
  if (frame_type == wire::kSerialTypeJson && self->on_json_ != nullptr) {
    self->on_json_(reinterpret_cast<const char*>(payload), len, self->ctx_);
  } else if (frame_type == wire::kSerialTypeCanEnv && self->on_env_ != nullptr) {
    self->on_env_(payload, len, self->ctx_);
  }
}

void SerialBridge::flush_tx() {
  if (port_ == nullptr || tx_count_ == 0U) return;
  while (tx_count_ > 0U) {
    const size_t avail = port_->write_space();
    if (avail == 0U) break;
    const size_t contig = (tx_head_ + tx_count_ <= kTxRingBytes)
                              ? tx_count_
                              : (kTxRingBytes - tx_head_);
    const size_t chunk = contig < avail ? contig : avail;
    const size_t wrote = port_->write(tx_ring_ + tx_head_, chunk);
    if (wrote == 0U) break;
    tx_head_ = (tx_head_ + wrote) % kTxRingBytes;
    tx_count_ -= wrote;
  }
}

bool SerialBridge::enqueue_framed(uint8_t frame_type, const uint8_t* payload,
                                  size_t len) {
  if (port_ == nullptr || (payload == nullptr && len > 0U)) return false;
  flush_tx();
  // Fast-path drop before COBS encoding if USB host isn't draining TX ring.
  if ((kTxRingBytes - tx_count_) < (len + 3U)) return false;
  const size_t n = wire::pack_serial_frame(frame_type, payload, len,
                                           tx_scratch_, sizeof(tx_scratch_));
  if (n == 0U || (kTxRingBytes - tx_count_) < n) return false;

  for (size_t i = 0; i < n; i++) {
    tx_ring_[tx_tail_] = tx_scratch_[i];
    tx_tail_ = (tx_tail_ + 1U) % kTxRingBytes;
  }
  tx_count_ += n;
  flush_tx();
  return true;
}

void SerialBridge::poll() {
  if (port_ == nullptr) return;
  flush_tx();
  uint8_t chunk[128]{};
  for (int i = 0; i < 8; i++) {
    const size_t n = port_->read(chunk, sizeof(chunk));
    if (n == 0U) break;
    decoder_.push(chunk, n, on_packet_trampoline, this);
  }
  flush_tx();
}

bool SerialBridge::send_json(const char* json, size_t len) {
  return enqueue_framed(wire::kSerialTypeJson,
                        reinterpret_cast<const uint8_t*>(json), len);
}

bool SerialBridge::send_can_envelope(const uint8_t* env, size_t len) {
  return enqueue_framed(wire::kSerialTypeCanEnv, env, len);
}

}  // namespace twai_bridge
