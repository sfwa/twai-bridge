// Lock-free SPSC bridge between the high-priority CAN scheduler group
// (`can_task`) and the single-owner network/serial/DroneCAN group
// (`net_and_serial_task`).
//
// Invariant (eliminates C1 preemption races):
//   - Only `service_hw()` runs in `can_task` (owning `mucore::hal::CanBus`).
//   - Only `open()`, `send()`, `receive()`, `take_bus_error()`, and getters run
//     in `net_and_serial_task` (owning lwIP, WifiAp, SerialBridge, and
//     DroneCanBridgeNode).
//   - Cross-group traffic flows solely through two lock-free SPSC rings
//     (64 frames each — absorbing 38-frame DroneCAN file.Read bursts cleanly)
//     and atomic status/command handshakes.
#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>

#include "mucore/core/spsc_ring.hpp"
#include "mucore/hal/interfaces.hpp"

namespace twai_bridge {

class CanBridgeQueue final : public mucore::hal::CanBus {
 public:
  static constexpr size_t kRxRingDepth = 128U;
  static constexpr size_t kTxRingDepth = 64U;

  using WakeFn = void (*)();

  void set_wakeups(WakeFn wake_can, WakeFn wake_net) {
    wake_can_ = wake_can;
    wake_net_ = wake_net;
  }

  // ---- Called from net_and_serial_task (single consumer/producer) ----

  bool open(uint32_t bitrate,
            mucore::hal::CanMode mode = mucore::hal::CanMode::normal) override {
    if (bitrate == 0U) return false;
    pending_bitrate_.store(bitrate, std::memory_order_relaxed);
    pending_mode_.store(static_cast<uint8_t>(mode), std::memory_order_relaxed);
    listen_only_.store(mode == mucore::hal::CanMode::listen_only,
                       std::memory_order_release);
    // Clear stale bus-error latch on candidate switch.
    bus_error_latched_.store(false, std::memory_order_relaxed);
    // Drop queued TX frames when entering listen-only mode or switching baud.
    tx_flush_req_.store(true, std::memory_order_release);
    open_req_seq_.fetch_add(1U, std::memory_order_release);
    open_.store(true, std::memory_order_release);
    if (wake_can_ != nullptr) wake_can_();
    return true;
  }

  void close() override {
    open_.store(false, std::memory_order_release);
    close_req_seq_.fetch_add(1U, std::memory_order_release);
    if (wake_can_ != nullptr) wake_can_();
  }

  bool is_open() const override {
    return open_.load(std::memory_order_acquire);
  }

  bool send(const mucore::hal::CanFrame& frame, bool = false) override {
    if (!open_.load(std::memory_order_acquire) ||
        listen_only_.load(std::memory_order_acquire)) {
      return false;
    }
    if (!tx_ring_.push(frame)) {
      tx_drops_.fetch_add(1U, std::memory_order_relaxed);
      return false;
    }
    if (wake_can_ != nullptr) wake_can_();
    return true;
  }

  bool receive(mucore::hal::CanFrame& out) override {
    return rx_ring_.pop(out);
  }

  bool take_bus_error() override {
    return bus_error_latched_.exchange(false, std::memory_order_acq_rel);
  }

  bool error_warning() const override {
    return error_warning_.load(std::memory_order_acquire);
  }

  uint32_t rx_dropped() const override {
    return hw_rx_drops_.load(std::memory_order_relaxed) +
           ring_rx_drops_.load(std::memory_order_relaxed);
  }

  uint32_t tx_dropped() const {
    return tx_drops_.load(std::memory_order_relaxed);
  }

  uint32_t bus_error_count() const {
    return bus_errors_.load(std::memory_order_relaxed);
  }

  uint32_t can_heartbeat() const {
    return can_heartbeat_.load(std::memory_order_acquire);
  }

  // ---- Called ONLY from can_task (single owner of `hw_can`) ----

  void service_hw(mucore::hal::CanBus& hw_can) {
    can_heartbeat_.fetch_add(1U, std::memory_order_release);

    const uint32_t cseq = close_req_seq_.load(std::memory_order_acquire);
    if (cseq != handled_close_seq_) {
      handled_close_seq_ = cseq;
      hw_can.close();
      mucore::hal::CanFrame discard{};
      while (tx_ring_.pop(discard)) {
      }
    }

    const uint32_t oseq = open_req_seq_.load(std::memory_order_acquire);
    if (oseq != handled_open_seq_) {
      handled_open_seq_ = oseq;
      const uint32_t br = pending_bitrate_.load(std::memory_order_relaxed);
      const auto mode = static_cast<mucore::hal::CanMode>(
          pending_mode_.load(std::memory_order_relaxed));
      if (tx_flush_req_.exchange(false, std::memory_order_acq_rel)) {
        mucore::hal::CanFrame discard{};
        while (tx_ring_.pop(discard)) {
        }
      }
      (void)hw_can.open(br, mode);
      (void)hw_can.take_bus_error();
    }

    // Drain hardware RX FIFO into rx_ring_.
    bool pushed_rx = false;
    mucore::hal::CanFrame f{};
    for (int i = 0; i < 32; i++) {
      if (!hw_can.receive(f)) break;
      if (rx_ring_.push(f)) {
        pushed_rx = true;
      } else {
        ring_rx_drops_.fetch_add(1U, std::memory_order_relaxed);
      }
    }

    // Drain tx_ring_ into hardware TWAI TX queue (stop cleanly if HW TX ring
    // is temporarily full — remaining frames stay queued in tx_ring_!).
    if (!listen_only_.load(std::memory_order_acquire) && hw_can.is_open()) {
      for (int i = 0; i < 16; i++) {
        mucore::hal::CanFrame tx_f{};
        if (!has_stashed_tx_) {
          if (!tx_ring_.pop(tx_f)) break;
        } else {
          tx_f = stashed_tx_;
        }
        if (!hw_can.send(tx_f, false)) {
          stashed_tx_ = tx_f;
          has_stashed_tx_ = true;
          break;
        }
        has_stashed_tx_ = false;
      }
    } else {
      has_stashed_tx_ = false;
    }

    // Snapshot HW error & drop telemetry atomically for net_and_serial_task.
    if (hw_can.take_bus_error()) {
      bus_error_latched_.store(true, std::memory_order_release);
    }
    const uint8_t st = hw_can.status(true);
    if ((st & mucore::hal::can_status::bus_error) != 0U) {
      bus_errors_.fetch_add(1U, std::memory_order_relaxed);
      bus_error_latched_.store(true, std::memory_order_release);
    }
    error_warning_.store(hw_can.error_warning(), std::memory_order_release);
    hw_rx_drops_.store(hw_can.rx_dropped(), std::memory_order_relaxed);

    if (pushed_rx && wake_net_ != nullptr) {
      wake_net_();
    }
  }

 private:
  mucore::SpscRing<mucore::hal::CanFrame, kRxRingDepth> rx_ring_{};
  mucore::SpscRing<mucore::hal::CanFrame, kTxRingDepth> tx_ring_{};

  WakeFn wake_can_ = nullptr;
  WakeFn wake_net_ = nullptr;

  std::atomic<bool> open_{false};
  std::atomic<bool> listen_only_{false};
  std::atomic<uint32_t> pending_bitrate_{1000000U};
  std::atomic<uint8_t> pending_mode_{
      static_cast<uint8_t>(mucore::hal::CanMode::normal)};
  std::atomic<bool> tx_flush_req_{false};
  std::atomic<uint32_t> open_req_seq_{0U};
  std::atomic<uint32_t> close_req_seq_{0U};

  std::atomic<bool> bus_error_latched_{false};
  std::atomic<bool> error_warning_{false};
  std::atomic<uint32_t> hw_rx_drops_{0U};
  std::atomic<uint32_t> ring_rx_drops_{0U};
  std::atomic<uint32_t> tx_drops_{0U};
  std::atomic<uint32_t> bus_errors_{0U};
  std::atomic<uint32_t> can_heartbeat_{0U};

  // Owned exclusively by service_hw() (can_task).
  uint32_t handled_open_seq_ = 0U;
  uint32_t handled_close_seq_ = 0U;
  bool has_stashed_tx_ = false;
  mucore::hal::CanFrame stashed_tx_{};
};

}  // namespace twai_bridge
