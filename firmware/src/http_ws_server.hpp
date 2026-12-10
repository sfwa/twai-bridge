// Zero-heap lwIP raw TCP HTTP/1.1 + WebSocket server on port 80:
//   - GET/HEAD / & /index.html : zero-copy flash streaming of dist/web_assets.h
//                                (Content-Encoding: gzip, ETag, 304 Not Modified)
//   - GET/HEAD /api/status     : bridge JSON status (no plaintext wifi_password)
//   - POST /api/config         : apply + persist BridgeConfig JSON patch
//   - GET /ws (Upgrade)        : RFC 6455 WebSocket carrying JSON status/control
//                                (opcode 0x1) + 0x2935 binary CAN envelopes (0x2)
//   - Origin allowlist         : https://twai-bridge.e76.ch or http://<ap_ip>
#pragma once

#include <cstddef>
#include <cstdint>

#include "http_ws_codec.hpp"
#include "lwip/tcp.h"

namespace twai_bridge {

class HttpWsServer {
 public:
  static constexpr size_t kMaxConns = 8U;
  // Cap per-WS-client queued bytes for live CAN broadcasts so a stalled client
  // never exhausts lwIP's global TCP segment pool (H12 / NET-5).
  static constexpr u16_t kWsMaxBufferedBytes = 5840U;
  // Coalesce multiple 24..32 B binary CAN WS frames into single TCP segments
  // (up to ~40 frames per 802.11 MPDU) so 600+ FPS buses use <5% Wi-Fi airtime.
  static constexpr size_t kWsBatchMaxBytes = 1400U;
  static constexpr uint64_t kWsBatchFlushUs = 16000ULL;  // 16 ms max latency (60 Hz UI)

  using FormatStatusFn = size_t (*)(char* out, size_t cap, void* ctx);
  using ApplyConfigFn = bool (*)(const char* json, size_t len, void* ctx);
  using CanEnvelopeFn = void (*)(const uint8_t* env, size_t len, int src_slot,
                                 void* ctx);

  struct Callbacks {
    FormatStatusFn format_status = nullptr;
    ApplyConfigFn apply_config = nullptr;
    CanEnvelopeFn on_can_envelope = nullptr;
    void* ctx = nullptr;
  };

  bool start(uint16_t port, const uint8_t ap_ip[4], const Callbacks& cb);
  void stop();

  void broadcast_ws_text(const char* json, size_t len, int exclude_slot = -1);
  void broadcast_ws_binary(const uint8_t* env, size_t len,
                           int exclude_slot = -1, uint64_t now_us = 0ULL);
  void flush_ws_batches(uint64_t now_us, bool force = false);

  size_t ws_client_count() const;
  uint32_t http_req_count() const { return http_req_count_; }
  uint32_t http_asset_bytes_tx() const { return http_asset_bytes_tx_; }
  uint32_t ws_rx_count() const { return ws_rx_count_; }
  uint32_t ws_tx_count() const { return ws_tx_count_; }

 private:
  enum class SlotMode : uint8_t {
    unused = 0,
    http_reading,
    http_sending_asset,
    http_closing,
    websocket,
  };

  struct ConnSlot {
    HttpWsServer* server = nullptr;
    int index = -1;
    struct tcp_pcb* pcb = nullptr;
    SlotMode mode = SlotMode::unused;
    uint8_t rx_buf[2048]{};
    size_t rx_len = 0U;
    size_t asset_offset = 0U;
    uint8_t idle_ticks = 0U;
    uint8_t ws_stall_ticks = 0U;
    bool ws_ping_sent = false;
    uint8_t ws_batch_buf[kWsBatchMaxBytes]{};
    uint16_t ws_batch_len = 0U;
    uint16_t ws_batch_frames = 0U;
    uint64_t ws_batch_first_us = 0ULL;
  };

  static err_t on_accept(void* arg, struct tcp_pcb* newpcb, err_t err);
  static err_t on_recv(void* arg, struct tcp_pcb* tpcb, struct pbuf* p,
                       err_t err);
  static err_t on_sent(void* arg, struct tcp_pcb* tpcb, u16_t len);
  static err_t on_poll(void* arg, struct tcp_pcb* tpcb);
  static void on_err(void* arg, err_t err);

  void close_slot(ConnSlot& slot, bool abort_conn = false);
  void handle_http_rx(ConnSlot& slot);
  void handle_ws_rx(ConnSlot& slot);
  void pump_asset_chunk(ConnSlot& slot);
  void send_http_response(ConnSlot& slot, const char* status_line,
                          const char* content_type, const char* body,
                          size_t body_len, const char* allow_origin = nullptr,
                          bool head_only = false);
  bool send_ws_frame(ConnSlot& slot, uint8_t opcode, const uint8_t* payload,
                     size_t len, bool is_live_stream = false);
  bool flush_ws_batch(ConnSlot& slot);

  struct tcp_pcb* listen_pcb_ = nullptr;
  uint8_t ap_ip_[4]{10, 65, 82, 1};
  Callbacks cb_{};
  ConnSlot slots_[kMaxConns]{};
  // Tracks whether `tcp_abort(pcb)` ran for the active lwIP callback PCB so
  // `on_recv` / `on_sent` / `on_poll` strictly return `ERR_ABRT` (NET-4).
  struct tcp_pcb* active_cb_pcb_ = nullptr;
  bool active_cb_aborted_ = false;
  uint32_t http_req_count_ = 0U;
  uint32_t http_asset_bytes_tx_ = 0U;
  uint32_t ws_rx_count_ = 0U;
  uint32_t ws_tx_count_ = 0U;
  char json_scratch_[3584]{};
  uint8_t ws_tx_scratch_[3648]{};
};

}  // namespace twai_bridge
