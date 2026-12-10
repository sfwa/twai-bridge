// Portable zero-heap HTTP/1.1 request parser and RFC 6455 WebSocket handshake
// & frame codec (independent of lwIP so it can be thoroughly host-tested).
#pragma once

#include <cstddef>
#include <cstdint>

namespace twai_bridge::http_ws {

enum class HttpMethod : uint8_t {
  unknown = 0,
  get,
  head,
  post,
  options,
};

struct HttpRequest {
  static constexpr size_t kMaxContentLength = 4096U;

  HttpMethod method = HttpMethod::unknown;
  char path[64]{};
  char if_none_match[48]{};
  char ws_key[64]{};
  char origin[96]{};
  bool is_ws_upgrade = false;
  bool has_content_length = false;
  size_t content_length = 0U;
  size_t header_end_offset = 0U;  // byte offset right after "\r\n\r\n"
};

enum class ParseStatus : uint8_t {
  incomplete = 0,
  complete,
  invalid,
};

// Parse HTTP/1.1 request headers in `buf[0..len)`.
ParseStatus parse_http_request(const char* buf, size_t len, HttpRequest& out);

// Check whether a browser `Origin` header matches an allowed origin for this
// bridge: `https://twai-bridge.e76.ch` (optional `:443`) or the bridge's local
// IPv4 (`http://<ap_ip>` with optional `:80`).
bool is_allowed_origin(const char* origin, const uint8_t ap_ip[4]);

// Compute RFC 6455 Sec-WebSocket-Accept from client's Sec-WebSocket-Key using
// SHA-1 + Base64. Writes 28-char Base64 + NUL into `out_accept`.
bool compute_ws_accept(const char* ws_key, char* out_accept, size_t cap);

// Encode a server->client (unmasked) WebSocket frame (opcode 0x1 text, 0x2 bin,
// 0x8 close, 0x9 ping, 0xA pong). Returns total bytes written, or 0 on overflow.
size_t encode_ws_frame(uint8_t opcode, const uint8_t* payload,
                       size_t payload_len, uint8_t* out, size_t out_cap);

struct WsFrameView {
  bool fin = true;
  uint8_t opcode = 0U;
  size_t payload_offset = 0U;
  size_t payload_len = 0U;
  size_t consumed = 0U;
};

// Parse and unmask one incoming client->server WebSocket frame in-place inside
// `buf[0..len)`. Enforces RFC 6455 client masking, zero RSV bits, valid opcodes,
// and unfragmented control frames <= 125 bytes.
ParseStatus decode_ws_frame_inplace(uint8_t* buf, size_t len,
                                    size_t max_payload, WsFrameView& out);

}  // namespace twai_bridge::http_ws
