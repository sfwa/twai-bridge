#include "http_ws_server.hpp"

#include <cstdio>
#include <cstring>

#include "web_assets.h"

namespace twai_bridge {

bool HttpWsServer::start(uint16_t port, const uint8_t ap_ip[4],
                         const Callbacks& cb) {
  stop();
  cb_ = cb;
  if (ap_ip != nullptr) {
    std::memcpy(ap_ip_, ap_ip, 4U);
  }
  for (size_t i = 0; i < kMaxConns; i++) {
    slots_[i] = ConnSlot{};
    slots_[i].server = this;
    slots_[i].index = static_cast<int>(i);
  }

  struct tcp_pcb* pcb = tcp_new_ip_type(IPADDR_TYPE_V4);
  if (pcb == nullptr) return false;
  if (tcp_bind(pcb, IP_ADDR_ANY, port) != ERR_OK) {
    tcp_close(pcb);
    return false;
  }
  struct tcp_pcb* lpcb = tcp_listen_with_backlog(pcb, 8U);
  if (lpcb == nullptr) {
    tcp_close(pcb);
    return false;
  }
  listen_pcb_ = lpcb;
  tcp_arg(listen_pcb_, this);
  tcp_accept(listen_pcb_, on_accept);
  return true;
}

void HttpWsServer::stop() {
  for (auto& s : slots_) {
    if (s.pcb != nullptr) {
      close_slot(s, true);
    }
  }
  if (listen_pcb_ != nullptr) {
    tcp_arg(listen_pcb_, nullptr);
    tcp_close(listen_pcb_);
    listen_pcb_ = nullptr;
  }
}

size_t HttpWsServer::ws_client_count() const {
  size_t n = 0U;
  for (const auto& s : slots_) {
    if (s.mode == SlotMode::websocket && s.pcb != nullptr) n++;
  }
  return n;
}

void HttpWsServer::close_slot(ConnSlot& slot, bool abort_conn) {
  struct tcp_pcb* pcb = slot.pcb;
  if (pcb == nullptr) {
    slot.mode = SlotMode::unused;
    slot.rx_len = 0U;
    slot.asset_offset = 0U;
    slot.idle_ticks = 0U;
    slot.ws_stall_ticks = 0U;
    slot.ws_ping_sent = false;
    slot.ws_batch_len = 0U;
    slot.ws_batch_frames = 0U;
    slot.ws_batch_first_us = 0ULL;
    return;
  }

  if (abort_conn) {
    slot.pcb = nullptr;
    slot.mode = SlotMode::unused;
    slot.rx_len = 0U;
    slot.asset_offset = 0U;
    slot.idle_ticks = 0U;
    slot.ws_stall_ticks = 0U;
    slot.ws_ping_sent = false;
    slot.ws_batch_len = 0U;
    slot.ws_batch_frames = 0U;
    slot.ws_batch_first_us = 0ULL;
    tcp_arg(pcb, nullptr);
    tcp_recv(pcb, nullptr);
    tcp_sent(pcb, nullptr);
    tcp_poll(pcb, nullptr, 0U);
    tcp_err(pcb, nullptr);
    if (pcb == active_cb_pcb_) {
      active_cb_aborted_ = true;
    }
    tcp_abort(pcb);
    return;
  }

  // Graceful FIN close: if tcp_close() hits transient ERR_MEM, keep the slot
  // in http_closing so on_poll() retries tcp_close() instead of sending RST.
  tcp_arg(pcb, nullptr);
  tcp_recv(pcb, nullptr);
  tcp_sent(pcb, nullptr);
  tcp_poll(pcb, nullptr, 0U);
  tcp_err(pcb, nullptr);
  if (tcp_close(pcb) != ERR_OK) {
    tcp_arg(pcb, &slot);
    tcp_recv(pcb, on_recv);
    tcp_sent(pcb, on_sent);
    tcp_poll(pcb, on_poll, 1U);
    tcp_err(pcb, on_err);
    slot.mode = SlotMode::http_closing;
    return;
  }

  slot.pcb = nullptr;
  slot.mode = SlotMode::unused;
  slot.rx_len = 0U;
  slot.asset_offset = 0U;
  slot.idle_ticks = 0U;
  slot.ws_stall_ticks = 0U;
  slot.ws_ping_sent = false;
  slot.ws_batch_len = 0U;
  slot.ws_batch_frames = 0U;
  slot.ws_batch_first_us = 0ULL;
}

err_t HttpWsServer::on_accept(void* arg, struct tcp_pcb* newpcb, err_t err) {
  auto* self = static_cast<HttpWsServer*>(arg);
  if (self == nullptr || newpcb == nullptr || err != ERR_OK) {
    return ERR_VAL;
  }

  ConnSlot* free_slot = nullptr;
  for (auto& s : self->slots_) {
    if (s.mode == SlotMode::unused && s.pcb == nullptr) {
      free_slot = &s;
      break;
    }
  }
  // If all slots are busy (e.g. rapid browser reloads + speculative HTTP
  // preconnects), reclaim the least-valuable / stalest slot instead of
  // RST-ing the incoming connection.
  if (free_slot == nullptr) {
    auto pick_oldest = [&](auto pred) -> ConnSlot* {
      ConnSlot* best = nullptr;
      for (auto& s : self->slots_) {
        if (s.pcb != nullptr && pred(s)) {
          if (best == nullptr || s.idle_ticks > best->idle_ticks ||
              s.ws_stall_ticks > best->ws_stall_ticks) {
            best = &s;
          }
        }
      }
      return best;
    };
    ConnSlot* victim =
        pick_oldest([](const ConnSlot& s) { return s.mode == SlotMode::http_closing; });
    if (victim == nullptr) {
      victim = pick_oldest([](const ConnSlot& s) {
        return s.mode == SlotMode::http_reading && s.rx_len == 0U;
      });
    }
    if (victim == nullptr) {
      victim = pick_oldest([](const ConnSlot& s) {
        return s.mode == SlotMode::http_reading;
      });
    }
    if (victim == nullptr) {
      victim = pick_oldest([](const ConnSlot& s) {
        return s.mode == SlotMode::websocket &&
               (s.ws_stall_ticks > 0U || s.ws_ping_sent);
      });
    }
    if (victim == nullptr) {
      // Allow a reloading browser on the same IP to replace its own oldest WS.
      victim = pick_oldest([&](const ConnSlot& s) {
        return s.mode == SlotMode::websocket &&
               ip_addr_cmp(&s.pcb->remote_ip, &newpcb->remote_ip);
      });
    }
    if (victim != nullptr) {
      self->close_slot(*victim, true);
      free_slot = victim;
    }
  }
  if (free_slot == nullptr) {
    tcp_abort(newpcb);
    return ERR_ABRT;
  }

  free_slot->pcb = newpcb;
  free_slot->mode = SlotMode::http_reading;
  free_slot->rx_len = 0U;
  free_slot->asset_offset = 0U;
  free_slot->idle_ticks = 0U;
  free_slot->ws_stall_ticks = 0U;
  free_slot->ws_ping_sent = false;
  free_slot->ws_batch_len = 0U;
  free_slot->ws_batch_frames = 0U;
  free_slot->ws_batch_first_us = 0ULL;

  tcp_arg(newpcb, free_slot);
  tcp_recv(newpcb, on_recv);
  tcp_sent(newpcb, on_sent);
  tcp_poll(newpcb, on_poll, 1U);  // ~500 ms poll interval
  tcp_err(newpcb, on_err);
  return ERR_OK;
}

void HttpWsServer::on_err(void* arg, err_t) {
  auto* slot = static_cast<ConnSlot*>(arg);
  if (slot == nullptr) return;
  // lwIP already freed pcb before invoking tcp_err.
  slot->pcb = nullptr;
  slot->mode = SlotMode::unused;
  slot->rx_len = 0U;
  slot->asset_offset = 0U;
  slot->idle_ticks = 0U;
  slot->ws_stall_ticks = 0U;
  slot->ws_ping_sent = false;
  slot->ws_batch_len = 0U;
  slot->ws_batch_frames = 0U;
  slot->ws_batch_first_us = 0ULL;
}

err_t HttpWsServer::on_poll(void* arg, struct tcp_pcb* tpcb) {
  auto* slot = static_cast<ConnSlot*>(arg);
  if (slot == nullptr || slot->server == nullptr || slot->pcb == nullptr) {
    return ERR_OK;
  }
  HttpWsServer* srv = slot->server;
  srv->active_cb_pcb_ = tpcb;
  srv->active_cb_aborted_ = false;

  if (slot->mode == SlotMode::http_sending_asset) {
    srv->pump_asset_chunk(*slot);
    if (!srv->active_cb_aborted_ && slot->pcb != nullptr) {
      slot->idle_ticks++;
      if (slot->idle_ticks >= 120U) {
        srv->close_slot(*slot, true);
      }
    }
  } else if (slot->mode == SlotMode::http_closing) {
    if (slot->pcb->unacked == nullptr && slot->pcb->unsent == nullptr) {
      srv->close_slot(*slot, false);
    } else {
      if (slot->pcb->unsent != nullptr) {
        (void)tcp_output(slot->pcb);
      }
      slot->idle_ticks++;
      if (slot->idle_ticks >= 6U) {
        srv->close_slot(*slot, true);
      }
    }
  } else if (slot->mode == SlotMode::websocket) {
    // H12 / NET-5 & NET-7: detect stalled readers (queued data making zero ACK
    // progress for ~8 s) and probe idle peers with Ping at 6 s, closing at 10 s.
    if (slot->pcb->unacked != nullptr || slot->pcb->unsent != nullptr) {
      slot->ws_stall_ticks++;
      if (slot->ws_stall_ticks >= 16U) {
        srv->close_slot(*slot, true);
      }
    } else {
      slot->ws_stall_ticks = 0U;
    }
    if (!srv->active_cb_aborted_ && slot->pcb != nullptr) {
      slot->idle_ticks++;
      if (slot->idle_ticks == 12U && !slot->ws_ping_sent) {
        slot->ws_ping_sent = true;
        (void)srv->send_ws_frame(*slot, 0x09U, nullptr, 0U, false);
      } else if (slot->idle_ticks >= 20U) {
        srv->close_slot(*slot, true);
      }
    }
  } else {
    slot->idle_ticks++;
    if (slot->idle_ticks >= 6U) {
      srv->close_slot(*slot, false);
    }
  }

  const bool aborted = srv->active_cb_aborted_;
  srv->active_cb_pcb_ = nullptr;
  srv->active_cb_aborted_ = false;
  return aborted ? ERR_ABRT : ERR_OK;
}

err_t HttpWsServer::on_sent(void* arg, struct tcp_pcb* tpcb, u16_t) {
  auto* slot = static_cast<ConnSlot*>(arg);
  if (slot == nullptr || slot->server == nullptr) return ERR_OK;
  HttpWsServer* srv = slot->server;
  srv->active_cb_pcb_ = tpcb;
  srv->active_cb_aborted_ = false;

  if (!slot->ws_ping_sent) {
    slot->idle_ticks = 0U;
  }
  slot->ws_stall_ticks = 0U;
  if (slot->mode == SlotMode::http_sending_asset) {
    srv->pump_asset_chunk(*slot);
  } else if (slot->mode == SlotMode::http_closing) {
    if (slot->pcb != nullptr && slot->pcb->unacked == nullptr &&
        slot->pcb->unsent == nullptr) {
      srv->close_slot(*slot, false);
    }
  } else if (slot->mode == SlotMode::websocket && slot->ws_batch_len >= 1024U) {
    (void)srv->flush_ws_batch(*slot);
  }

  const bool aborted = srv->active_cb_aborted_;
  srv->active_cb_pcb_ = nullptr;
  srv->active_cb_aborted_ = false;
  return aborted ? ERR_ABRT : ERR_OK;
}

err_t HttpWsServer::on_recv(void* arg, struct tcp_pcb* tpcb, struct pbuf* p,
                            err_t err) {
  auto* slot = static_cast<ConnSlot*>(arg);
  if (slot == nullptr || slot->server == nullptr) {
    if (p != nullptr) pbuf_free(p);
    return ERR_OK;
  }
  HttpWsServer* srv = slot->server;
  srv->active_cb_pcb_ = tpcb;
  srv->active_cb_aborted_ = false;

  if (err != ERR_OK) {
    if (p != nullptr) pbuf_free(p);
    srv->close_slot(*slot, true);
    srv->active_cb_pcb_ = nullptr;
    srv->active_cb_aborted_ = false;
    return ERR_ABRT;
  }
  if (p == nullptr) {
    // Peer sent TCP FIN (half-close). If we are still streaming an HTTP
    // response, allow the remaining asset/response bytes to drain cleanly.
    if (slot->mode == SlotMode::http_sending_asset ||
        slot->mode == SlotMode::http_closing) {
      srv->active_cb_pcb_ = nullptr;
      return ERR_OK;
    }
    srv->close_slot(*slot, false);
    const bool aborted = srv->active_cb_aborted_;
    srv->active_cb_pcb_ = nullptr;
    srv->active_cb_aborted_ = false;
    return aborted ? ERR_ABRT : ERR_OK;
  }

  slot->idle_ticks = 0U;
  slot->ws_ping_sent = false;
  const size_t space = sizeof(slot->rx_buf) - slot->rx_len;
  // NET-6: never silently discard excess bytes from an incoming segment and
  // call tcp_recved() on truncated HTTP/WS framing — abort cleanly instead.
  if (p->tot_len > space) {
    pbuf_free(p);
    srv->close_slot(*slot, true);
    srv->active_cb_pcb_ = nullptr;
    srv->active_cb_aborted_ = false;
    return ERR_ABRT;
  }

  if (p->tot_len > 0U) {
    pbuf_copy_partial(p, slot->rx_buf + slot->rx_len, p->tot_len, 0U);
    slot->rx_len += p->tot_len;
  }
  tcp_recved(tpcb, p->tot_len);
  pbuf_free(p);

  if (slot->mode == SlotMode::http_reading) {
    srv->handle_http_rx(*slot);
  } else if (slot->mode == SlotMode::websocket) {
    srv->handle_ws_rx(*slot);
  }

  const bool aborted = srv->active_cb_aborted_;
  srv->active_cb_pcb_ = nullptr;
  srv->active_cb_aborted_ = false;
  return aborted ? ERR_ABRT : ERR_OK;
}

void HttpWsServer::send_http_response(ConnSlot& slot, const char* status_line,
                                      const char* content_type,
                                      const char* body, size_t body_len,
                                      const char* allow_origin,
                                      bool head_only) {
  if (slot.pcb == nullptr) return;
  char cors[192]{};
  if (allow_origin != nullptr && allow_origin[0] != '\0') {
    std::snprintf(
        cors, sizeof(cors),
        "Access-Control-Allow-Origin: %s\r\n"
        "Vary: Origin\r\n"
        "Access-Control-Allow-Methods: GET, HEAD, POST, OPTIONS\r\n"
        "Access-Control-Allow-Headers: Content-Type\r\n",
        allow_origin);
  }

  char hdr[416];
  const int hlen = std::snprintf(
      hdr, sizeof(hdr),
      "HTTP/1.1 %s\r\n"
      "Content-Type: %s\r\n"
      "%s"
      "Content-Length: %lu\r\n"
      "Connection: close\r\n\r\n",
      status_line, content_type, cors, static_cast<unsigned long>(body_len));
  if (hlen <= 0 || static_cast<size_t>(hlen) >= sizeof(hdr)) {
    close_slot(slot, true);
    return;
  }
  if (tcp_write(slot.pcb, hdr, static_cast<u16_t>(hlen), TCP_WRITE_FLAG_COPY) !=
      ERR_OK) {
    close_slot(slot, true);
    return;
  }
  if (!head_only && body != nullptr && body_len > 0U) {
    if (tcp_write(slot.pcb, body, static_cast<u16_t>(body_len),
                  TCP_WRITE_FLAG_COPY) != ERR_OK) {
      close_slot(slot, true);
      return;
    }
  }
  slot.mode = SlotMode::http_closing;
  (void)tcp_output(slot.pcb);
}

void HttpWsServer::pump_asset_chunk(ConnSlot& slot) {
  if (slot.pcb == nullptr) return;
  const u16_t seg_cap = slot.pcb->mss > 0U ? slot.pcb->mss : 536U;
  while (slot.asset_offset < twai_web_index_html_gz_len) {
    const u16_t avail = tcp_sndbuf(slot.pcb);
    if (avail == 0U) break;
    // Zero-copy tcp_write(..., 0U) allocates 2 pbufs (header RAM + data ROM)
    // per segment; write at most one MSS per call so a large sndbuf never
    // fails atomically with ERR_MEM against TCP_SND_QUEUELEN / MEMP_NUM_PBUF.
    if (tcp_sndqueuelen(slot.pcb) + 2U > TCP_SND_QUEUELEN) break;
    const size_t rem = twai_web_index_html_gz_len - slot.asset_offset;
    u16_t chunk = avail < seg_cap ? avail : seg_cap;
    if (rem < chunk) chunk = static_cast<u16_t>(rem);
    const err_t err = tcp_write(slot.pcb,
                                twai_web_index_html_gz + slot.asset_offset,
                                chunk, 0U);
    if (err == ERR_MEM) break;
    if (err != ERR_OK) {
      close_slot(slot, true);
      return;
    }
    slot.asset_offset += chunk;
    http_asset_bytes_tx_ += chunk;
  }
  (void)tcp_output(slot.pcb);
  if (slot.asset_offset >= twai_web_index_html_gz_len) {
    slot.mode = SlotMode::http_closing;
  }
}

bool HttpWsServer::flush_ws_batch(ConnSlot& slot) {
  if (slot.pcb == nullptr || slot.mode != SlotMode::websocket) return false;
  if (slot.ws_batch_len == 0U) return true;

  const u16_t sndbuf = tcp_sndbuf(slot.pcb);
  if (sndbuf < slot.ws_batch_len) return false;
  const u16_t used = (TCP_SND_BUF > sndbuf)
                         ? static_cast<u16_t>(TCP_SND_BUF - sndbuf)
                         : 0U;
  if (static_cast<size_t>(used) + slot.ws_batch_len > kWsMaxBufferedBytes) {
    return false;
  }
  if (tcp_sndqueuelen(slot.pcb) + 2U > ((TCP_SND_QUEUELEN * 3U) / 4U)) {
    return false;
  }

  if (tcp_write(slot.pcb, slot.ws_batch_buf, slot.ws_batch_len,
                TCP_WRITE_FLAG_COPY) != ERR_OK) {
    return false;
  }
  (void)tcp_output(slot.pcb);
  ws_tx_count_ += slot.ws_batch_frames;
  slot.ws_batch_len = 0U;
  slot.ws_batch_frames = 0U;
  slot.ws_batch_first_us = 0ULL;
  return true;
}

bool HttpWsServer::send_ws_frame(ConnSlot& slot, uint8_t opcode,
                                 const uint8_t* payload, size_t len,
                                 bool is_live_stream) {
  if (slot.pcb == nullptr || slot.mode != SlotMode::websocket) return false;
  // Preserve wire frame order by flushing any queued coalesced binary frames
  // ahead of control / JSON / Close frames.
  if (!is_live_stream && slot.ws_batch_len > 0U) {
    (void)flush_ws_batch(slot);
  }
  const size_t flen = http_ws::encode_ws_frame(
      opcode, payload, len, ws_tx_scratch_, sizeof(ws_tx_scratch_));
  if (flen == 0U) return false;

  const u16_t sndbuf = tcp_sndbuf(slot.pcb);
  if (sndbuf < flen) return false;

  // H12: cap buffered bytes & segment queue depth for live CAN broadcasts so a
  // slow/stalled WebSocket peer cannot starve HTTP or healthy WS connections.
  if (is_live_stream) {
    const u16_t used = (TCP_SND_BUF > sndbuf)
                           ? static_cast<u16_t>(TCP_SND_BUF - sndbuf)
                           : 0U;
    if (static_cast<size_t>(used) + flen > kWsMaxBufferedBytes) return false;
    if (tcp_sndqueuelen(slot.pcb) + 2U > ((TCP_SND_QUEUELEN * 3U) / 4U)) {
      return false;
    }
  }

  if (tcp_write(slot.pcb, ws_tx_scratch_, static_cast<u16_t>(flen),
                TCP_WRITE_FLAG_COPY) != ERR_OK) {
    return false;
  }
  (void)tcp_output(slot.pcb);
  ws_tx_count_++;
  return true;
}

void HttpWsServer::handle_http_rx(ConnSlot& slot) {
  http_ws::HttpRequest req{};
  const auto st = http_ws::parse_http_request(
      reinterpret_cast<const char*>(slot.rx_buf), slot.rx_len, req);
  if (st == http_ws::ParseStatus::incomplete) return;
  http_req_count_++;
  if (st == http_ws::ParseStatus::invalid) {
    send_http_response(slot, "400 Bad Request", "text/plain", "Bad Request",
                       11U);
    return;
  }

  // C2 / NET-9: validate `Origin` whenever present. Only
  // `https://twai-bridge.e76.ch` and this bridge's local IP are allowed.
  const bool has_origin = (req.origin[0] != '\0');
  const bool origin_ok =
      !has_origin || http_ws::is_allowed_origin(req.origin, ap_ip_);
  const char* cors_origin = (has_origin && origin_ok) ? req.origin : nullptr;

  if (!origin_ok) {
    send_http_response(slot, "403 Forbidden", "text/plain", "Forbidden Origin",
                       16U);
    return;
  }

  // CORS preflight / favicon quick reply
  if (req.method == http_ws::HttpMethod::options ||
      ((req.method == http_ws::HttpMethod::get ||
        req.method == http_ws::HttpMethod::head) &&
       std::strcmp(req.path, "/favicon.ico") == 0)) {
    send_http_response(slot, "204 No Content", "text/plain", nullptr, 0U,
                       cors_origin);
    return;
  }

  // WebSocket upgrade on /ws
  if (req.method == http_ws::HttpMethod::get &&
      std::strcmp(req.path, "/ws") == 0 && req.is_ws_upgrade) {
    char accept[32]{};
    if (!http_ws::compute_ws_accept(req.ws_key, accept, sizeof(accept))) {
      send_http_response(slot, "400 Bad Request", "text/plain",
                         "Bad WebSocket Key", 17U, cors_origin);
      return;
    }
    char resp[192];
    const int rlen = std::snprintf(
        resp, sizeof(resp),
        "HTTP/1.1 101 Switching Protocols\r\n"
        "Upgrade: websocket\r\n"
        "Connection: Upgrade\r\n"
        "Sec-WebSocket-Accept: %s\r\n\r\n",
        accept);
    if (rlen <= 0 ||
        tcp_write(slot.pcb, resp, static_cast<u16_t>(rlen),
                  TCP_WRITE_FLAG_COPY) != ERR_OK) {
      close_slot(slot, true);
      return;
    }
    (void)tcp_output(slot.pcb);

    // Shift any pipelined WS bytes after HTTP header.
    const size_t extra = slot.rx_len - req.header_end_offset;
    if (extra > 0U) {
      std::memmove(slot.rx_buf, slot.rx_buf + req.header_end_offset, extra);
    }
    slot.rx_len = extra;
    slot.mode = SlotMode::websocket;
    slot.idle_ticks = 0U;
    slot.ws_stall_ticks = 0U;
    slot.ws_ping_sent = false;
    slot.ws_batch_len = 0U;
    slot.ws_batch_frames = 0U;
    slot.ws_batch_first_us = 0ULL;
    // We coalesce binary CAN WS frames explicitly in ws_batch_buf; disabling
    // Nagle avoids 40-200 ms Nagle/Delayed-ACK stalls over Wi-Fi.
    tcp_nagle_disable(slot.pcb);

    // Immediately push current status JSON (never containing wifi_password).
    if (cb_.format_status != nullptr) {
      const size_t jlen =
          cb_.format_status(json_scratch_, sizeof(json_scratch_), cb_.ctx);
      if (jlen > 0U) {
        (void)send_ws_frame(
            slot, 0x01U, reinterpret_cast<const uint8_t*>(json_scratch_), jlen);
      }
    }
    if (slot.rx_len > 0U) {
      handle_ws_rx(slot);
    }
    return;
  }

  // Static pre-compressed Web GUI from XIP flash (GET/HEAD / or /index.html)
  if ((req.method == http_ws::HttpMethod::get ||
       req.method == http_ws::HttpMethod::head) &&
      (std::strcmp(req.path, "/") == 0 ||
       std::strcmp(req.path, "/index.html") == 0)) {
    const bool head_only = (req.method == http_ws::HttpMethod::head);
    if (req.if_none_match[0] != '\0' &&
        std::strstr(req.if_none_match, TWAI_WEB_INDEX_ETAG) != nullptr) {
      char hdr[192];
      const int hlen = std::snprintf(
          hdr, sizeof(hdr),
          "HTTP/1.1 304 Not Modified\r\n"
          "ETag: %s\r\n"
          "Cache-Control: no-cache\r\n"
          "Connection: close\r\n\r\n",
          TWAI_WEB_INDEX_ETAG);
      if (hlen > 0 &&
          tcp_write(slot.pcb, hdr, static_cast<u16_t>(hlen),
                    TCP_WRITE_FLAG_COPY) == ERR_OK) {
        slot.mode = SlotMode::http_closing;
        (void)tcp_output(slot.pcb);
      } else {
        close_slot(slot, true);
      }
      return;
    }

    char hdr[288];
    const int hlen = std::snprintf(
        hdr, sizeof(hdr),
        "HTTP/1.1 200 OK\r\n"
        "Content-Type: text/html; charset=utf-8\r\n"
        "Content-Encoding: gzip\r\n"
        "ETag: %s\r\n"
        "Cache-Control: no-cache\r\n"
        "Content-Length: %lu\r\n"
        "Connection: close\r\n\r\n",
        TWAI_WEB_INDEX_ETAG,
        static_cast<unsigned long>(twai_web_index_html_gz_len));
    if (hlen <= 0 ||
        tcp_write(slot.pcb, hdr, static_cast<u16_t>(hlen),
                  TCP_WRITE_FLAG_COPY) != ERR_OK) {
      close_slot(slot, true);
      return;
    }
    if (head_only) {
      slot.mode = SlotMode::http_closing;
      (void)tcp_output(slot.pcb);
      return;
    }
    slot.asset_offset = 0U;
    slot.mode = SlotMode::http_sending_asset;
    pump_asset_chunk(slot);
    return;
  }

  // REST status endpoint
  if ((req.method == http_ws::HttpMethod::get ||
       req.method == http_ws::HttpMethod::head) &&
      std::strcmp(req.path, "/api/status") == 0) {
    size_t jlen = 0U;
    if (cb_.format_status != nullptr) {
      jlen = cb_.format_status(json_scratch_, sizeof(json_scratch_), cb_.ctx);
    }
    send_http_response(slot, "200 OK", "application/json", json_scratch_, jlen,
                       cors_origin, req.method == http_ws::HttpMethod::head);
    return;
  }

  // REST config endpoint
  if (req.method == http_ws::HttpMethod::post &&
      std::strcmp(req.path, "/api/config") == 0) {
    // H2: overflow-safe subtraction check (never header_end + content_length).
    if (req.header_end_offset > sizeof(slot.rx_buf) ||
        req.content_length > sizeof(slot.rx_buf) - req.header_end_offset) {
      send_http_response(slot, "413 Payload Too Large", "text/plain",
                         "Payload Too Large", 17U, cors_origin);
      return;
    }
    if (slot.rx_len - req.header_end_offset < req.content_length) {
      return;  // Wait for remaining POST body bytes.
    }
    const char* body =
        reinterpret_cast<const char*>(slot.rx_buf + req.header_end_offset);
    bool ok = true;
    if (cb_.apply_config != nullptr) {
      ok = cb_.apply_config(body, req.content_length, cb_.ctx);
    }
    if (!ok) {
      send_http_response(slot, "400 Bad Request", "application/json",
                         "{\"error\":\"invalid config\"}", 26U, cors_origin);
      return;
    }
    size_t jlen = 0U;
    if (cb_.format_status != nullptr) {
      jlen = cb_.format_status(json_scratch_, sizeof(json_scratch_), cb_.ctx);
    }
    send_http_response(slot, "200 OK", "application/json", json_scratch_, jlen,
                       cors_origin);
    return;
  }

  send_http_response(slot, "404 Not Found", "text/plain", "Not Found", 9U,
                     cors_origin);
}

void HttpWsServer::handle_ws_rx(ConnSlot& slot) {
  while (slot.mode == SlotMode::websocket && slot.rx_len >= 2U) {
    http_ws::WsFrameView fv{};
    const auto st = http_ws::decode_ws_frame_inplace(
        slot.rx_buf, slot.rx_len, sizeof(slot.rx_buf) - 16U, fv);
    if (st == http_ws::ParseStatus::incomplete) break;
    if (st == http_ws::ParseStatus::invalid) {
      // RFC 6455 protocol error close (1002)
      static constexpr uint8_t kCloseProtoErr[2] = {0x03U, 0xEAU};
      (void)send_ws_frame(slot, 0x08U, kCloseProtoErr, sizeof(kCloseProtoErr));
      close_slot(slot, false);
      return;
    }

    const uint8_t* payload = slot.rx_buf + fv.payload_offset;
    const size_t plen = fv.payload_len;
    ws_rx_count_++;

    if (fv.opcode == 0x08U) {  // Close
      (void)send_ws_frame(slot, 0x08U, nullptr, 0U);
      close_slot(slot, false);
      return;
    }
    if (fv.opcode == 0x09U) {  // Ping -> Pong
      (void)send_ws_frame(slot, 0x0AU, payload, plen);
    } else if (fv.opcode == 0x0AU) {  // Pong
      slot.ws_ping_sent = false;
    } else if (fv.opcode == 0x01U) {  // Text JSON control
      const char* txt = reinterpret_cast<const char*>(payload);
      auto has_token = [](const char* s, size_t n, const char* tok) -> bool {
        const size_t tlen = std::strlen(tok);
        if (tlen == 0U || tlen > n) return false;
        for (size_t i = 0; i + tlen <= n; i++) {
          if (std::memcmp(s + i, tok, tlen) == 0) return true;
        }
        return false;
      };
      if (has_token(txt, plen, "\"get_status\"")) {
        if (cb_.format_status != nullptr) {
          const size_t jlen =
              cb_.format_status(json_scratch_, sizeof(json_scratch_), cb_.ctx);
          if (jlen > 0U) {
            (void)send_ws_frame(
                slot, 0x01U, reinterpret_cast<const uint8_t*>(json_scratch_),
                jlen);
          }
        }
      } else if (cb_.apply_config != nullptr) {
        if (!cb_.apply_config(txt, plen, cb_.ctx)) {
          static constexpr char kErr[] =
              "{\"type\":\"error\",\"error\":\"invalid config\"}";
          (void)send_ws_frame(slot, 0x01U,
                              reinterpret_cast<const uint8_t*>(kErr),
                              sizeof(kErr) - 1U);
        }
      }
    } else if (fv.opcode == 0x02U) {  // Binary 0x2935 CAN envelope
      if (cb_.on_can_envelope != nullptr) {
        cb_.on_can_envelope(payload, plen, slot.index, cb_.ctx);
      }
    }

    const size_t rem = slot.rx_len - fv.consumed;
    if (rem > 0U) {
      std::memmove(slot.rx_buf, slot.rx_buf + fv.consumed, rem);
    }
    slot.rx_len = rem;
  }
}

void HttpWsServer::broadcast_ws_text(const char* json, size_t len,
                                     int exclude_slot) {
  if (json == nullptr || len == 0U) return;
  for (auto& s : slots_) {
    if (s.mode == SlotMode::websocket && s.pcb != nullptr &&
        s.index != exclude_slot) {
      (void)send_ws_frame(s, 0x01U, reinterpret_cast<const uint8_t*>(json), len,
                          false);
    }
  }
}

void HttpWsServer::broadcast_ws_binary(const uint8_t* env, size_t len,
                                       int exclude_slot, uint64_t now_us) {
  if (env == nullptr || len == 0U) return;
  const size_t flen = http_ws::encode_ws_frame(
      0x02U, env, len, ws_tx_scratch_, sizeof(ws_tx_scratch_));
  if (flen == 0U || flen > kWsBatchMaxBytes) return;

  for (auto& s : slots_) {
    if (s.mode != SlotMode::websocket || s.pcb == nullptr ||
        s.index == exclude_slot) {
      continue;
    }
    // If adding this frame would overflow the batch buffer, flush first.
    if (static_cast<size_t>(s.ws_batch_len) + flen > kWsBatchMaxBytes) {
      if (!flush_ws_batch(s)) {
        // TCP send window / queue cap temporarily full on this client:
        // drop this live frame rather than blocking other clients or HTTP.
        continue;
      }
    }
    if (s.ws_batch_len == 0U) {
      s.ws_batch_first_us = now_us;
    }
    std::memcpy(s.ws_batch_buf + s.ws_batch_len, ws_tx_scratch_, flen);
    s.ws_batch_len = static_cast<uint16_t>(s.ws_batch_len + flen);
    s.ws_batch_frames++;

    // Flush immediately once near a full TCP MSS (~40 CAN frames in 1 MPDU).
    if (s.ws_batch_len >= 1200U) {
      (void)flush_ws_batch(s);
    }
  }
}

void HttpWsServer::flush_ws_batches(uint64_t now_us, bool force) {
  for (auto& s : slots_) {
    if (s.mode != SlotMode::websocket || s.pcb == nullptr ||
        s.ws_batch_len == 0U) {
      continue;
    }
    if (force || s.ws_batch_len >= 1024U || s.ws_batch_first_us == 0ULL ||
        now_us < s.ws_batch_first_us ||
        (now_us - s.ws_batch_first_us) >= kWsBatchFlushUs) {
      (void)flush_ws_batch(s);
    }
  }
}

}  // namespace twai_bridge
