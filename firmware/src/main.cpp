// SFWA TWAI-Bridge ESP32-C3 Firmware
//
// Bare-metal RV32IMC DroneCAN / Wi-Fi SoftAP / USB WebSerial bridge built on
// thiemar/mucore + lwIP 2.2.0 (NO_SYS=1) + sfwa-dronecan:
//   - Wi-Fi WPA2-PSK SoftAP ("twai-bridge XXXXXX" with a hardware-TRNG random
//     passphrase generated on first boot and revealed only over USB Serial)
//   - DHCP server leasing 10.65.82.128..192 (AP IP 10.65.82.1/24)
//   - HTTP/WebSocket server on 10.65.82.1:80 streaming pre-compressed Web GUI
//     directly from XIP flash (dist/web_assets.h) with Origin enforcement
//   - DroneCAN Chapter 4.2 UDP multicast bridge on 239.65.82.0:57732
//   - COBS-framed WebSerial bridge on USB Serial/JTAG (same protocol as /ws)
//   - Native DroneCAN NodeStatus, GetNodeInfo, runtime-selectable Static /
//     Allocator / Dynamic Client, and passive TWAI autobaud
//
// Concurrency model (C1):
//   - `can_task` owns ONLY `g_can` + `g_can_queue.service_hw()`.
//   - `net_and_serial_task` owns `g_net`, `g_wifi_ap`, `g_serial`, `g_dc_node`,
//     `g_cfg`, `g_stats`, and `g_status_buf` exclusively.
#include <cstdint>
#include <cstring>

#include "board_config.hpp"
#include "bridge_config.hpp"
#include "can_bridge_queue.hpp"
#include "dronecan_node.hpp"
#include "mucore/arch/cpu.hpp"
#include "mucore/arch/irq.hpp"
#include "mucore/arch/riscv32/mmio.hpp"
#include "mucore/chip/esp32c3/chip.hpp"
#include "mucore/chip/esp32c3/peripherals.hpp"
#include "mucore/core/flash_store.hpp"
#include "mucore/core/scheduler.hpp"
#include "mucore/hal/platform.hpp"
#include "net_stack.hpp"
#include "serial_bridge.hpp"
#include "soc/wdev_reg.h"
#include "wifi_ap.hpp"
#include "wire_protocol.hpp"

namespace {

using namespace mucore::esp32c3;
using namespace twai_bridge;

constexpr Pin kCanTxPin{board::kCanTxGpio};
constexpr Pin kCanRxPin{board::kCanRxGpio};
constexpr Pin kCanSilentPin =
    board::kHasCanSilentPin ? Pin{board::kCanSilentGpio} : no_pin;

UsbSerialJtag g_usb;
TwaiCan g_can(kCanRxPin, kCanTxPin, kCanSilentPin, board::kCanSilentActiveHigh);
CanBridgeQueue g_can_queue;
SpiFlashStorage g_cfg_flash(board::kConfigFlashOffset, 2U);
SpiFlashStorage g_phy_cal_flash(board::kPhyCalFlashOffset, 1U);
WifiMac g_wifi_mac(&g_phy_cal_flash, board::kWifiMaxTxPowerQdbm);

WifiAp g_wifi_ap(g_wifi_mac);
NetStack g_net;
SerialBridge g_serial;
DroneCanBridgeNode g_dc_node;

BridgeConfig g_cfg{};
BridgeStats g_stats{};
uint8_t g_chip_mac[6]{};
bool g_wifi_reconfig_pending = false;
uint64_t g_wifi_reconfig_at_us = 0ULL;
uint32_t g_last_can_hb = 0U;
uint64_t g_last_can_hb_us = 0ULL;
char g_status_buf[3584]{};

void refresh_stats_snapshot() {
  const auto& ws = g_wifi_ap.stats();
  g_stats.tx_drops = g_can_queue.tx_dropped();
  g_stats.bus_errors = g_can_queue.bus_error_count();
  g_stats.rx_drops = g_can_queue.rx_dropped();
  g_stats.wifi_beacons_tx = ws.beacons_tx;
  g_stats.wifi_probe_resp_tx = ws.probe_resp_tx;
  g_stats.wifi_clients = static_cast<uint32_t>(g_wifi_ap.authorized_client_count());
  g_stats.wifi_auth_ok = ws.auth_ok;
  g_stats.wifi_assoc_ok = ws.assoc_ok;
  g_stats.wifi_hs_ok = ws.handshakes_ok;
  g_stats.wifi_hs_fail = ws.handshakes_fail;
  g_stats.wifi_data_rx = ws.data_rx;
  g_stats.wifi_data_tx = ws.data_tx;
  g_stats.wifi_decrypt_fail = ws.decrypt_fail;
  g_stats.wifi_replay_drop = ws.replay_drop;
  g_stats.wifi_tx_done = g_wifi_mac.tx_done_count();
  g_stats.wifi_tx_fail = g_wifi_mac.tx_fail_count();
  g_stats.wifi_rx_drops = g_wifi_mac.rx_dropped();
  g_stats.dhcp_rx = g_net.dhcp_rx_count();
  g_stats.dhcp_tx = g_net.dhcp_tx_count();
  g_stats.dhcp_leases = static_cast<uint32_t>(g_net.dhcp_lease_count());
  g_stats.http_reqs = g_net.http_req_count();
  g_stats.http_bytes = g_net.http_asset_bytes_tx();
  g_stats.ws_clients = static_cast<uint32_t>(g_net.ws_client_count());
  g_stats.ws_rx = g_net.ws_rx_count();
  g_stats.ws_tx = g_net.ws_tx_count();
  g_stats.wifi_pm_sleep = ws.pm_sleep_rx;
  g_stats.wifi_pm_wake = ws.pm_wake_rx;
  g_stats.wifi_ps_buf = ws.ps_buffered;
  g_stats.wifi_ps_tx = ws.ps_flushed;
  g_stats.wifi_tx_retries = ws.tx_retries;
  g_stats.wifi_tx_retry_drops = ws.tx_retry_drops;
  g_stats.wifi_tx_pmd = ws.last_tx_pmd;
}

// Network/Wi-Fi status serializer (NEVER includes plaintext wifi_password).
size_t format_net_status(char* out, size_t cap, void*) {
  refresh_stats_snapshot();
  return format_status_json(g_cfg, g_dc_node.active_node_id(),
                            g_dc_node.active_bitrate(),
                            g_dc_node.allocations(),
                            g_dc_node.allocation_count(), g_stats, out, cap,
                            false);
}

// Trusted USB Serial status serializer (reveals wifi_password over USB).
size_t format_usb_status(char* out, size_t cap) {
  refresh_stats_snapshot();
  return format_status_json(g_cfg, g_dc_node.active_node_id(),
                            g_dc_node.active_bitrate(),
                            g_dc_node.allocations(),
                            g_dc_node.allocation_count(), g_stats, out, cap,
                            true);
}

void broadcast_status_all() {
  const size_t n_net =
      format_net_status(g_status_buf, sizeof(g_status_buf), nullptr);
  if (n_net > 0U) {
    g_net.broadcast_ws_text(g_status_buf, n_net);
  }
  const size_t n_usb = format_usb_status(g_status_buf, sizeof(g_status_buf));
  if (n_usb > 0U) {
    (void)g_serial.send_json(g_status_buf, n_usb);
  }
}

bool handle_apply_config_json(const char* json, size_t len, void*) {
  ConfigChangeMask changed{};
  if (!apply_config_json_patch(json, len, g_chip_mac, g_cfg, changed)) {
    return false;
  }

  // Only erase/program SPI flash when at least one persistent setting changed
  // (CORE-10 / NET-12: avoids unnecessary flash wear and IRQ-off stalls).
  if (changed.any()) {
    (void)mucore::flash_store::save(g_cfg_flash, g_cfg);
  }

  const uint64_t now = mucore::platform::time_us();
  if (changed.can_changed || changed.node_changed) {
    g_dc_node.apply_config(g_cfg, changed.can_changed, now);
  }
  // Broadcast updated status BEFORE applying a Wi-Fi AP SSID/password change
  // so the browser receives confirmation prior to potential client re-assoc.
  broadcast_status_all();

  if (changed.wifi_changed) {
    g_wifi_reconfig_pending = true;
    g_wifi_reconfig_at_us = now + 150000ULL;  // 150 ms grace window for HTTP/WS
  }
  return true;
}

void fanout_can_frame(const mucore::hal::CanFrame& frame, bool is_tx,
                      int exclude_ws_slot, bool send_udp, bool send_serial) {
  uint8_t udp[wire::kMaxUdpBytes]{};
  const size_t udp_len = wire::pack_dronecan_udp(frame, udp, sizeof(udp));
  if (udp_len == 0U) return;

  if (send_udp) {
    (void)g_net.send_udp_dronecan(udp, udp_len);
  }

  uint8_t env[wire::kMaxEnvBytes]{};
  const size_t env_len = wire::pack_ws_envelope(udp, udp_len, frame.ts_us,
                                                is_tx, 0U, env, sizeof(env));
  if (env_len == 0U) return;

  g_net.broadcast_ws_binary(env, env_len, exclude_ws_slot);
  if (send_serial) {
    (void)g_serial.send_can_envelope(env, env_len);
  }
}

void on_local_dc_tx_frame(const mucore::hal::CanFrame& frame, void*) {
  g_stats.tx_frames++;
  fanout_can_frame(frame, true, -1, true, true);
}

void inject_can_from_envelope(const uint8_t* env, size_t len,
                              int exclude_ws_slot, bool from_serial) {
  mucore::hal::CanFrame frame{};
  uint64_t ts_us = 0ULL;
  bool is_tx = true;
  uint8_t iface = 0U;
  const uint8_t* inner_udp = nullptr;
  size_t inner_len = 0U;
  if (!wire::unpack_ws_envelope(env, len, frame, &ts_us, &is_tx, &iface,
                                &inner_udp, &inner_len)) {
    // Check if an FD-flagged envelope was rejected for telemetry.
    if (len >= wire::kEnvHeaderBytes + wire::kUdpHeaderBytes &&
        (env[wire::kEnvHeaderBytes + 4U] & 0x01U) != 0U) {
      g_stats.fd_rejected++;
    }
    return;
  }
  frame.ts_us = mucore::platform::time_us();

  // Always allow local GetNodeInfo requests addressed to this bridge itself
  // (e.g. on a transceiver-less bench or while autobaud is scanning).
  const uint8_t own_nid = g_dc_node.active_node_id();
  const bool is_local_bridge_req =
      frame.extended && !frame.remote && own_nid != 0U &&
      ((frame.id & 0x80U) != 0U) && ((frame.id & 0x8000U) != 0U) &&
      (((frame.id >> 8) & 0x7FU) == own_nid);

  // Only count and mirror frames that are genuinely accepted onto TWAI (CORE-6).
  if (!g_dc_node.is_autobaud_locked()) {
    if (is_local_bridge_req) {
      g_dc_node.on_rx_frame(frame, frame.ts_us, false);
    } else {
      g_stats.tx_drops++;
    }
    return;
  }
  if (!g_can_queue.send(frame, false)) {
    if (is_local_bridge_req) {
      g_dc_node.on_rx_frame(frame, frame.ts_us, false);
    }
    return;
  }
  g_stats.tx_frames++;
  g_dc_node.on_rx_frame(frame, frame.ts_us, false);

  // Broadcast bare Chapter 4.2 0x2934 packet on UDP multicast per spec and
  // mirror 0x2935 envelope to other WebSocket/Serial listeners.
  (void)g_net.send_udp_dronecan(inner_udp, inner_len);

  uint8_t out_env[wire::kMaxEnvBytes]{};
  const size_t out_len = wire::pack_ws_envelope(
      inner_udp, inner_len, frame.ts_us, true, iface, out_env, sizeof(out_env));
  if (out_len > 0U) {
    g_net.broadcast_ws_binary(out_env, out_len, exclude_ws_slot);
    if (!from_serial) {
      (void)g_serial.send_can_envelope(out_env, out_len);
    }
  }
}

void on_ws_can_envelope(const uint8_t* env, size_t len, int src_slot, void*) {
  inject_can_from_envelope(env, len, src_slot, false);
}

void on_serial_json(const char* json, size_t len, void*) {
  auto has_token = [](const char* s, size_t n, const char* tok) -> bool {
    const size_t tlen = std::strlen(tok);
    if (tlen == 0U || tlen > n) return false;
    for (size_t i = 0; i + tlen <= n; i++) {
      if (std::memcmp(s + i, tok, tlen) == 0) return true;
    }
    return false;
  };
  if (has_token(json, len, "\"get_status\"")) {
    const size_t n = format_usb_status(g_status_buf, sizeof(g_status_buf));
    if (n > 0U) (void)g_serial.send_json(g_status_buf, n);
  } else if (!handle_apply_config_json(json, len, nullptr)) {
    static constexpr char kErr[] =
        "{\"type\":\"error\",\"error\":\"invalid config\"}";
    (void)g_serial.send_json(kErr, sizeof(kErr) - 1U);
  }
}

void on_serial_can_envelope(const uint8_t* env, size_t len, void*) {
  inject_can_from_envelope(env, len, -1, true);
}

void on_udp_can_rx(const mucore::hal::CanFrame& frame_in,
                   const uint8_t* raw_udp, size_t raw_len, void*) {
  g_net.note_mcast_subscriber();
  mucore::hal::CanFrame frame = frame_in;
  frame.ts_us = mucore::platform::time_us();

  if (!g_dc_node.is_autobaud_locked()) {
    g_stats.tx_drops++;
    return;
  }
  if (!g_can_queue.send(frame, false)) {
    return;
  }
  g_stats.tx_frames++;
  g_dc_node.on_rx_frame(frame, frame.ts_us, false);

  uint8_t env[wire::kMaxEnvBytes]{};
  const size_t env_len = wire::pack_ws_envelope(
      raw_udp, raw_len, frame.ts_us, true, 0U, env, sizeof(env));
  if (env_len > 0U) {
    g_net.broadcast_ws_binary(env, env_len);
    (void)g_serial.send_can_envelope(env, env_len);
  }
}

void collect_hw_entropy(uint8_t out[64]) {
  // Sample ESP32-C3 hardware TRNG (`WDEV_RND_REG`) with brief spacing after
  // Wi-Fi PHY init so RF noise source is active and successive reads are
  // independent.
  for (size_t i = 0U; i < 16U; i++) {
    const uint64_t t0 = mucore::platform::time_us();
    while ((mucore::platform::time_us() - t0) < 20ULL) {
    }
    const uint32_t r = mucore::mmio::read(WDEV_RND_REG) ^
                       static_cast<uint32_t>(mucore::platform::time_us());
    std::memcpy(out + i * 4U, &r, 4U);
  }
}

void tick_task() {
  // 1 kHz hard tick.
}

void can_task() {
  // High-priority group owns ONLY TWAI hardware and lock-free SPSC rings.
  g_can_queue.service_hw(g_can);
}

void net_and_serial_task() {
  const uint64_t now = mucore::platform::time_us();

  // Only feed the watchdog while `can_task` is also making forward progress
  // (CORE-13: detects a wedged CAN group instead of masking it).
  const uint32_t hb = g_can_queue.can_heartbeat();
  if (hb != g_last_can_hb) {
    g_last_can_hb = hb;
    g_last_can_hb_us = now;
    mucore::platform::watchdog_kick();
  } else if ((now - g_last_can_hb_us) < 2000000ULL) {
    mucore::platform::watchdog_kick();
  }

  // Service Wi-Fi RX/TX before CAN fanout so TCP ACKs never sit behind bursts.
  g_net.poll(now);

  // Drain CAN frames received by `can_task` inside this single-owner context.
  mucore::hal::CanFrame f{};
  for (int i = 0; i < 64; i++) {
    if (!g_can_queue.receive(f)) break;
    g_stats.rx_frames++;
    const uint64_t ts = f.ts_us != 0ULL ? f.ts_us : now;
    g_dc_node.on_rx_frame(f, ts, true);
    fanout_can_frame(f, false, -1, true, true);
  }

  g_dc_node.poll(now, on_local_dc_tx_frame, nullptr);

  if (g_wifi_reconfig_pending && now >= g_wifi_reconfig_at_us) {
    g_wifi_reconfig_pending = false;
    ApConfig ap_cfg{};
    ap_cfg.ssid = g_cfg.wifi_ssid;
    ap_cfg.passphrase = g_cfg.wifi_password;
    ap_cfg.channel = g_cfg.wifi_channel;
    mucore::platform::watchdog_kick();
    (void)g_wifi_ap.reconfigure(ap_cfg, now);
    mucore::platform::watchdog_kick();
  }

  g_net.poll(now);
  g_serial.poll();
}

void wake_can_group() { mucore::sched::scheduler().wake(1U); }
void wake_net_group() { mucore::sched::scheduler().wake(2U); }

}  // namespace

int main() {
  clock::init(ClockConfig{40U, 160U});
  timebase::init();
  g_usb.init();

  (void)mucore::platform::unique_id(g_chip_mac, sizeof(g_chip_mac));
  uint8_t ap_mac[6]{};
  std::memcpy(ap_mac, g_chip_mac, 6U);
  ap_mac[0] = static_cast<uint8_t>((ap_mac[0] & 0xFEU) | 0x02U);

  const bool loaded_cfg =
      mucore::flash_store::load(g_cfg_flash, g_cfg) && g_cfg.wifi_ssid[0] != '\0';

  if (!loaded_cfg) {
    // Bring up Wi-Fi PHY before sampling `WDEV_RND_REG` so the RF entropy
    // source is active for first-boot random WPA2 passphrase generation (C2).
    (void)g_wifi_mac.open(ap_mac);
    uint8_t entropy[64]{};
    collect_hw_entropy(entropy);
    g_wifi_mac.close();
    g_cfg = BridgeConfig::defaults_for_mac(g_chip_mac, entropy, sizeof(entropy));
    (void)mucore::flash_store::save(g_cfg_flash, g_cfg);
  } else {
    g_cfg.clamp();
  }

  const uint64_t now = mucore::platform::time_us();
  g_last_can_hb_us = now;

  g_can_queue.set_wakeups(wake_can_group, wake_net_group);
  g_can.set_wakeup(wake_can_group);
  (void)g_dc_node.init(g_can_queue, g_chip_mac, g_cfg, now);

  g_serial.init(g_usb, on_serial_json, on_serial_can_envelope, nullptr);

  g_wifi_mac.set_wakeup(wake_net_group);
  ApConfig ap_cfg{};
  ap_cfg.ssid = g_cfg.wifi_ssid;
  ap_cfg.passphrase = g_cfg.wifi_password;
  ap_cfg.channel = g_cfg.wifi_channel;
  (void)g_wifi_ap.start(ap_mac, ap_cfg, now);

  NetStack::Callbacks ncb{};
  ncb.format_status = format_net_status;
  ncb.apply_config = handle_apply_config_json;
  ncb.on_ws_can_envelope = on_ws_can_envelope;
  ncb.on_udp_can = on_udp_can_rx;
  ncb.ctx = nullptr;
  (void)g_net.init(g_wifi_ap, board::kApIp, board::kApNetmask,
                   board::kDhcpPoolStart, board::kDhcpPoolEnd,
                   board::kDroneCanMcastBus, board::kDroneCanUdpPort,
                   board::kHttpPort, ncb);

  auto& s = mucore::sched::scheduler();
  s.reset();
  s.add({"tick", 1, mucore::irq::prio_tick, mucore::sched::Deadline::hard,
         tick_task});
  s.add({"can", 2, mucore::irq::prio_group_base, mucore::sched::Deadline::soft,
         can_task});
  s.add({"net", 2, mucore::irq::prio_group_base + 1,
         mucore::sched::Deadline::soft, net_and_serial_task});
  s.start();

  timebase::start_tick(mucore::irq::prio_tick);
  mucore::platform::watchdog_start(5000U);

  for (;;) {
    mucore::arch::wait_for_interrupt();
  }
}
