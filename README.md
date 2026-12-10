# twai-bridge

DroneCAN / Wi-Fi / USB WebSerial bridge for ESP32-C3 (`thiemar/mucore` + `lwIP` + `sfwa-dronecan`) with an embedded, pre-compressed `sfwa-dronecan` WebAssembly GUI.

## Highlights

- **Bare-metal ESP32-C3 (RV32IMC) firmware (`firmware/`):**
  - Built on `thiemar/mucore` (`feat/esp32c3-hal-and-wifi`) + `lwIP 2.2.0` (`NO_SYS=1`) + `sfwa-dronecan` C11 core — zero FreeRTOS, zero heap outside lwIP's fixed static pools.
  - **Zero-heap WPA2-PSK CCMP SoftAP** (`firmware/src/wifi_ap.cpp`) running directly on `mucore::hal::WifiMac`: default SSID `twai-bridge XXXXXX` / password `twai-xxxxxx` derived from the 48-bit eFuse MAC, live-configurable via the Web UI and persisted to SPI flash (`mucore::flash_store`).
  - **DHCP Server & Embedded HTTP/WebSocket Server:** Serves `10.65.82.1/24`, leases client IPs in `10.65.82.128–10.65.82.192`, streams `dist/web_assets.h` zero-copy from XIP flash on `http://10.65.82.1:80/`, and exposes `/ws` + `/api/{status,config}`.
  - **DroneCAN Chapter 4.2 UDP Multicast (`239.65.82.0:57732`):** Bridges TWAI RX/TX directly to native UDP multicast tools (`pydronecan` `mcast:0`, ArduPilot, DroneCAN GUI Tool).
  - **USB WebSerial (COBS + `0x00` framing):** Uses ESP32-C3 hardware USB Serial/JTAG (GPIO18/19) with the exact same JSON control (`0x01`) and `0x2935` CAN envelope (`0x02`) payloads as WebSocket — enabling zero-Wi-Fi configuration and bus monitoring from `https://twai-bridge.e76.ch`.
  - **Native DroneCAN Node & Passive TWAI Autobaud:** Broadcasts `NodeStatus`, responds to `GetNodeInfo`, supports runtime-selectable `allocator` / `static` / `dynamic` Node ID allocation, and supports `auto` listen-only TWAI autobaud (`1M / 500k / 250k / 125k`) whenever not running as node ID allocator.
  - **Configurable Board Pinout (`firmware/include/board_config.hpp`):** Defaults to Seeed Studio XIAO ESP32-C3 + TJA1051T/3 (`TX=GPIO6`, `RX=GPIO7`, `SILENT=GPIO5`), overridable via CMake flags or a custom header.
- **Zero-import `sfwa-dronecan` WebAssembly Web GUI (`dist/index.html.gz`, ~100 KiB):**
  - Bundles all 147 standard DroneCAN DSDL types in DCSB v4 format with SFWA branding (`#FF8000` Signal Orange, `#242620` Charcoal, automatic OS light/dark mode).
  - Bus Monitor & Packet Dissector, Node Inspector & Parameter Editor, Bridge Config (with `localStorage` persistence + JSON export/import), Log Messages, Remote Firmware Update, Traffic Injector, Capture & Replay, and Multi-Chart Real-Time Plotter (multi-select nodes/fields, X-vs-Y mode, auto/fixed scales).
  - Deployable to Cloudflare Workers Static Assets at `https://twai-bridge.e76.ch` via [wrangler.jsonc](wrangler.jsonc).

## Quick Start

### 1. Build WASM and Pre-Compressed Web Assets

```bash
python3 tools/build_web.py
```

Outputs:
- `dist/index.html` & `dist/site/index.html` — self-contained HTML with inlined WASM (for local viewing and Cloudflare `wrangler.jsonc` hosting at `https://twai-bridge.e76.ch`)
- `dist/index.html.gz` — gzip level-9 pre-compressed asset for ESP32-C3 flash
- `dist/web_assets.h` — C header (`twai_web_index_html_gz[]`, `twai_web_index_html_gz_len`, `TWAI_WEB_INDEX_ETAG`)

### 2. Build ESP32-C3 Firmware

Requires `riscv32-esp-elf` toolchain (auto-detected from `PATH` or `../toolchains/riscv32-esp-elf-*/bin`), `thiemar/mucore` (`feat/esp32c3-hal-and-wifi`), and `lwIP 2.2.x`:

```bash
python3 tools/build_firmware.py
# Custom board pins example:
python3 tools/build_firmware.py --board custom-c3 --can-tx 4 --can-rx 5 --can-silent 3
```

Outputs in `build/firmware/`:
- `twai_bridge.elf` — RV32IMC ELF verified for single-precision float only, fault vectors, and DRAM/IRAM/stack limits
- `twai_bridge.bin` — ESP32-C3 Direct Boot binary (flash at `0x0`)
- `twai_bridge_e9.bin` — verified ESP-IDF `0xE9` image

### 3. Run Local Development Bridge

```bash
python3 tools/dev_bridge.py --port 8080 --mcast 0
# Or without CAN hardware / multicast:
python3 tools/dev_bridge.py --port 8080 --no-mcast --sim
```

### 4. Run Automated Tests

```bash
# Web / WASM / COBS / Plotter / Config tests
node tests/test_wasm_codecs.mjs
node tests/test_capture_and_protocol.mjs

# Native host C++ firmware unit tests (SoftAP WPA2-PSK+CCMP, DHCP, DroneCAN allocator/autobaud, COBS, HTTP/WS)
# Compiled with host clang++ against firmware/tests/test_firmware_core.cpp
```

See [docs/protocol.md](docs/protocol.md) for the complete network, WebSocket, WebSerial COBS, and capture vector specifications.
