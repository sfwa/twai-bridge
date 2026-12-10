# twai-bridge

[![CI](https://github.com/sfwa/twai-bridge/actions/workflows/ci.yml/badge.svg)](https://github.com/sfwa/twai-bridge/actions/workflows/ci.yml)
[![Release](https://img.shields.io/github/v/release/sfwa/twai-bridge?include_prereleases)](https://github.com/sfwa/twai-bridge/releases)
[![License: MIT](https://img.shields.io/badge/license-MIT-blue.svg)](LICENSE)

Bare-metal DroneCAN / Wi-Fi / USB WebSerial bridge for ESP32-C3 (`thiemar/mucore` + `lwIP` + `sfwa-dronecan`) with an embedded, pre-compressed `sfwa-dronecan` WebAssembly GUI — also hosted at [`https://twai-bridge.e76.ch`](https://twai-bridge.e76.ch).

![TWAI-Bridge Web GUI walkthrough across all 8 tabs](docs/ui-demo.gif)

*Embedded WebAssembly GUI walking through Bus Monitor & Packet Dissector, Node Inspector & Parameters, Bridge Configuration, Log Messages, Remote Firmware Update, Traffic Injector, IndexedDB Capture & Replay, and Real-Time Signal Plotter.*

## Highlights

- **Bare-metal ESP32-C3 (RV32IMC) firmware (`firmware/`):**
  - Built on [`thiemar/mucore`](https://github.com/thiemar/mucore) (`feat/esp32c3-hal-and-wifi`) + `lwIP 2.2.0` (`NO_SYS=1`) + `sfwa-dronecan` C11 core — zero FreeRTOS, zero heap outside lwIP's fixed static pools.
  - **Zero-heap WPA2-PSK CCMP SoftAP** (`firmware/src/wifi_ap.cpp`) running directly on `mucore::hal::WifiMac` with IEEE 802.11 Power Save buffering (TIM/PS-Poll/DTIM) and L2 TX retry rate fallback: default SSID `twai-bridge XXXXXX` (lower 3 bytes of eFuse MAC) with a per-device random passphrase generated via hardware TRNG on first boot and revealed over USB Serial only, live-configurable via the Web UI and persisted to SPI flash (`mucore::flash_store`).
  - **DHCP Server & Hardened HTTP/WebSocket Server:** Serves `10.65.82.1/24`, leases client IPs in `10.65.82.128–10.65.82.192`, streams `dist/web_assets.h` zero-copy from XIP flash on `http://10.65.82.1:80/`, validates `Origin` (`https://twai-bridge.e76.ch` or `http://10.65.82.1`), and exposes `/ws` + `/api/{status,config}`.
  - **DroneCAN Chapter 4.2 UDP Multicast (`239.65.82.0:57732`):** Bridges TWAI RX/TX directly to native UDP multicast tools (`pydronecan` `mcast:0`, ArduPilot, DroneCAN GUI Tool).
  - **USB WebSerial (COBS + `0x00` framing):** Uses ESP32-C3 hardware USB Serial/JTAG (`GPIO18`/`GPIO19`) with the same JSON control (`0x01`) and `0x2935` CAN envelope (`0x02`) payloads as WebSocket — enabling zero-Wi-Fi configuration and bus monitoring from [`https://twai-bridge.e76.ch`](https://twai-bridge.e76.ch).
  - **Native DroneCAN Node & Passive TWAI Autobaud:** Broadcasts `NodeStatus`, responds to `GetNodeInfo`, defaults safely to `static` mode (`#127`) with runtime-selectable `allocator` / `static` / `dynamic` Node ID allocation, and supports `auto` listen-only TWAI autobaud (`1M / 500k / 250k / 125k`) whenever not running as node ID allocator.
  - **Configurable Board Pinout (`firmware/include/board_config.hpp`):** Defaults to Seeed Studio XIAO ESP32-C3 + 3.3 V CAN transceiver (`SN65HVD234D` or `TJA1051T/3`; `TX=GPIO6`, `RX=GPIO7`, `SILENT/RS=GPIO5`), overridable via CMake flags or a custom board header.
- **Zero-import `sfwa-dronecan` WebAssembly Web GUI (`dist/index.html.gz`, ~118 KiB):**
  - Bundles all 147 standard DroneCAN DSDL types in DCSB v4 format with hash-pinned CSP and SFWA branding (`#FF8000` Signal Orange, `#242620` Charcoal, automatic OS light/dark mode).
  - Bus Monitor & Packet Dissector, Node Inspector & Parameter Editor, Bridge Config (with `localStorage` persistence + JSON export/import), Log Messages, Remote Firmware Update, Traffic Injector, IndexedDB Capture & Replay (default 50,000-frame rolling buffer), and Multi-Chart Real-Time Plotter (multi-select nodes/fields, X-vs-Y mode, auto/fixed scales).
  - Deployable to Cloudflare Workers Static Assets at [`https://twai-bridge.e76.ch`](https://twai-bridge.e76.ch) via [wrangler.jsonc](wrangler.jsonc).

## Flashing Release Firmware (ESP32-C3)

Pre-built ESP32-C3 Direct Boot firmware binaries are published on every tagged release on [GitHub Releases](https://github.com/sfwa/twai-bridge/releases/latest).

### 1. Download and verify the release binary

Download `twai-bridge-xiao-esp32c3-<tag>.bin` and `SHA256SUMS.txt` from the [latest release](https://github.com/sfwa/twai-bridge/releases/latest), then verify the checksum:

```bash
# macOS / Linux
shasum -a 256 --check --ignore-missing SHA256SUMS.txt
```

### 2. Install `esptool`

```bash
pip install --upgrade esptool
# or run without installing globally:
# uvx esptool --version
```

### 3. Flash to the ESP32-C3 (Direct Boot at `0x0`)

Connect the Seeed Studio XIAO ESP32-C3 via USB-C and flash the release binary to offset `0x0`:

```bash
esptool --chip esp32c3 --port <PORT> --baud 460800 write-flash 0x0 twai-bridge-xiao-esp32c3-vX.Y.Z.bin
```

Typical serial port paths:
- **macOS:** `/dev/cu.usbmodem*` (check with `ls /dev/cu.usbmodem*`)
- **Linux:** `/dev/ttyACM0` (ensure your user is in the `dialout` or `uucp` group)
- **Windows:** `COM3` (check Device Manager -> Ports)

> [!TIP]
> - If `esptool` cannot auto-reset the board into download mode, hold **BOOT**, tap **RESET**, release **BOOT**, and re-run the command. Tap **RESET** once flashing finishes if the board does not reboot automatically.
> - Saved Wi-Fi AP and DroneCAN bridge configuration is stored at the top of flash (`0x3F0000–0x3F2FFF`), so upgrading firmware preserves your settings. To factory-reset configuration back to defaults, erase the config sectors:
>   ```bash
>   esptool --chip esp32c3 --port <PORT> erase-region 0x3F0000 0x2000
>   ```

### 4. First-Boot Connection

- **Via USB-C WebSerial (retrieve initial Wi-Fi passphrase or use without Wi-Fi):** On first boot, the ESP32-C3 generates a random WPA2 passphrase (`xxxx-xxxx-xxxx`) using its hardware TRNG and stores it in flash. Open **[`https://twai-bridge.e76.ch`](https://twai-bridge.e76.ch)** in a Chromium browser, select **USB Serial Device** in the header connection menu, and click **Connect**. The **Bridge** tab reveals the generated Wi-Fi passphrase over USB (and lets you change the SSID, passphrase, or DroneCAN role directly).
- **Via Wi-Fi SoftAP:** Connect to the SSID `twai-bridge XXXXXX` (`XXXXXX` = lower 3 bytes of the chip MAC) using the passphrase shown over USB. Your device receives a DHCP address in `10.65.82.128–10.65.82.192`.
  - Open **`http://10.65.82.1/`** in any browser for the embedded Web GUI. (Over Wi-Fi HTTP/WebSocket, the configured Wi-Fi passphrase is never echoed back; connect over USB to view it or enter a new one to update it.)
  - Native DroneCAN UDP multicast runs concurrently on **`239.65.82.0:57732`** (compatible with `pydronecan` `mcast:0`, ArduPilot, and DroneCAN GUI Tool).

## Hardware Wiring (XIAO ESP32-C3 ↔ SN65HVD234D)

The default `xiao-esp32c3` release binary maps the ESP32-C3 TWAI peripheral directly to a 3.3 V TI **SN65HVD234D** (8-SOIC) CAN transceiver (avoiding strapping pins `GPIO2`/`GPIO8`/`GPIO9` and SPI flash pins):

![Seeed Studio XIAO ESP32-C3 to TI SN65HVD234D 8-SOIC wiring diagram](docs/xiao-sn65hvd234d-wiring.svg)

| XIAO ESP32-C3 Pin | ESP32-C3 GPIO | SN65HVD234D (8-SOIC) | DroneCAN JST-GH 4-Pin | Notes |
| --- | --- | --- | --- | --- |
| **`D4`** | `GPIO6` (`CAN_TX`) | **Pin 1 (`D`)** | — | CAN transmit data input |
| **`D5`** | `GPIO7` (`CAN_RX`) | **Pin 4 (`R`)** | — | CAN receive data output |
| **`D3`** | `GPIO5` (`SILENT`) | **Pin 8 (`RS`)** | — | `LOW` = active 1 Mbps, `HIGH` = listen-only / autobaud |
| **`3V3`** | — | **Pin 3 (`VCC`)** & **Pin 5 (`EN`)** | — | 3.3 V rail only (tie `EN` HIGH) |
| **`GND`** | — | **Pin 2 (`GND`)** | **Pin 4 (`GND`)** | Common reference with CAN bus |
| — | — | **Pin 7 (`CANH`)** | **Pin 2 (`CANH`)** | Differential CAN High |
| — | — | **Pin 6 (`CANL`)** | **Pin 3 (`CANL`)** | Differential CAN Low |
| `5V` *(NC)* | — | — | `Pin 1 (+5V)` *(NC)* | Leave unconnected when USB-powered |

**Electrical notes:**
- **3.3 V supply only:** The `SN65HVD234D` is rated for 3.0–3.6 V (`3.6 V` abs max) — never power it from the XIAO `5V` pad.
- **Decoupling (`C1`):** Place a `100 nF` ceramic capacitor as close as possible between `Pin 3 (VCC)` and `Pin 2 (GND)`.
- **Silent / listen-only (`RS`):** `Pin 8 (RS)` matches `TWAI_CAN_SILENT_ACTIVE_HIGH=1`. Adding an optional `10 kΩ` pull-up from `RS` to `3V3` keeps the transceiver in listen-only standby while the MCU is in reset.
- **Bus termination:** Add a `120 Ω` resistor across `CANH`–`CANL` only if the bridge sits at a physical end of the CAN bus; omit it when tapping into an already-terminated bus.
- **Other 3.3 V transceivers:** Pin-compatible 3.3 V transceivers with an active-high silent pin (such as NXP `TJA1051T/3`, where `Pin 8` is `S`) use the exact same `GPIO6 / GPIO7 / GPIO5` wiring (without needing `Pin 5 EN` tied high).

## Building from Source

### 1. Build WASM and Pre-Compressed Web Assets

Requires `clang --target=wasm32`, `lld`, and Python 3.12+:

```bash
python3 tools/build_web.py
```

Outputs:
- `dist/index.html` & `dist/site/index.html` — self-contained HTML with inlined WASM (for local viewing and Cloudflare `wrangler.jsonc` hosting at `https://twai-bridge.e76.ch`)
- `dist/index.html.gz` — gzip level-9 pre-compressed asset for ESP32-C3 flash
- `dist/web_assets.h` — C header (`twai_web_index_html_gz[]`, `twai_web_index_html_gz_len`, `TWAI_WEB_INDEX_ETAG`)

### 2. Build ESP32-C3 Firmware

Requires the Espressif `riscv32-esp-elf` toolchain (auto-detected from `PATH` or `../toolchains/riscv32-esp-elf-*/bin`), [`thiemar/mucore`](https://github.com/thiemar/mucore) (`feat/esp32c3-hal-and-wifi`), and `lwIP 2.2.0`:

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
# Or without CAN hardware / multicast (built-in DroneCAN simulator):
python3 tools/dev_bridge.py --port 8080 --no-mcast --sim
```

### 4. Run Automated Tests

```bash
# Web / WASM / COBS / Plotter / Config tests
node tests/test_wasm_codecs.mjs
node tests/test_capture_and_protocol.mjs

# Native host C++17 firmware unit tests + end-to-end WifiSta <-> WifiAp <-> lwIP DHCP/ARP/ICMP/HTTP/WS tests
python3 tools/run_host_tests.py --asan
```

## Releases & Documentation

TWAI-Bridge follows [Semantic Versioning](https://semver.org) with [firmware/include/version.hpp](firmware/include/version.hpp) as the single source of truth for firmware, CMake, Web GUI, and citation metadata.

- [RELEASING.md](RELEASING.md) — compatibility contract, release gates, and tagging/publishing procedure
- [CHANGELOG.md](CHANGELOG.md) — user-facing change history
- [CONTRIBUTING.md](CONTRIBUTING.md) — pull request checklist and local verification commands
- [docs/protocol.md](docs/protocol.md) — complete network, DroneCAN UDP (`0x2934`), WebSocket/WebSerial (`0x2935`/COBS), and capture vector specifications
- [CITATION.cff](CITATION.cff) — software citation metadata
