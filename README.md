# twai-bridge

[![CI](https://github.com/sfwa/twai-bridge/actions/workflows/ci.yml/badge.svg)](https://github.com/sfwa/twai-bridge/actions/workflows/ci.yml)
[![Release](https://img.shields.io/github/v/release/sfwa/twai-bridge?include_prereleases)](https://github.com/sfwa/twai-bridge/releases)
[![License: MIT](https://img.shields.io/badge/license-MIT-blue.svg)](LICENSE)

Turn a **$10 ESP32-C3 + $1 CAN transceiver** into a wireless and USB **DroneCAN bus analyzer, parameter editor, real-time plotter, firmware updater, and UDP bridge**, accessible directly from any mobile or desktop web browser with no drivers or apps to install. Soldering takes 10 minutes and the adapter fits just about anywhere, so you can leave it wired into your drone.

![TWAI-Bridge Web GUI walkthrough across all 8 tabs](docs/ui-demo.gif)

## Why?

- **Full DroneCAN diagnostics in one tool:**
  - **Bus Monitor & Packet Dissector:** Live decoded traffic across all 147 standard DroneCAN DSDL types, with filtering by node, data type, direction, and transfer kind, plus bus utilization tracking (1/2/5-minute average and peak).
  - **Nodes & Parameters:** Monitor node health/uptime, inspect `GetNodeInfo`, edit/save node parameters, and restart nodes.
  - **Real-Time Plotter:** Plot multiple nodes and nested fields across multiple charts (time-series or X-vs-Y, auto or fixed axes).
  - **Remote Firmware Updates:** Flash `.bin` firmware to other DroneCAN nodes on the bus straight from your browser.
  - **Capture, Replay & Traffic Injection:** Automatically capture traffic in your browser (IndexedDB, configurable rolling buffer), export/import filtered captures, replay recordings onto the bus, or craft and inject arbitrary DroneCAN messages/services.
- **Works with existing DroneCAN tools:** Simultaneously bridges CAN traffic to standard **DroneCAN UDP multicast (`239.65.82.0:57732`)**, so `pydronecan` (`mcast:0`), ArduPilot, and the DroneCAN GUI Tool work out of the box over Wi-Fi.
- **Zero-install browser GUI:** Connect over Wi-Fi to **`http://10.65.82.1/`** from any laptop, tablet, or phone (the entire WebAssembly GUI is served directly from the ESP32-C3 — no internet required), or plug in via USB-C and open **[`https://twai-bridge.e76.ch`](https://twai-bridge.e76.ch)** in Chromium for zero-Wi-Fi WebSerial operation.
- **Safe to plug into any live bus:** Supports **passive autobaud** (`1M / 500k / 250k / 125k` in listen-only mode), defaults to a non-interfering static node ID (`#127`), and can optionally act as a **dynamic node ID allocator** when benchmarking standalone peripherals without a flight controller.
- **Private by default & fast:** Generates a unique random WPA2 passphrase on first boot (revealed only over USB), handles full-rate **600+ FPS** buses cleanly over both Wi-Fi and USB, and boots instantly from bare-metal firmware.

---

## What You Need

1. **Seeed Studio XIAO ESP32-C3** (or any ESP32-C3 board — pins are configurable if building from source)
2. **3.3 V CAN transceiver** — TI **SN65HVD234D** (8-SOIC) or NXP **TJA1051T/3** (both share the same pinout)
3. **100 nF ceramic decoupling capacitor** although it'll probably work without (`VCC` to `GND` at the transceiver)
4. **4-pin JST-GH DroneCAN cable** (and a `120 Ω` termination resistor *only* if the bridge sits at an un-terminated end of the bus, but again, as long as you've got one _somewhere_ it'll probably do fine)

No need for soldering skill! This has no decoupling, no termination, and works _just fine_ (YMMV):

<img width="1536" height="1152" alt="IMG_3536" src="https://github.com/user-attachments/assets/78f0ac82-fc4d-4e9c-936e-cc9991c11170" />

---

## Quick Start

### 1. Wire the CAN Transceiver

![Seeed Studio XIAO ESP32-C3 to TI SN65HVD234D 8-SOIC wiring diagram](docs/xiao-sn65hvd234d-wiring.svg)

| XIAO ESP32-C3 Pin | ESP32-C3 GPIO | SN65HVD234D (8-SOIC) | DroneCAN JST-GH 4-Pin | Notes |
| --- | --- | --- | --- | --- |
| **`D4`** | `GPIO6` (`CAN_TX`) | **Pin 1 (`D`)** | — | CAN transmit |
| **`D5`** | `GPIO7` (`CAN_RX`) | **Pin 4 (`R`)** | — | CAN receive |
| **`D3`** | `GPIO5` (`SILENT`) | **Pin 8 (`RS`)** | — | `LOW` = active, `HIGH` = listen-only / autobaud |
| **`3V3`** | — | **Pin 3 (`VCC`)** & **Pin 5 (`EN`)** | — | **3.3 V only** (tie `EN` to `3V3` on SN65HVD234D) |
| **`GND`** | — | **Pin 2 (`GND`)** | **Pin 4 (`GND`)** | Common ground with CAN bus |
| — | — | **Pin 7 (`CANH`)** | **Pin 2 (`CANH`)** | CAN High |
| — | — | **Pin 6 (`CANL`)** | **Pin 3 (`CANL`)** | CAN Low |
| `5V` *(NC)* | — | — | `Pin 1 (+5V)` *(NC)* | Leave disconnected when USB-powered |

> [!IMPORTANT]
> - Power the transceiver from **`3V3` only** — `SN65HVD234D` is rated to 3.6 V max; connecting `5V` will damage it.
> - Place a **`100 nF`** capacitor across transceiver `VCC` and `GND`.
> - For **`TJA1051T/3`**, the wiring is identical (`Pin 8` is silent `S`; `Pin 5` is `VIO` — connect to `3V3`).
> - Add an optional `10 kΩ` pull-up from `RS`/`S` to `3V3` to keep the transceiver silent while the MCU is in reset.

### 2. Flash the Firmware

Download `twai-bridge-xiao-esp32c3-<tag>.bin` (and optionally `SHA256SUMS.txt`) from the **[latest GitHub Release](https://github.com/sfwa/twai-bridge/releases/latest)**.

Install [`esptool`](https://github.com/espressif/esptool) if you don't already have it:

```bash
pip install --upgrade esptool
```

Verify the download (optional) and flash directly to offset `0x0` over USB-C:

```bash
shasum -a 256 --check --ignore-missing SHA256SUMS.txt
esptool --chip esp32c3 --port <PORT> --baud 460800 write-flash 0x0 twai-bridge-xiao-esp32c3-<tag>.bin
```

Common serial ports:
- **macOS:** `/dev/cu.usbmodem*` (`ls /dev/cu.usbmodem*`)
- **Linux:** `/dev/ttyACM0` (user in `dialout` or `uucp` group)
- **Windows:** `COM3` (check Device Manager → Ports)

> [!TIP]
> - If `esptool` cannot auto-enter download mode, hold **BOOT**, tap **RESET**, release **BOOT**, and re-run.
> - Firmware upgrades preserve your saved Wi-Fi and CAN settings (stored at `0x3F0000–0x3F2FFF`). To factory-reset saved settings:
>   `esptool --chip esp32c3 --port <PORT> erase-region 0x3F0000 0x2000`

### 3. Connect and Get Your Wi-Fi Password

1. **Connect over USB-C first:** Open **[`https://twai-bridge.e76.ch`](https://twai-bridge.e76.ch)** in Chrome, Edge, or Brave, choose **USB Serial Device** from the top connection menu, and click **Connect**.
2. **View or customize Wi-Fi credentials:** Open the **Bridge** tab to read the random WPA2 passphrase generated on first boot (for security, the passphrase is only shown over USB, never over Wi-Fi). You can also set your own SSID, passphrase, Wi-Fi channel, CAN bitrate (`auto` or fixed), and DroneCAN role (`static`, `allocator`, or `dynamic`), then click **Apply Bridge Config**.
3. **Go wireless (optional):** Join the Wi-Fi network **`twai-bridge XXXXXX`** from any laptop, tablet, or phone (DHCP assigns `10.65.82.128–192`), then:
   - Open **`http://10.65.82.1/`** in any browser for the embedded GUI (works completely offline), or
   - Point `pydronecan` (`mcast:0`), ArduPilot, or DroneCAN GUI Tool at **`239.65.82.0:57732`**.

---

## Common Workflows

| Goal | Recommended Setup |
| --- | --- |
| **Bench-testing a standalone ESC / airspeed / GPS** (no flight controller on bus) | In the **Bridge** tab, set **Role** to **Allocator**, set **Bitrate** to `1000000` (1 Mbps), click **Apply Bridge Config** — the bridge allocates node IDs so you can inspect parameters, plot signals, and flash firmware. |
| **Sniffing a live aircraft bus without interfering** | Set **Role** to **Static** (default `#127`) and **Bitrate** to **Auto** — the transceiver stays listen-only until it locks onto the bus bitrate. |
| **Capturing a flight or bench issue for offline review** | Use the **Capture & Replay** tab to download filtered captures (`.ndjson` / `.json`), then load them later in the browser (even offline) or replay them onto a bench bus. |
| **Trying the UI without hardware** | Open [`https://twai-bridge.e76.ch`](https://twai-bridge.e76.ch) and select **Demo Bus** from the connection menu. |

---

## Building from Source & Architecture

TWAI-Bridge is bare-metal ESP32-C3 (RV32IMC) firmware built on [`thiemar/mucore`](https://github.com/thiemar/mucore) (`feat/esp32c3-hal-and-wifi`), `lwIP 2.2.0` (`NO_SYS=1`), and the `sfwa-dronecan` C11 core — no FreeRTOS and no dynamic heap outside lwIP's fixed pools. The Web GUI compiles `sfwa-dronecan` to WebAssembly (`~121 KiB` gzipped) and streams zero-copy from flash.

### Build Web GUI & WASM

Requires `clang --target=wasm32`, `lld`, and Python 3.12+:

```bash
python3 tools/build_web.py
```

### Build ESP32-C3 Firmware

Requires Espressif `riscv32-esp-elf` GCC, `thiemar/mucore` (with `third_party/esp-phy-lib`), and `lwIP 2.2.0`:

```bash
python3 tools/build_firmware.py
# Custom board pinout example:
python3 tools/build_firmware.py --board custom-c3 --can-tx 4 --can-rx 5 --can-silent 3
```

### Local Development Bridge & Tests

```bash
# Local simulator / UDP multicast dev bridge:
python3 tools/dev_bridge.py --port 8080 --no-mcast --sim

# Automated Web / WASM / protocol tests:
node tests/test_wasm_codecs.mjs
node tests/test_capture_and_protocol.mjs

# Firmware C++17 host unit + end-to-end Wi-Fi/lwIP integration tests (ASan + UBSan):
python3 tools/run_host_tests.py --asan
```

## Documentation & Releases

- [CHANGELOG.md](CHANGELOG.md) — release history
- [docs/protocol.md](docs/protocol.md) — UDP (`0x2934`), WebSocket/WebSerial (`0x2935`/COBS), REST, and capture vector formats
- [RELEASING.md](RELEASING.md) — compatibility contract and release process
- [CONTRIBUTING.md](CONTRIBUTING.md) — development setup and PR checklist
- [CITATION.cff](CITATION.cff) — software citation metadata
