# twai-bridge

DroneCAN / WiFi / USB bridge for ESP32-C3 (`thiemar/mucore`) with an embedded, pre-compressed, dual-codec WebAssembly GUI.

> **Current status:** Only the Web GUI, dual-codec WASM core (`sfwa-dronecan` + `libcanard`), pre-compressed flash asset builder, and local UDP-multicast development bridge are implemented in this repository. ESP32-C3 firmware integration (using the separate `thiemar/mucore` ESP32-C3 port) will consume the generated `dist/web_assets.h` and implement the HTTP/WebSocket/UDP contract in [docs/protocol.md](docs/protocol.md).

## Highlights

- **Zero-import dual-codec WebAssembly core (`build/twai_bridge.wasm`, ~56 KiB raw / ~26 KiB gzipped):**
  - Compiles both unmodified **`sfwa-dronecan`** C11 core and unmodified upstream **`libcanard`** into a single freestanding `wasm32` module with zero external imports.
  - Bundles the complete **DCSB v4** binary schema for all **147 standard DroneCAN DSDL types** (`uavcan`, `dronecan`, `ardupilot`, `com`, `cuav`, `mppt`) plus named DSDL constants.
  - Implements DroneCAN Chapter 4.2 UDP packet framing (`MAGIC 0x2934` + CRC-16-CCITT-FALSE) and timestamped bridge envelopes (`0x2935`).
- **Pre-compressed single-file flash output (`dist/index.html.gz`, ~87 KiB):**
  - SFWA-branded UI aligned with [sfwa-qa.e76.ch](https://sfwa-qa.e76.ch) (`#FF8000` Signal Orange, `#242620` Charcoal, light/dark themes, zero external font/CDN dependencies).
  - Inlines CSS, bundled JS, DSDL constants, and the base64 WASM archive into `dist/index.html`, pre-compressed to `dist/index.html.gz` and exported as a C byte array in `dist/web_assets.h`.
- **PyDroneCAN GUI feature parity in the browser:**
  - **Bus Monitor & Packet Dissector:** Live CAN frame and reassembled transfer sniffer with encoded UDP/CAN breakdown, YAML decoded view, and side-by-side **`sfwa-dronecan` vs `libcanard` codec comparison**.
  - **Nodes, Parameters & Bridge Control:** Online node monitor (`NodeStatus` + automatic `GetNodeInfo`), remote parameter editor (`param.GetSet` / `ExecuteOpcode`), `RestartNode`, `LogMessage` console, dynamic node ID allocation table, and runtime bridge role config (`allocator` / `static` / `dynamic`).
  - **Remote Firmware Updates:** Built-in browser `uavcan.protocol.file.{GetInfo,Read}` file server and `BeginFirmwareUpdate` workflow with live progress bar and transfer log.
  - **Traffic Injector:** Schema-driven field editor + raw JSON editor + live wire/UDP preview for all 147 DSDL types, single-shot or multi-job periodic transmit.
  - **LocalStorage Capture, Filtered Export & Replay:** Automatic `localStorage` capture ring buffer, filtered download (`.ndjson` / `.json`) by time range, node range/list, and traffic type/DTID, plus upload & timed replay (`0.25×`–`Burst`, offline sniffer playback or bus TX injection).
  - **Real-Time Signal Plotter & Offline Demo Bus:** Plot any numeric DSDL field live; test the entire stack offline via the built-in WASM Demo Bus simulator.

## Quick Start

### 1. Build WASM and Pre-Compressed Web Assets

Requires Python 3 and a `wasm32`-capable `clang` (automatically detects `../.toolchains/wasi-sdk/bin/clang`, or set `WASM_CLANG`):

```bash
python3 tools/build_web.py
```

Outputs:
- `dist/index.html` — self-contained HTML with inlined WASM
- `dist/index.html.gz` — gzip level-9 pre-compressed asset for ESP32-C3 flash
- `dist/web_assets.h` — C header (`twai_web_index_html_gz[]`, `twai_web_index_html_gz_len`, `TWAI_WEB_INDEX_ETAG`)

### 2. Run Locally Against DroneCAN UDP Multicast (`mcast:0`) or Simulator

```bash
# Serve dist/index.html.gz (Content-Encoding: gzip) and bridge 239.65.82.0:57732 <-> /ws
python3 tools/dev_bridge.py --port 8080 --mcast 0

# Or run without CAN hardware / multicast using the simulated bus:
python3 tools/dev_bridge.py --port 8080 --no-mcast --sim
```

Open `http://127.0.0.1:8080/` (or append `?demo=1` for the full multi-node in-browser Demo Bus).

### 3. Run Automated Tests

```bash
node tests/test_wasm_codecs.mjs
node tests/test_capture_and_protocol.mjs
```

## Browser Transport Note

Standard web browsers cannot open raw UDP sockets or join IPv4 multicast groups (`239.65.82.B:57732`) from an `http://<bridge-ip>/` page, including from inside WebAssembly. Native DroneCAN clients (`pydronecan` `mcast:0`, ArduPilot, DroneCAN GUI Tool) speak Chapter 4.2 UDP multicast directly over the bridge's WiFi or USB CDC network interface, while the embedded HTTP server exposes a thin binary WebSocket endpoint (`/ws`) on port 80 carrying the exact same DroneCAN UDP packets (`0x2934` / timestamped `0x2935`). See [docs/protocol.md](docs/protocol.md) for the complete specification.
