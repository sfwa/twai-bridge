# Changelog

User-facing changes to TWAI-Bridge, newest first. Each release has a section
named for its version; [RELEASING.md](RELEASING.md) says what a version
promises and how releases are built and published. Changes on `main` that are
not yet released are under **Unreleased**.

Sections within a release: **Added**, **Changed**, **Deprecated**, **Removed**,
and **Fixed**.

## [Unreleased]

### Added

- Bare-metal ESP32-C3 (RV32IMC) firmware built on `thiemar/mucore`, `lwIP 2.2.0`
  (`NO_SYS=1`), and `sfwa-dronecan` C11 core — zero FreeRTOS, zero heap outside
  lwIP's static pools.
- Zero-heap IEEE 802.11g WPA2-PSK CCMP SoftAP (`twai-bridge XXXXXX` /
  `twai-xxxxxx` default credentials derived from eFuse MAC, persisted in SPI
  flash) with Power-Save buffering, TIM bitmap advertisement, `PS-Poll` /
  `More Data` handling, and L2 retry with automatic rate fallback
  (`24 -> 12 -> 6 Mbps`).
- Embedded DHCPv4 server (`10.65.82.1/24`, pool `10.65.82.128-192`), zero-copy
  flash-streaming HTTP/1.1 + RFC 6455 WebSocket server on `10.65.82.1:80`,
  DroneCAN Chapter 4.2 UDP multicast bridge (`239.65.82.0:57732`), and
  COBS-framed USB Serial/JTAG WebSerial bridge.
- Native DroneCAN node (`NodeStatus`, `GetNodeInfo`, runtime-selectable
  centralized allocator / static / dynamic client modes) and passive TWAI
  autobaud (`1M / 500k / 250k / 125k`).
- Self-contained `sfwa-dronecan` WebAssembly Web GUI (~112 KiB gzipped in XIP
  flash and hosted at `https://twai-bridge.e76.ch`) with Bus Monitor & Packet
  Dissector, Node Inspector & Parameter Editor, Multi-Chart Real-Time Plotter,
  Traffic Injector, Remote Firmware Update, Log Messages, Bridge Configuration,
  and IndexedDB-backed Capture & Replay.
- Single-source version header (`firmware/include/version.hpp`), `CITATION.cff`,
  `RELEASING.md`, `CONTRIBUTING.md`, CI workflow, and automated GitHub Release
  workflow publishing verified ESP32-C3 binaries, Web GUI assets, and
  `SHA256SUMS.txt`.
