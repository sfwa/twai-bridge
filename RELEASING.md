# Releases and compatibility

TWAI-Bridge follows [Semantic Versioning](https://semver.org), sharing the same
release discipline as [sfwa/ukf](https://github.com/sfwa/ukf/blob/master/RELEASING.md)
and [sfwa/nmpc](https://github.com/sfwa/nmpc/blob/master/RELEASING.md). This
file states what a version number promises, what is and is not covered, and how
a release is cut and published. [CONTRIBUTING.md](CONTRIBUTING.md) covers what a
pull request needs, and user-facing changes are recorded in
[CHANGELOG.md](CHANGELOG.md).

## The compatibility contract

Starting with `1.0.0`, the maintainers support the interfaces and behaviours
below across a major version. During `0.x`, minor releases (`0.Y.0`) may change
wire formats or configuration keys while the bridge firmware and Web GUI are
converging; breaking changes are still called out in [CHANGELOG.md](CHANGELOG.md).

### Covered

- **Wire protocols** ([docs/protocol.md](docs/protocol.md)):
  - DroneCAN Chapter 4.2 UDP multicast framing (`0x2934` on `239.65.82.<bus>:57732`).
  - WebSocket (`/ws`) and WebSerial (COBS + `0x00`) binary CAN envelope
    (`0x2935` header + inner `0x2934` payload) and JSON control/status schema
    (`get_status`, `set_config`, `status`).
  - HTTP REST endpoints (`GET /`, `GET /api/status`, `POST /api/config`,
    `GET /ws`).
  - Capture vector file format (`twai-bridge-capture-v1` NDJSON/JSON).
- **Default network & flash layout**:
  - SoftAP IPv4 (`10.65.82.1/24`), DHCP pool (`10.65.82.128–192`), MAC-derived
    default SSID (`twai-bridge XXXXXX`), and hardware-TRNG first-boot WPA2
    passphrase (`xxxx-xxxx-xxxx`, revealed over USB Serial only).
  - Direct Boot flash offset (`0x0`) and persistent SPI flash config schema
    (`BridgeConfig` CRC-verified ping-pong store — upgrades preserve saved AP
    and DroneCAN settings within a major version).
- **Build & board configuration**:
  - CMake pinout options (`TWAI_BOARD`, `TWAI_PIN_CAN_TX`, `TWAI_PIN_CAN_RX`,
    `TWAI_PIN_CAN_SILENT`, `TWAI_HAS_CAN_SILENT_PIN`,
    `TWAI_CAN_SILENT_ACTIVE_HIGH`, `TWAI_BOARD_CONFIG_HEADER`).
  - Version macros in [firmware/include/version.hpp](firmware/include/version.hpp).
- **Supported configurations**, below.

### Not covered

- Internal firmware C++ classes (`WifiAp`, `NetStack`, `HttpWsServer`,
  `DhcpServerCore`, `DroneCanBridgeNode`, `SerialBridge`) and internal JS
  modules under `web/`.
- Diagnostic counters under `stats` in the JSON status payload (new counters may
  be added in patch or minor releases; existing ones are best-effort
  diagnostics).
- Flash/RAM footprint to the exact byte (checked against ESP32-C3 hardware
  limits and reported in CI, not frozen).

### Supported configurations

What CI builds and tests is what is supported.

| | Supported |
| --- | --- |
| Firmware target | ESP32-C3 (RV32IMC), default pinout for Seeed Studio XIAO ESP32-C3 (`TX=GPIO6`, `RX=GPIO7`, `SILENT/RS=GPIO5`) |
| Firmware toolchain | Espressif `riscv32-esp-elf` GCC 15.2.0 (`esp-15.2.0_20251204`) |
| Firmware dependencies | `thiemar/mucore` (`feat/esp32c3-hal-and-wifi`), `lwIP 2.2.0` (`NO_SYS=1`), bundled `sfwa-dronecan` C11 core |
| Web / WASM toolchain | `clang --target=wasm32` (LLVM 18+), Python 3.12, Node.js 22+ |
| Browsers | Chromium (Wi-Fi WebSocket + USB WebSerial), Safari / Firefox (Wi-Fi WebSocket) |
| Host test compilers | Clang / GCC (C++17, ASan + UBSan) on Ubuntu 24.04 |

## What each part of the version means

| Release | Policy | Example |
| --- | --- | --- |
| **Patch: `X.Y.1`** | Compatible bug fixes, RF/TCP reliability improvements, and UI polish | Fix Wi-Fi Power Save buffering; improve plotter scaling; fix a DSDL UI edge case |
| **Minor: `X.1.0`** | Compatible features, new board presets, new optional JSON status/config fields | Add a new board target binary; add a new UI analysis tool; add optional config keys with backwards-compatible defaults |
| **Major: `2.0.0`** | Incompatible wire, config-schema, or CLI/flash-layout changes | Change the `0x2935` envelope format; break SPI flash config compatibility; drop a supported target |

## Cadence and branches

- Patch releases follow when fixes are ready. Minor releases ship when a
  coherent set of features is complete and hardware-verified.
- `main` holds the next release. Once development resumes after a release, the
  first subsequent change on `main` sets `TWAI_BRIDGE_VERSION_PRERELEASE` to
  `"dev"` and advances the version to the next planned release (e.g.
  `0.2.0-dev`), so development builds are never mistaken for a tagged release
  without introducing an immediate post-release version-bump commit.
- When a fix must ship without what is on `main`, cut a maintenance branch
  `release/X.Y` from tag `vX.Y.Z` and cherry-pick the fix.

## Release gates

A release candidate or release is cut from a commit on which all of these pass:

- [CI workflow](.github/workflows/ci.yml):
  - version synchronization check (`version.hpp`, `CITATION.cff`, `CMakeLists.txt`, `CHANGELOG.md`);
  - WASM + Web bundle build (`tools/build_web.py`) and all Node.js codec / capture / protocol tests (`tests/test_wasm_codecs.mjs`, `tests/test_capture_and_protocol.mjs`);
  - C++ host unit tests (`firmware/tests/test_firmware_core.cpp`) and end-to-end `WifiSta <-> WifiAp <-> lwIP` DHCP/ARP/ICMP/HTTP/WebSocket tests (`firmware/tests/test_net_stack_dhcp.cpp`) under ASan + UBSan;
  - ESP32-C3 (`xiao-esp32c3`) Direct Boot firmware build verifying no double-precision libcalls, valid fault vectors, and DRAM/IRAM headroom;
- real-hardware smoke test on a Seeed Studio XIAO ESP32-C3: Wi-Fi SoftAP
  association, DHCP lease, full `http://10.65.82.1/` load, WebSocket status, and
  USB Serial/JTAG status.

## Making a release

1. Verify the release gates above on the commit to release.
2. In one pull request:
   - update [firmware/include/version.hpp](firmware/include/version.hpp): set
     `TWAI_BRIDGE_VERSION_MAJOR`, `_MINOR`, `_PATCH`,
     `TWAI_BRIDGE_VERSION_PRERELEASE` (`"rc.1"` for a candidate, `""` for a
     release), and `TWAI_BRIDGE_VERSION_STRING` to match;
   - update `version:` in [CITATION.cff](CITATION.cff) to the exact same string;
   - rebuild the pre-compressed web assets with `python3 tools/build_web.py` so
     `dist/` embeds the release version;
   - rename `## [Unreleased]` in [CHANGELOG.md](CHANGELOG.md) to
     `## [X.Y.Z] - YYYY-MM-DD` (or `X.Y.Z-rc.N`) and open a new empty
     `## [Unreleased]` section above it;
   - check that [README.md](README.md) matches this release.
3. After it merges, create an annotated tag and push it:

   ```sh
   git tag -a vX.Y.Z -m "TWAI-Bridge X.Y.Z"
   git push origin vX.Y.Z
   ```

   Pushing `v*` triggers both [ci.yml](.github/workflows/ci.yml) and
   [release.yml](.github/workflows/release.yml), which verify that the tag,
   `version.hpp`, `CITATION.cff`, and `CHANGELOG.md` agree, run the full test
   suite, build the release ESP32-C3 binary and Web GUI bundle, compute
   `SHA256SUMS.txt`, and create the GitHub Release with all assets attached
   (marking `-rc` / `-dev` tags as pre-releases).
4. Review the published GitHub Release notes (refine from the `CHANGELOG.md`
   section using the template below, add hardware verification notes and
   known limitations).
5. Leave `main` at the released version until the first subsequent change; that
   change advances [firmware/include/version.hpp](firmware/include/version.hpp)
   and [CITATION.cff](CITATION.cff) to the next planned version with
   `TWAI_BRIDGE_VERSION_PRERELEASE "dev"`.

A published tag is never moved, deleted and re-created, or force-pushed. A
mistake in a release is fixed by the next release.

### Release notes template

```markdown
## TWAI-Bridge X.Y.Z

One paragraph: what this release is for and who should upgrade.

### Changes
(From CHANGELOG.md.)

### Release assets
- `twai-bridge-xiao-esp32c3-vX.Y.Z.bin` — ESP32-C3 Direct Boot image (flash at `0x0`)
- `twai-bridge-xiao-esp32c3-vX.Y.Z.elf` — RV32IMC ELF with debug symbols
- `twai-bridge-web-vX.Y.Z.html` / `.html.gz` — standalone Web GUI bundle
- `SHA256SUMS.txt` — SHA-256 checksums for all artifacts

### Hardware verification
- Board, transceiver, client OS/browser, and bus tests performed.

### Known limitations

### Contributors
Thanks to @... for ...
```
