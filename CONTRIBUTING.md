# Contributing to TWAI-Bridge

Thank you for helping. A contribution needs three things, and the maintainers
handle versioning and releases:

1. **A clear explanation** in the pull request: what changes, why, and how it
   was verified (host tests and, for firmware/RF/CAN changes, real ESP32-C3
   hardware if available).
2. **Regression coverage** that fits the change:
   - Web GUI / WASM / protocol changes: add assertions to
     `tests/test_wasm_codecs.mjs` or `tests/test_capture_and_protocol.mjs`.
   - Firmware protocol / Wi-Fi / DHCP / HTTP / WebSocket changes: add host
     tests to `firmware/tests/test_firmware_core.cpp` or
     `firmware/tests/test_net_stack_dhcp.cpp`.
3. **Documentation** for user-visible changes: update [README.md](README.md) or
   [docs/protocol.md](docs/protocol.md) as appropriate.

The pull request template asks for a one-line changelog entry and a
compatibility guess. You do not need to edit [CHANGELOG.md](CHANGELOG.md) or
bump [firmware/include/version.hpp](firmware/include/version.hpp); the
maintainers classify changes and cut releases following
[RELEASING.md](RELEASING.md).

## Build and test locally

```sh
# 1. Build WASM + pre-compressed Web GUI assets and run JS/WASM tests
python3 tools/build_web.py
node tests/test_wasm_codecs.mjs
node tests/test_capture_and_protocol.mjs

# 2. Build ESP32-C3 firmware (requires riscv32-esp-elf, mucore, lwIP)
python3 tools/build_firmware.py
```

CI runs the full web build, JS/WASM tests, C++ host unit & lwIP integration
tests (under ASan + UBSan), version-consistency check, and ESP32-C3 firmware
build on every pull request.
