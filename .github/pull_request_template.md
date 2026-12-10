## What and why

<!-- What does this change, why, and how did you verify it (host tests / ESP32-C3 hardware)? -->

## Changelog entry

<!--
One line for CHANGELOG.md, written for a user of TWAI-Bridge, or "None" for an
internal change (tests, CI, refactoring). The maintainers edit and place it.
-->

## Compatibility

<!--
Your best guess; the maintainers make the final classification (RELEASING.md).
-->

- [ ] No user-visible change
- [ ] Compatible fix or improvement (patch)
- [ ] Compatible addition or deprecation (minor)
- [ ] Breaking wire, config-schema, or flash-layout change (major)

## Checks

- [ ] `node tests/test_wasm_codecs.mjs` and `node tests/test_capture_and_protocol.mjs` pass
- [ ] Firmware host tests (`test_firmware_core`, `test_net_stack_dhcp`) pass
- [ ] ESP32-C3 firmware builds cleanly (`python3 tools/build_firmware.py`)
- [ ] User-visible changes are documented in `README.md` or `docs/protocol.md`
