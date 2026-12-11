// Part of SFWA TWAI-Bridge. Distributed under the MIT licence: see LICENSE.
#pragma once

/*
 * Firmware and Web GUI version under Semantic Versioning (https://semver.org).
 * RELEASING.md defines the compatibility contract and release process.
 *
 * This header is the single source of truth for the version across CMake,
 * firmware status JSON, the bundled Web GUI footer, and release artifacts.
 * TWAI_BRIDGE_VERSION_PRERELEASE is "" in a release and otherwise names the
 * pre-release identifier (e.g. "rc.1"); once development resumes after a
 * release, the first subsequent change on `main` advances the version to the
 * next planned release with "dev".
 */
#define TWAI_BRIDGE_VERSION_MAJOR 0
#define TWAI_BRIDGE_VERSION_MINOR 1
#define TWAI_BRIDGE_VERSION_PATCH 0
#define TWAI_BRIDGE_VERSION_PRERELEASE ""
#define TWAI_BRIDGE_VERSION_STRING "0.1.0"

#define TWAI_BRIDGE_VERSION                                           \
  (TWAI_BRIDGE_VERSION_MAJOR * 10000 + TWAI_BRIDGE_VERSION_MINOR * 100 + \
   TWAI_BRIDGE_VERSION_PATCH)
