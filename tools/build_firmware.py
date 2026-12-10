#!/usr/bin/env python3
"""Build and verify the SFWA TWAI-Bridge ESP32-C3 firmware (mucore + lwIP + sfwa-dronecan).

Produces in build/firmware/ (by default):
  - twai_bridge.elf      RV32IMC ELF with debug symbols & memory map
  - twai_bridge.bin      ESP32-C3 Direct Boot binary (flash offset 0x0)
  - twai_bridge_e9.bin   ESP-IDF 0xE9 image verified with mucore/tools/esp_image.py
"""
from __future__ import annotations

import argparse
import os
from pathlib import Path
import shutil
import subprocess
import sys

ROOT = Path(__file__).resolve().parent.parent


def locate_riscv_bin() -> Path | None:
    if shutil.which("riscv32-esp-elf-g++"):
        return Path(shutil.which("riscv32-esp-elf-g++")).parent
    for base in (ROOT.parent / "toolchains", ROOT / "toolchains"):
        if base.is_dir():
            cands = sorted(base.glob("riscv32-esp-elf-*/bin"), reverse=True)
            cands.append(base / "riscv32-esp-elf" / "bin")
            for cand in cands:
                if (cand / "riscv32-esp-elf-g++").is_file():
                    return cand
    return None


def locate_mucore(explicit: Path | None) -> Path:
    if explicit:
        return explicit.resolve()
    for cand in (ROOT / "third_party" / "mucore", ROOT.parent / "mucore"):
        if (cand / "CMakeLists.txt").is_file():
            return cand.resolve()
    raise SystemExit("Could not locate thiemar/mucore; pass --mucore-dir")


def locate_lwip(explicit: Path | None) -> Path:
    if explicit:
        return explicit.resolve()
    for cand in (ROOT / "third_party" / "lwip", ROOT.parent / "ardupilot" / "modules" / "lwip"):
        if (cand / "src" / "core" / "init.c").is_file():
            return cand.resolve()
    raise SystemExit("Could not locate lwIP; pass --lwip-dir")


def locate_cmake(explicit: str | None = None) -> str:
    if explicit:
        return explicit
    found = shutil.which("cmake")
    if found:
        return found
    for cand in (
        ROOT / ".venv" / "bin" / "cmake",
        ROOT.parent / "e76" / ".venv" / "bin" / "cmake",
        ROOT.parent / "ukf" / ".venv" / "bin" / "cmake",
    ):
        if cand.is_file():
            return str(cand)
    raise SystemExit("cmake not found on PATH; pass --cmake /path/to/cmake")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--build-dir", type=Path, default=ROOT / "build" / "firmware")
    parser.add_argument("--mucore-dir", type=Path, default=None)
    parser.add_argument("--lwip-dir", type=Path, default=None)
    parser.add_argument("--cmake", default=None)
    parser.add_argument("--board", default="xiao-esp32c3")
    parser.add_argument("--can-tx", default=None)
    parser.add_argument("--can-rx", default=None)
    parser.add_argument("--can-silent", default=None)
    args = parser.parse_args()

    tc_bin = locate_riscv_bin()
    if tc_bin is None:
        raise SystemExit("riscv32-esp-elf-g++ not found in PATH or ../toolchains")
    cmake = locate_cmake(args.cmake)

    mucore_dir = locate_mucore(args.mucore_dir)
    lwip_dir = locate_lwip(args.lwip_dir)

    if not (ROOT / "dist" / "web_assets.h").is_file():
        subprocess.run([sys.executable, str(ROOT / "tools" / "build_web.py")], check=True)

    env = dict(os.environ)
    env["PATH"] = f"{tc_bin}:{env.get('PATH', '')}"

    cfg_cmd = [
        cmake,
        "-S", str(ROOT / "firmware"),
        "-B", str(args.build_dir),
        f"-DCMAKE_TOOLCHAIN_FILE={mucore_dir / 'cmake' / 'riscv32-esp-elf.cmake'}",
        f"-DMUCORE_DIR={mucore_dir}",
        f"-DLWIP_DIR={lwip_dir}",
        f"-DTWAI_BOARD={args.board}",
    ]
    if args.can_tx is not None:
        cfg_cmd.append(f"-DTWAI_PIN_CAN_TX={args.can_tx}")
    if args.can_rx is not None:
        cfg_cmd.append(f"-DTWAI_PIN_CAN_RX={args.can_rx}")
    if args.can_silent is not None:
        cfg_cmd.append(f"-DTWAI_PIN_CAN_SILENT={args.can_silent}")

    subprocess.run(cfg_cmd, check=True, env=env)
    subprocess.run([cmake, "--build", str(args.build_dir), "-j4"], check=True, env=env)

    elf = args.build_dir / "twai_bridge.elf"
    direct_bin = args.build_dir / "twai_bridge.bin"
    e9_bin = args.build_dir / "twai_bridge_e9.bin"
    esp_image = mucore_dir / "tools" / "esp_image.py"
    subprocess.run([sys.executable, str(esp_image), "pack", str(elf), "-o", str(e9_bin)], check=True)
    subprocess.run([sys.executable, str(esp_image), "verify-e9", str(e9_bin)], check=True)

    print(
        f"Built ESP32-C3 firmware ({args.board}): "
        f"direct={direct_bin.stat().st_size:,} B, e9={e9_bin.stat().st_size:,} B"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
