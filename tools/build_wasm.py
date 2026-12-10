#!/usr/bin/env python3
"""Compile the standalone zero-import dual-codec WASM module (sfwa-dronecan + libcanard)."""
from __future__ import annotations

import argparse
import gzip
import os
from pathlib import Path
import shutil
import subprocess
import sys

ROOT = Path(__file__).resolve().parent.parent


def find_wasm_clang() -> Path:
    env = os.environ.get("WASM_CLANG")
    if env:
        p = Path(env)
        if p.is_file():
            return p
    candidates = [
        ROOT.parent / ".toolchains" / "wasi-sdk" / "bin" / "clang",
        Path("/opt/wasi-sdk/bin/clang"),
    ]
    for c in candidates:
        if c.is_file():
            return c
    which = shutil.which("clang")
    if which:
        return Path(which)
    raise SystemExit(
        "No wasm32-capable clang found. Set WASM_CLANG or install wasi-sdk."
    )


def build_wasm(out_dir: Path, extra_dsdl: list[Path] | None = None) -> Path:
    out_dir.mkdir(parents=True, exist_ok=True)
    gen_cmd = [sys.executable, str(ROOT / "tools" / "gen_schema.py"), "--out-dir", str(out_dir)]
    for d in extra_dsdl or []:
        gen_cmd.extend(["--extra-dsdl", str(d)])
    subprocess.run(gen_cmd, check=True)

    clang = find_wasm_clang()
    out_wasm = out_dir / "twai_bridge.wasm"
    sources = [
        ROOT / "wasm" / "libc_mini.c",
        ROOT / "wasm" / "canard_codec.c",
        ROOT / "wasm" / "twai_wasm.c",
        ROOT / "third_party" / "sfwa-dronecan" / "core" / "dc_bits.c",
        ROOT / "third_party" / "sfwa-dronecan" / "core" / "dc_float16.c",
        ROOT / "third_party" / "sfwa-dronecan" / "core" / "dc_schema.c",
        ROOT / "third_party" / "sfwa-dronecan" / "core" / "dc_interp.c",
        ROOT / "third_party" / "sfwa-dronecan" / "core" / "dc_node.c",
        ROOT / "third_party" / "libcanard" / "canard.c",
    ]
    cmd = [
        str(clang),
        "--target=wasm32",
        "-Os",
        "-std=c11",
        "-Wall",
        "-Wextra",
        "-Wno-unused-function",
        "-nostdlib",
        "-fno-builtin",
        "-DCANARD_ENABLE_CANFD=1",
        "-DCANARD_ENABLE_TAO_OPTION=1",
        "-DDC_FRAME_CLASSIC=1",
        "-DDC_FRAME_FD=1",
        "-DDC_FEATURE_INTERPRETER=1",
        "-DDC_FEATURE_VALUES=1",
        "-DDC_FEATURE_DYNAMIC=1",
        f"-I{ROOT / 'wasm' / 'freestanding_inc'}",
        f"-I{out_dir}",
        f"-I{ROOT / 'wasm'}",
        f"-I{ROOT / 'third_party' / 'sfwa-dronecan' / 'core'}",
        f"-I{ROOT / 'third_party' / 'libcanard'}",
        "-Wl,--no-entry",
        "-Wl,--export-dynamic",
        "-Wl,--gc-sections",
        "-Wl,--strip-all",
        "-Wl,--initial-memory=2097152",
        "-Wl,--max-memory=8388608",
        *(str(s) for s in sources),
        "-o",
        str(out_wasm),
    ]
    subprocess.run(cmd, check=True)
    raw = out_wasm.read_bytes()
    gz = gzip.compress(raw, compresslevel=9)
    print(f"Built {out_wasm}: {len(raw)} B raw, {len(gz)} B gzipped (clang: {clang})")
    return out_wasm


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out-dir", type=Path, default=ROOT / "build")
    parser.add_argument("--extra-dsdl", type=Path, action="append", default=[])
    args = parser.parse_args()
    build_wasm(args.out_dir, args.extra_dsdl)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
