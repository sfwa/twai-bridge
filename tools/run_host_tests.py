#!/usr/bin/env python3
"""Compile and execute the native host C++17 firmware test suites:
  1. firmware/tests/test_firmware_core.cpp  (wire, config, WifiAp<->WifiSta, DHCP, HTTP/WS, Serial, DroneCAN)
  2. firmware/tests/test_net_stack_dhcp.cpp (end-to-end WifiSta<->WifiAp<->lwIP DHCP/ARP/ICMP/HTTP/WS)
"""
from __future__ import annotations

import argparse
import os
from pathlib import Path
import shutil
import subprocess
import sys

ROOT = Path(__file__).resolve().parent.parent

LWIP_CORE_SRCS = [
    "src/core/init.c",
    "src/core/def.c",
    "src/core/inet_chksum.c",
    "src/core/ip.c",
    "src/core/mem.c",
    "src/core/memp.c",
    "src/core/netif.c",
    "src/core/pbuf.c",
    "src/core/sys.c",
    "src/core/tcp.c",
    "src/core/tcp_in.c",
    "src/core/tcp_out.c",
    "src/core/timeouts.c",
    "src/core/udp.c",
    "src/core/ipv4/etharp.c",
    "src/core/ipv4/icmp.c",
    "src/core/ipv4/igmp.c",
    "src/core/ipv4/ip4.c",
    "src/core/ipv4/ip4_addr.c",
    "src/core/ipv4/ip4_frag.c",
    "src/netif/ethernet.c",
]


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
    for cand in (
        ROOT / "third_party" / "lwip",
        ROOT.parent / "ardupilot" / "modules" / "lwip",
    ):
        if (cand / "src" / "core" / "init.c").is_file():
            return cand.resolve()
    raise SystemExit("Could not locate lwIP 2.2.x; pass --lwip-dir")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mucore-dir", type=Path, default=None)
    parser.add_argument("--lwip-dir", type=Path, default=None)
    parser.add_argument("--build-dir", type=Path, default=ROOT / "build" / "host-tests")
    parser.add_argument("--cc", default=os.environ.get("CC", "cc"))
    parser.add_argument("--cxx", default=os.environ.get("CXX", "c++"))
    parser.add_argument("--asan", action="store_true", help="Enable ASan + UBSan")
    args = parser.parse_args()

    mucore = locate_mucore(args.mucore_dir)
    lwip = locate_lwip(args.lwip_dir)

    if not (ROOT / "dist" / "web_assets.h").is_file():
        subprocess.run([sys.executable, str(ROOT / "tools" / "build_web.py")], check=True)

    obj_dir = args.build_dir / "obj"
    if obj_dir.exists():
        shutil.rmtree(obj_dir)
    obj_dir.mkdir(parents=True, exist_ok=True)

    san_flags = (
        ["-fsanitize=address,undefined", "-fno-sanitize-recover=undefined", "-fno-omit-frame-pointer"]
        if args.asan
        else []
    )
    fw_inc = [
        f"-I{ROOT / 'firmware' / 'include'}",
        f"-I{ROOT / 'firmware' / 'src'}",
        f"-I{ROOT / 'dist'}",
        f"-I{mucore / 'src'}",
    ]
    dc_inc = [f"-I{ROOT / 'third_party' / 'sfwa-dronecan' / 'core'}"]
    dc_defs = [
        "-DDC_FRAME_CLASSIC=1",
        "-DDC_FRAME_FD=0",
        "-DDC_FEATURE_INTERPRETER=0",
        "-DDC_FEATURE_VALUES=0",
        "-DDC_FEATURE_FLOAT16=0",
        "-DDC_FEATURE_WIDE=0",
        "-DDC_FEATURE_DYNAMIC=0",
    ]
    lwip_inc = [
        f"-I{ROOT / 'firmware' / 'include'}",
        f"-I{lwip / 'src' / 'include'}",
    ]

    # Compile C11 sfwa-dronecan core objects.
    dc_objs: list[str] = []
    for src_name in ("dc_bits.c", "dc_node.c"):
        src = ROOT / "third_party" / "sfwa-dronecan" / "core" / src_name
        obj = obj_dir / f"{src.stem}.o"
        subprocess.run(
            [args.cc, "-std=c11", "-O1", "-g", *san_flags, *dc_inc, *dc_defs, "-c", str(src), "-o", str(obj)],
            check=True,
        )
        dc_objs.append(str(obj))

    # 1) Core firmware unit tests
    core_bin = args.build_dir / "test_firmware_core"
    core_srcs = [
        ROOT / "firmware" / "tests" / "test_firmware_core.cpp",
        ROOT / "firmware" / "src" / "bridge_config.cpp",
        ROOT / "firmware" / "src" / "wire_protocol.cpp",
        ROOT / "firmware" / "src" / "dhcp_server.cpp",
        ROOT / "firmware" / "src" / "http_ws_codec.cpp",
        ROOT / "firmware" / "src" / "wifi_ap.cpp",
        ROOT / "firmware" / "src" / "dronecan_node.cpp",
        ROOT / "firmware" / "src" / "serial_bridge.cpp",
        mucore / "src" / "mucore" / "core" / "crc.cpp",
        mucore / "src" / "mucore" / "wifi" / "sta.cpp",
        mucore / "src" / "mucore" / "wifi" / "crypto.cpp",
        mucore / "src" / "mucore" / "wifi" / "frame.cpp",
    ]
    subprocess.run(
        [
            args.cxx,
            "-std=c++17",
            "-O1",
            "-g",
            "-Wall",
            "-Wextra",
            *san_flags,
            *fw_inc,
            *dc_inc,
            *dc_defs,
            *(str(s) for s in core_srcs),
            *dc_objs,
            "-o",
            str(core_bin),
        ],
        check=True,
    )
    subprocess.run([str(core_bin)], check=True)

    # Compile C11 lwIP 2.2.x objects.
    lwip_objs: list[str] = []
    for rel in LWIP_CORE_SRCS:
        src = lwip / rel
        obj = obj_dir / f"lwip_{src.stem}.o"
        subprocess.run(
            [args.cc, "-std=c11", "-O1", "-g", *san_flags, *lwip_inc, "-c", str(src), "-o", str(obj)],
            check=True,
        )
        lwip_objs.append(str(obj))

    # 2) End-to-end WifiSta <-> WifiAp <-> lwIP DHCP/ARP/ICMP/HTTP/WebSocket test
    net_bin = args.build_dir / "test_net_stack_dhcp"
    net_srcs = [
        ROOT / "firmware" / "tests" / "test_net_stack_dhcp.cpp",
        ROOT / "firmware" / "src" / "wifi_ap.cpp",
        ROOT / "firmware" / "src" / "net_stack.cpp",
        ROOT / "firmware" / "src" / "dhcp_server.cpp",
        ROOT / "firmware" / "src" / "http_ws_codec.cpp",
        ROOT / "firmware" / "src" / "http_ws_server.cpp",
        ROOT / "firmware" / "src" / "udp_dronecan.cpp",
        ROOT / "firmware" / "src" / "lwip_sys.cpp",
        ROOT / "firmware" / "src" / "wire_protocol.cpp",
        mucore / "src" / "mucore" / "wifi" / "sta.cpp",
        mucore / "src" / "mucore" / "wifi" / "crypto.cpp",
        mucore / "src" / "mucore" / "wifi" / "frame.cpp",
    ]
    subprocess.run(
        [
            args.cxx,
            "-std=c++17",
            "-O1",
            "-g",
            "-Wall",
            "-Wextra",
            *san_flags,
            *fw_inc,
            f"-I{lwip / 'src' / 'include'}",
            *(str(s) for s in net_srcs),
            *lwip_objs,
            "-o",
            str(net_bin),
        ],
        check=True,
    )
    subprocess.run([str(net_bin)], check=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
