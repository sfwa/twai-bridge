#!/usr/bin/env python3
"""Local HTTP + WebSocket + DroneCAN Chapter 4.2 UDP Multicast development bridge.

Mirrors the upcoming ESP32-C3 flash HTTP server and WebSocket stream so the
pre-compressed Web GUI (`dist/index.html.gz`) can be tested against:
  - Live DroneCAN UDP multicast (`mcast:0` -> 239.65.82.0:57732), and/or
  - Built-in simulated DroneCAN nodes (`--sim`).

Zero external Python dependencies (standard library only).
"""
from __future__ import annotations

import argparse
import base64
import gzip
import hashlib
import json
import os
from pathlib import Path
import select
import socket
import struct
import threading
import time

ROOT = Path(__file__).resolve().parent.parent

MCAST_BASE = "239.65.82"
MCAST_PORT = 57732
MCAST_MAGIC = 0x2934
BRIDGE_TS_MAGIC = 0x2935
WS_GUID = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"


def crc16_ccitt_false(data: bytes, seed: int = 0xFFFF) -> int:
    crc = seed & 0xFFFF
    for b in data:
        crc ^= (b << 8) & 0xFFFF
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if (crc & 0x8000) else ((crc << 1) & 0xFFFF)
    return crc


def pack_dronecan_udp(can_id: int, data: bytes, extended: bool = True, canfd: bool = False) -> bytes:
    flags = 0x0001 if canfd else 0
    msg_id = (can_id & 0x1FFFFFFF) | ((1 << 31) if extended else 0)
    body = struct.pack("<HI", flags, msg_id) + data
    return struct.pack("<HH", MCAST_MAGIC, crc16_ccitt_false(body)) + body


def wrap_timestamped(udp_pkt: bytes, ts_us: int | None = None, is_tx: bool = False, iface: int = 0) -> bytes:
    if ts_us is None:
        ts_us = int(time.time() * 1_000_000)
    meta = ((1 << 7) if is_tx else 0) | (iface & 0x7F)
    return struct.pack("<HBBQ", BRIDGE_TS_MAGIC, meta, 0, ts_us) + udp_pkt


def unwrap_ws_envelope(env: bytes, allow_canfd: bool = False) -> tuple[bytes, int, bool, int] | None:
    """Validate a 0x2935 WebSocket envelope and return (inner_udp_pkt, ts_us, is_tx, iface)."""
    if len(env) < 22 or len(env) > 86:
        return None
    magic, meta, _reserved, ts_us = struct.unpack_from("<HBBQ", env, 0)
    if magic != BRIDGE_TS_MAGIC:
        return None
    inner = env[12:]
    inner_magic, crc, flags, msg_id = struct.unpack_from("<HHHI", inner, 0)
    if inner_magic != MCAST_MAGIC or crc != crc16_ccitt_false(inner[4:]):
        return None
    is_fd = (flags & 0x0001) != 0
    if is_fd and not allow_canfd:
        return None
    if (msg_id & (1 << 29)) != 0:
        return None
    is_ext = (msg_id & (1 << 31)) != 0
    raw_id = msg_id & 0x1FFFFFFF
    if not is_ext and raw_id > 0x7FF:
        return None
    data_len = len(inner) - 10
    if not is_fd and data_len > 8:
        return None
    return inner, ts_us, bool(meta & 0x80), meta & 0x7F


def ws_encode_frame(opcode: int, payload: bytes) -> bytes:
    n = len(payload)
    header = bytearray([0x80 | (opcode & 0x0F)])
    if n < 126:
        header.append(n)
    elif n < 65536:
        header.append(126)
        header.extend(struct.pack("!H", n))
    else:
        header.append(127)
        header.extend(struct.pack("!Q", n))
    return bytes(header) + payload


def recv_exact(sock: socket.socket, n: int) -> bytes | None:
    buf = bytearray()
    while len(buf) < n:
        chunk = sock.recv(n - len(buf))
        if not chunk:
            return None
        buf.extend(chunk)
    return bytes(buf)


def ws_read_frame(sock: socket.socket) -> tuple[int, bytes] | None:
    hdr = recv_exact(sock, 2)
    if not hdr:
        return None
    b0, b1 = hdr[0], hdr[1]
    if (b0 & 0x70) != 0:  # RSV bits must be 0
        return None
    opcode = b0 & 0x0F
    if opcode not in (0x0, 0x1, 0x2, 0x8, 0x9, 0xA):
        return None
    masked = (b1 & 0x80) != 0
    if not masked:  # RFC 6455: client->server frames must be masked
        return None
    length = b1 & 0x7F
    if length == 126:
        ext = recv_exact(sock, 2)
        if not ext:
            return None
        length = struct.unpack("!H", ext)[0]
    elif length == 127:
        ext = recv_exact(sock, 8)
        if not ext:
            return None
        length = struct.unpack("!Q", ext)[0]
    if length > 4096:
        return None
    mask_key = recv_exact(sock, 4)
    if not mask_key:
        return None
    data = recv_exact(sock, length) if length else b""
    if data is None:
        return None
    data = bytes(b ^ mask_key[i & 3] for i, b in enumerate(data))
    return opcode, data


class DevBridgeServer:
    def __init__(self, host: str, port: int, asset_gz: Path, mcast_bus: int | None, sim: bool):
        self.host = host
        self.port = port
        self.asset_gz = asset_gz
        self.asset_gz_bytes = asset_gz.read_bytes()
        self.asset_raw_bytes = gzip.decompress(self.asset_gz_bytes)
        self.etag = hashlib.sha256(self.asset_gz_bytes).hexdigest()[:16]
        self.mcast_bus = mcast_bus
        self.sim = sim

        self._lock = threading.Lock()
        self._clients: list[socket.socket] = []
        self._stop = threading.Event()
        self._mcast_out: socket.socket | None = None
        self._mcast_addr: tuple[str, int] | None = None

        self._wifi_password = "dev-local-only"
        self.config = {
            "type": "status",
            "device": "twai-bridge (dev_bridge.py)",
            "hardware": "Host Bridge / ESP32-C3 Emulator",
            "firmware_version": "0.1.0-dev",
            "ip": host,
            "dhcp_range": "10.65.82.128-10.65.82.192",
            "udp_mcast": f"{MCAST_BASE}.{mcast_bus if mcast_bus is not None else 0}:{MCAST_PORT}",
            "transport": "udp-mcast" if mcast_bus is not None else "sim-only",
            "wifi_ssid": "twai-bridge DEV001",
            "wifi_password_set": True,
            "wifi_password_visible": False,
            "can_bitrate": 1000000,
            "can_bitrate_active": 1000000,
            "can_fd": False,
            "node_mode": "static",
            "node_id": 127,
            "static_node_id": 127,
            "preferred_node_id": 0,
            "allocator_min_id": 1,
            "allocator_max_id": 125,
            "allocations": [],
            "stats": {"rx_frames": 0, "tx_frames": 0, "bus_errors": 0, "rx_drops": 0, "tx_drops": 0, "fd_rejected": 0},
        }

    def _is_allowed_origin(self, origin: str | None) -> bool:
        if not origin:
            return True
        if origin in ("https://twai-bridge.e76.ch", "https://twai-bridge.e76.ch:443"):
            return True
        allowed_hosts = {self.host, "127.0.0.1", "localhost"}
        for h in allowed_hosts:
            if origin == f"http://{h}:{self.port}":
                return True
            if self.port == 80 and origin in (f"http://{h}", f"http://{h}:80"):
                return True
        return False

    def _cors_headers(self, origin: str | None) -> str:
        if origin and self._is_allowed_origin(origin):
            return (
                f"Access-Control-Allow-Origin: {origin}\r\n"
                "Vary: Origin\r\n"
                "Access-Control-Allow-Methods: GET, POST, OPTIONS\r\n"
                "Access-Control-Allow-Headers: Content-Type\r\n"
            )
        return "Vary: Origin\r\n"

    def broadcast_ws(self, opcode: int, payload: bytes, exclude: socket.socket | None = None) -> None:
        frame = ws_encode_frame(opcode, payload)
        dead: list[socket.socket] = []
        with self._lock:
            clients = list(self._clients)
        for c in clients:
            if c is exclude:
                continue
            try:
                c.sendall(frame)
            except OSError:
                dead.append(c)
        if dead:
            with self._lock:
                for c in dead:
                    if c in self._clients:
                        self._clients.remove(c)
                    try:
                        c.close()
                    except OSError:
                        pass

    def _mcast_loop(self) -> None:
        if self.mcast_bus is None:
            return
        mcast_ip = f"{MCAST_BASE}.{self.mcast_bus}"
        self._mcast_addr = (mcast_ip, MCAST_PORT)
        try:
            rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_UDP)
            rx.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            if hasattr(socket, "SO_REUSEPORT"):
                try:
                    rx.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEPORT, 1)
                except OSError:
                    pass
            rx.bind(("", MCAST_PORT))
            if_addr = os.environ.get("SITL_MULTICAST_IF_ADDR")
            if if_addr:
                mreq = struct.pack("4s4s", socket.inet_aton(mcast_ip), socket.inet_aton(if_addr))
            else:
                mreq = struct.pack("4sl", socket.inet_aton(mcast_ip), socket.INADDR_ANY)
            rx.setsockopt(socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP, mreq)
            rx.setblocking(False)

            tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_UDP)
            tx.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_LOOP, 1)
            if if_addr:
                tx.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_IF, socket.inet_aton(if_addr))
            tx.connect(self._mcast_addr)
            myself = tx.getsockname()[:2]
            self._mcast_out = tx
        except OSError as exc:
            print(f"[mcast] Unable to join {mcast_ip}:{MCAST_PORT}: {exc} (continuing without UDP multicast)")
            return

        print(f"[mcast] Bridging DroneCAN UDP multicast {mcast_ip}:{MCAST_PORT} <-> WebSocket /ws")
        while not self._stop.is_set():
            r, _, _ = select.select([rx], [], [], 0.1)
            if not r:
                continue
            try:
                pkt, addr = rx.recvfrom(128)
            except OSError:
                continue
            if addr[:2] == myself:
                continue
            if len(pkt) >= 10 and struct.unpack_from("<H", pkt, 0)[0] == MCAST_MAGIC:
                self.config["stats"]["rx_frames"] += 1
                self.broadcast_ws(0x2, wrap_timestamped(pkt, is_tx=False))

    def _sim_loop(self) -> None:
        if not self.sim:
            return
        uptime = 10
        tid = 0
        print("[sim] Publishing simulated DroneCAN NodeStatus (#42) over /ws")
        while not self._stop.is_set():
            # uavcan.protocol.NodeStatus (DTID 341 = 0x0155), pri=24, src=42 -> 0x1801552A
            can_id = (24 << 24) | (341 << 8) | 42
            tail = 0xC0 | (tid & 0x1F)
            payload = struct.pack("<IBHB", uptime, 0, 0x0000, tail)
            udp = pack_dronecan_udp(can_id, payload, extended=True, canfd=False)
            self.config["stats"]["rx_frames"] += 1
            self.broadcast_ws(0x2, wrap_timestamped(udp, is_tx=False))
            uptime += 1
            tid = (tid + 1) & 0x1F
            self._stop.wait(1.0)

    def _apply_config(self, patch: dict) -> tuple[bool, dict | str]:
        if not isinstance(patch, dict):
            return False, "Invalid JSON object"
        VALID_MODES = {"allocator", "static", "dynamic"}
        VALID_BITRATES = {0, 125000, 250000, 500000, 1000000}

        next_cfg = dict(self.config)
        next_pw = self._wifi_password

        if "node_mode" in patch:
            m = patch["node_mode"]
            if m not in VALID_MODES:
                return False, "Invalid node_mode"
            next_cfg["node_mode"] = m
        for field, lo, hi in (
            ("static_node_id", 1, 127),
            ("preferred_node_id", 0, 125),
            ("allocator_min_id", 1, 125),
            ("allocator_max_id", 1, 125),
        ):
            if field in patch:
                v = patch[field]
                if isinstance(v, bool) or not isinstance(v, int) or v < lo or v > hi:
                    return False, f"Invalid {field}"
                next_cfg[field] = v
        if next_cfg["allocator_min_id"] > next_cfg["allocator_max_id"]:
            return False, "allocator_min_id exceeds allocator_max_id"
        if "can_bitrate" in patch:
            br = patch["can_bitrate"]
            if isinstance(br, bool) or not isinstance(br, int) or br not in VALID_BITRATES:
                return False, "Unsupported can_bitrate"
            next_cfg["can_bitrate"] = br
        if next_cfg["node_mode"] == "allocator" and next_cfg["can_bitrate"] == 0:
            return False, "Auto bitrate is not permitted in allocator mode"
        if "can_fd" in patch:
            if patch["can_fd"] is not False:
                return False, "CAN FD is not supported on TWAI classic hardware"
            next_cfg["can_fd"] = False
        if "wifi_ssid" in patch:
            s = patch["wifi_ssid"]
            if not isinstance(s, str) or len(s.encode("utf-8")) < 1 or len(s.encode("utf-8")) > 32:
                return False, "wifi_ssid must be 1..32 UTF-8 bytes"
            next_cfg["wifi_ssid"] = s
        if "wifi_open" in patch:
            if not isinstance(patch["wifi_open"], bool):
                return False, "wifi_open must be boolean"
            if patch["wifi_open"]:
                next_pw = ""
        if "wifi_password" in patch:
            pw = patch["wifi_password"]
            if not isinstance(pw, str):
                return False, "wifi_password must be a string"
            pw_len = len(pw.encode("utf-8"))
            if pw_len == 0:
                if patch.get("wifi_open") is True:
                    next_pw = ""
            elif pw_len < 8 or pw_len > 63:
                return False, "wifi_password must be 8..63 UTF-8 bytes"
            else:
                next_pw = pw

        next_cfg["wifi_password_set"] = len(next_pw) > 0
        next_cfg["wifi_password_visible"] = False
        next_cfg["can_bitrate_active"] = (
            1000000 if next_cfg["can_bitrate"] == 0 else next_cfg["can_bitrate"]
        )
        if next_cfg["node_mode"] in ("allocator", "static"):
            next_cfg["node_id"] = next_cfg["static_node_id"]
        else:
            next_cfg["node_id"] = next_cfg["preferred_node_id"] or 125

        self._wifi_password = next_pw
        self.config = next_cfg
        self.broadcast_ws(0x1, json.dumps(self.config).encode("utf-8"))
        return True, self.config

    def _handle_client(self, conn: socket.socket) -> None:
        try:
            conn.settimeout(5.0)
            req = b""
            while b"\r\n\r\n" not in req and len(req) < 16384:
                chunk = conn.recv(4096)
                if not chunk:
                    return
                req += chunk
            head, _, body = req.partition(b"\r\n\r\n")
            lines = head.decode("latin-1", errors="replace").split("\r\n")
            if not lines or len(lines[0].split(" ")) < 2:
                return
            method, target = lines[0].split(" ")[:2]
            path_only = target.split("?", 1)[0]
            headers = {}
            for line in lines[1:]:
                if ":" in line:
                    k, v = line.split(":", 1)
                    headers[k.strip().lower()] = v.strip()

            raw_clen = headers.get("content-length", "")
            if raw_clen:
                if not raw_clen.isdigit() or int(raw_clen) > 4096:
                    conn.sendall(b"HTTP/1.1 400 Bad Request\r\nContent-Length: 11\r\nConnection: close\r\n\r\nBad Request")
                    return
                clen = int(raw_clen)
            else:
                clen = 0
            while len(body) < clen:
                chunk = conn.recv(clen - len(body))
                if not chunk:
                    return
                body += chunk

            origin = headers.get("origin")
            if not self._is_allowed_origin(origin):
                conn.sendall(b"HTTP/1.1 403 Forbidden\r\nContent-Length: 9\r\nConnection: close\r\n\r\nForbidden")
                return
            cors_hdr = self._cors_headers(origin)

            if method == "OPTIONS":
                conn.sendall((
                    "HTTP/1.1 204 No Content\r\n"
                    f"{cors_hdr}"
                    "Content-Length: 0\r\n"
                    "Connection: close\r\n\r\n"
                ).encode("ascii"))
                return

            if (
                path_only == "/ws"
                and headers.get("upgrade", "").lower() == "websocket"
                and "upgrade" in headers.get("connection", "").lower()
                and headers.get("sec-websocket-key")
            ):
                key = headers.get("sec-websocket-key", "")
                accept = base64.b64encode(hashlib.sha1((key + WS_GUID).encode("ascii")).digest()).decode("ascii")
                resp = (
                    "HTTP/1.1 101 Switching Protocols\r\n"
                    "Upgrade: websocket\r\n"
                    "Connection: Upgrade\r\n"
                    f"Sec-WebSocket-Accept: {accept}\r\n\r\n"
                ).encode("ascii")
                conn.sendall(resp)
                conn.settimeout(None)
                with self._lock:
                    self._clients.append(conn)
                conn.sendall(ws_encode_frame(0x1, json.dumps(self.config).encode("utf-8")))
                while not self._stop.is_set():
                    frame = ws_read_frame(conn)
                    if frame is None:
                        break
                    opcode, payload = frame
                    if opcode == 0x8:  # close
                        break
                    if opcode == 0x9:  # ping
                        conn.sendall(ws_encode_frame(0xA, payload))
                    elif opcode == 0x1:  # text control JSON
                        try:
                            msg = json.loads(payload.decode("utf-8"))
                            if msg.get("type") == "get_status":
                                conn.sendall(ws_encode_frame(0x1, json.dumps(self.config).encode("utf-8")))
                            elif msg.get("type") == "set_config":
                                ok, res = self._apply_config(msg)
                                if not ok:
                                    err_msg = json.dumps({"type": "error", "error": res}).encode("utf-8")
                                    conn.sendall(ws_encode_frame(0x1, err_msg))
                        except Exception:
                            conn.sendall(ws_encode_frame(0x1, b'{"type":"error","error":"Invalid JSON"}'))
                    elif opcode == 0x2:  # binary 0x2935 WebSocket envelope from browser
                        unwrapped = unwrap_ws_envelope(payload, allow_canfd=bool(self.config.get("can_fd")))
                        if unwrapped is None:
                            self.config["stats"]["fd_rejected"] += 1
                            continue
                        inner_udp, _ts_us, _is_tx, iface = unwrapped
                        self.config["stats"]["tx_frames"] += 1
                        if self._mcast_out is not None:
                            try:
                                # Broadcast bare Chapter 4.2 DroneCAN UDP packet per spec.
                                self._mcast_out.send(inner_udp)
                            except OSError:
                                pass
                        # Echo timestamped 0x2935 envelope to other connected WebSocket clients.
                        self.broadcast_ws(0x2, wrap_timestamped(inner_udp, is_tx=True, iface=iface), exclude=conn)
                return

            if path_only in ("/", "/index.html") and method in ("GET", "HEAD"):
                accept_enc = headers.get("accept-encoding", "")
                if "gzip" in accept_enc:
                    payload = self.asset_gz_bytes
                    enc_hdr = "Content-Encoding: gzip\r\n"
                else:
                    payload = self.asset_raw_bytes
                    enc_hdr = ""
                resp_hdr = (
                    "HTTP/1.1 200 OK\r\n"
                    "Content-Type: text/html; charset=utf-8\r\n"
                    f"{enc_hdr}"
                    "Cache-Control: no-cache\r\n"
                    f'ETag: "{self.etag}"\r\n'
                    f"Content-Length: {len(payload)}\r\n"
                    "Connection: close\r\n\r\n"
                ).encode("ascii")
                conn.sendall(resp_hdr if method == "HEAD" else resp_hdr + payload)
                return

            if path_only == "/api/status" and method in ("GET", "HEAD"):
                out = json.dumps(self.config).encode("utf-8")
                resp_hdr = (
                    "HTTP/1.1 200 OK\r\n"
                    "Content-Type: application/json\r\n"
                    f"{cors_hdr}"
                    "Cache-Control: no-cache\r\n"
                    f"Content-Length: {len(out)}\r\n"
                    "Connection: close\r\n\r\n"
                ).encode("ascii")
                conn.sendall(resp_hdr if method == "HEAD" else resp_hdr + out)
                return

            if path_only == "/api/config" and method == "POST":
                try:
                    patch = json.loads(body.decode("utf-8") or "{}")
                except Exception:
                    patch = None
                ok, res = self._apply_config(patch)
                if not ok:
                    out = json.dumps({"error": res}).encode("utf-8")
                    conn.sendall((
                        "HTTP/1.1 400 Bad Request\r\n"
                        "Content-Type: application/json\r\n"
                        f"{cors_hdr}"
                        f"Content-Length: {len(out)}\r\n"
                        "Connection: close\r\n\r\n"
                    ).encode("ascii") + out)
                    return
                out = json.dumps(res).encode("utf-8")
                conn.sendall((
                    "HTTP/1.1 200 OK\r\n"
                    "Content-Type: application/json\r\n"
                    f"{cors_hdr}"
                    f"Content-Length: {len(out)}\r\n"
                    "Connection: close\r\n\r\n"
                ).encode("ascii") + out)
                return

            conn.sendall(b"HTTP/1.1 404 Not Found\r\nContent-Length: 9\r\nConnection: close\r\n\r\nNot Found")
        except OSError:
            pass
        finally:
            with self._lock:
                if conn in self._clients:
                    self._clients.remove(conn)
            try:
                conn.close()
            except OSError:
                pass

    def serve_forever(self) -> None:
        srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        srv.bind((self.host, self.port))
        srv.listen(16)
        srv.settimeout(0.5)

        if self.mcast_bus is not None:
            threading.Thread(target=self._mcast_loop, daemon=True).start()
        if self.sim:
            threading.Thread(target=self._sim_loop, daemon=True).start()

        print(f"Serving pre-compressed {self.asset_gz} ({len(self.asset_gz_bytes)} B gz) at http://{self.host}:{self.port}/")
        try:
            while not self._stop.is_set():
                try:
                    conn, _ = srv.accept()
                except socket.timeout:
                    continue
                threading.Thread(target=self._handle_client, args=(conn,), daemon=True).start()
        except KeyboardInterrupt:
            pass
        finally:
            self._stop.set()
            srv.close()


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8080)
    parser.add_argument("--asset", type=Path, default=ROOT / "dist" / "index.html.gz")
    parser.add_argument("--mcast", type=int, default=0, help="DroneCAN UDP multicast bus number (239.65.82.B)")
    parser.add_argument("--no-mcast", action="store_true", help="Disable UDP multicast socket")
    parser.add_argument("--sim", action="store_true", help="Emit simulated NodeStatus traffic over /ws")
    args = parser.parse_args()

    if not args.asset.is_file():
        raise SystemExit(f"Asset {args.asset} not found; run python3 tools/build_web.py first.")

    server = DevBridgeServer(
        host=args.host,
        port=args.port,
        asset_gz=args.asset,
        mcast_bus=None if args.no_mcast else args.mcast,
        sim=args.sim,
    )
    server.serve_forever()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
