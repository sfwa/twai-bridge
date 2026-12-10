# TWAI-Bridge Wire Protocol & Firmware Contract

This document defines the Wi-Fi SoftAP, DHCP, HTTP/WebSocket, WebSerial (USB Serial/JTAG), and DroneCAN UDP multicast contract between the ESP32-C3 (`thiemar/mucore` + lwIP + `sfwa-dronecan`) firmware and the pre-compressed Web GUI.

## 1. Wi-Fi Access Point, DHCP & Native DroneCAN UDP

- **Wi-Fi SoftAP (WPA2-PSK CCMP, zero-heap over `mucore::hal::WifiMac`)**:
  - Default SSID: `twai-bridge XXXXXX` where `XXXXXX` is the lower 24 bits (6 uppercase hex characters) of the factory 48-bit eFuse MAC address.
  - Default Passphrase: randomly generated on first boot via hardware TRNG (`xxxx-xxxx-xxxx`, 60 bits of entropy from a 32-character unambiguous alphabet) and persisted to SPI flash (`mucore::flash_store`). Revealed exclusively in `status` responses over physical USB Serial (`wifi_password_visible: true`), and omitted over Wi-Fi HTTP/WebSocket (`wifi_password_visible: false`).
  - Configurable at runtime via the Web UI **Bridge** tab (`wifi_ssid`, `wifi_password`, explicit `wifi_open: true` required to clear WPA2 protection) and persisted to SPI flash.
- **IPv4 Subnet & DHCP Server**:
  - Bridge AP / HTTP / WebSocket IP: **`10.65.82.1/24`** (TCP port `80`).
  - DHCP server (UDP port `67`) leases unicast client addresses in **`10.65.82.128` – `10.65.82.192`** (netmask `255.255.255.0`, gateway `10.65.82.1`, lease time 3600 s).
  - *(Note: `239.65.82.0/24` lies in IPv4 Class D multicast space and is reserved for the DroneCAN UDP multicast group below rather than unicast DHCP/TCP assignment.)*
- **Native DroneCAN Chapter 4.2 UDP Multicast**:
  - Multicast group: **`239.65.82.<B>`** (`B = 0` for primary bus), UDP port **`57732`**.
  - Little-endian datagram layout:
    - `uint16 magic` = `0x2934`
    - `uint16 crc16` = CRC-16-CCITT-FALSE over bytes `[4 .. len)`
    - `uint16 flags` (`0x0001` = CAN FD)
    - `uint32 message_id` (bit 31 = extended 29-bit ID; bits 28..0 = CAN ID)
    - `uint8 data[0..64]` (0..8 for classic CAN, 0..64 for CAN FD)

## 2. Browser Transports (`HTTP/WebSocket` & `WebSerial`)

### 2.1 Static Pre-Compressed Asset Serving (`http://10.65.82.1:80/`)

- `GET /`, `HEAD /`, `GET /index.html`, and `HEAD /index.html` stream `twai_web_index_html_gz[]` zero-copy directly from ESP32-C3 XIP flash (`dist/web_assets.h`):
  - `Content-Type: text/html; charset=utf-8`
  - `Content-Encoding: gzip`
  - `ETag: "<sha256-16>"` (supports `If-None-Match` → `304 Not Modified`)
  - `Cache-Control: no-cache`
- Requests to `/ws`, `/api/status`, and `/api/config` enforce an `Origin` allowlist accepting only `https://twai-bridge.e76.ch` (optional `:443`) and `http://10.65.82.1` (optional `:80`). Disallowed origins receive `403 Forbidden`, and CORS headers reflect only the validated origin (`Vary: Origin`, never `*`).
- The same static bundle is also deployable to **`https://twai-bridge.e76.ch`** via `wrangler.jsonc` (`dist/site/index.html`) for direct **WebSerial** connection without Wi-Fi.

### 2.2 WebSocket CAN/UDP Stream (`ws://10.65.82.1/ws`)

Every binary WebSocket frame in **both** directions uses a 12-byte timestamped envelope wrapping the exact Chapter 4.2 DroneCAN UDP packet. Bare `0x2934` frames are broadcast directly on UDP multicast `239.65.82.<B>:57732` per the DroneCAN spec:

| Offset | Type | Field |
| ---: | --- | --- |
| 0 | `uint16 LE` | `magic = 0x2935` |
| 2 | `uint8` | `meta`: bit 7 = direction (`0` RX from CAN, `1` TX), bits 6..0 = interface index |
| 3 | `uint8` | `reserved = 0` |
| 4 | `uint64 LE` | `timestamp_us` (monotonic microseconds: bridge hardware clock on RX, sender clock or `0` on TX) |
| 12 | `uint8[10..74]` | Inner DroneCAN Chapter 4.2 UDP packet starting with `0x2934` |

### 2.3 USB Serial / WebSerial Stream (COBS + `0x00` Framing)

Over the ESP32-C3 hardware USB Serial/JTAG port (GPIO18/19), the firmware speaks the **exact same control and CAN payloads** as WebSocket, framed with **Consistent Overhead Byte Stuffing (COBS)** followed by a `0x00` packet delimiter:

```
COBS_ENCODE( [frame_type (1 B)] || [payload (N B)] ) || 0x00
```

- `frame_type = 0x01`: UTF-8 JSON control/status message (identical to WebSocket text frame).
- `frame_type = 0x02`: binary `0x2935` timestamped CAN envelope (identical to WebSocket binary frame).

### 2.4 Control Messages (WebSocket Text JSON, WebSerial `0x01`, HTTP `/api/*`)

- **Bridge → Browser (`status`)**:
  ```json
  {
    "type": "status",
    "device": "twai-bridge",
    "hardware": "ESP32-C3",
    "firmware_version": "0.1.0",
    "ip": "10.65.82.1",
    "dhcp_range": "10.65.82.128-10.65.82.192",
    "udp_mcast": "239.65.82.0:57732",
    "transport": "wifi-ap+usb-serial",
    "wifi_ssid": "twai-bridge A1B2C3",
    "wifi_password_set": true,
    "wifi_password_visible": false,
    "can_bitrate": 1000000,
    "can_bitrate_active": 1000000,
    "can_fd": false,
    "node_mode": "static",
    "node_id": 127,
    "static_node_id": 127,
    "preferred_node_id": 0,
    "allocator_min_id": 1,
    "allocator_max_id": 125,
    "allocations": [
      {"node_id": 42, "unique_id": "0102030405060708090A0B0C0D0E0F10"}
    ],
    "stats": {
      "rx_frames": 0,
      "tx_frames": 0,
      "tx_drops": 0,
      "fd_rejected": 0,
      "bus_errors": 0,
      "rx_drops": 0
    }
  }
  ```
  *(Over USB Serial, `wifi_password_visible` is `true` and `"wifi_password"` is included.)*
- **Browser → Bridge (`set_config`)**:
  - `node_mode`: `"allocator"` | `"static"` | `"dynamic"` (default `"static"`)
  - `can_bitrate`: `1000000` | `500000` | `250000` | `125000` | `0` (`auto` listen-only autobaud — rejected when `node_mode == "allocator"`)
  - `wifi_ssid`: 1–32 UTF-8 bytes (empty restores default `twai-bridge XXXXXX`)
  - `wifi_password`: 8–63 UTF-8 bytes for WPA2-PSK; empty string leaves the current password unchanged unless `"wifi_open": true` is explicitly included
  - Invalid patches are strictly rejected with HTTP `400 Bad Request` or a WebSocket/Serial `{"type":"error","error":"..."}` frame without modifying bridge state.

## 3. Capture Vector Format (`twai-bridge-capture-v1`)

Captured traffic is exported and re-uploaded in newline-delimited JSON (`.ndjson`), or equivalently a JSON object with a `"frames"` array containing canonical CAN fields (`can_id`, `extended`, `canfd`, `data`) and the full `0x2934` DroneCAN UDP packet (`udp` hex).
