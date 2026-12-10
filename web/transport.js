/* Transport manager connecting the browser GUI to:
 *   1. ESP32-C3 TWAI-Bridge HTTP/WebSocket endpoint (ws://<host>/ws) carrying
 *      timestamped bridge envelopes (0x2935 header + inner 0x2934 DroneCAN UDP
 *      packet) + JSON control/status frames.
 *   2. Direct USB Serial/JTAG via WebSerial (Chromium on https://twai-bridge.e76.ch
 *      or localhost) carrying the exact same messages framed with COBS + 0x00:
 *      [0x01][UTF-8 JSON] or [0x02][0x2935 binary envelope].
 *   3. Built-in in-browser Demo Bus simulator (runs 100% offline in WASM).
 *   4. Offline analysis mode (for inspecting & replaying uploaded capture vectors).
 */

import { DemoBusSimulator } from './protocol.js';

export const DEFAULT_BRIDGE_IP = '10.65.82.1';
export const TARGET_DEMO = 'demo';
export const TARGET_SERIAL_PICK = 'serial:pick';
export const SERIAL_FRAME_JSON = 0x01;
export const SERIAL_FRAME_CAN_ENV = 0x02;

const KNOWN_USB_VENDORS = {
  0x303A: 'ESP32',
  0x10C4: 'CP210x',
  0x1A86: 'CH340',
  0x0403: 'FTDI',
  0x2341: 'Arduino',
  0x2E8A: 'RP2040',
};

export function describeSerialPortInfo(info, occurrenceIndex = 0) {
  const vid = Number(info?.usbVendorId);
  const pid = Number(info?.usbProductId);
  const hasIds = Number.isInteger(vid) && vid > 0 && Number.isInteger(pid) && pid > 0;
  if (hasIds) {
    const vidHex = vid.toString(16).toUpperCase().padStart(4, '0');
    const pidHex = pid.toString(16).toUpperCase().padStart(4, '0');
    const baseKey = `serial:${vidHex.toLowerCase()}:${pidHex.toLowerCase()}`;
    const key = occurrenceIndex > 0 ? `${baseKey}#${occurrenceIndex + 1}` : baseKey;
    let name = KNOWN_USB_VENDORS[vid] || 'USB';
    if (vid === 0x303A && pid === 0x1001) name = 'ESP32-C3';
    const suffix = occurrenceIndex > 0 ? ` #${occurrenceIndex + 1}` : '';
    const label = `USB Serial (${name} ${vidHex}:${pidHex}${suffix})`;
    return { key, label, vid, pid };
  }
  const suffix = occurrenceIndex > 0 ? ` #${occurrenceIndex + 1}` : '';
  return {
    key: `serial:port#${occurrenceIndex + 1}`,
    label: `USB Serial Port${suffix}`,
    vid: null,
    pid: null,
  };
}

export function cleanHostSpec(raw) {
  return String(raw || '')
    .trim()
    .replace(/^https?:\/\//i, '')
    .replace(/^wss?:\/\//i, '')
    .replace(/\/+$/, '');
}

export function parseConnectionTarget(raw) {
  const s = String(raw || '').trim();
  if (!s) {
    const host = defaultBridgeHost();
    return { kind: 'ws', host, value: host };
  }
  if (s === TARGET_DEMO || /^demo(\s+bus)?$/i.test(s)) {
    return { kind: 'demo', value: TARGET_DEMO };
  }
  if (s === TARGET_SERIAL_PICK || s === 'serial' || /^usb\s*serial(\s+device)?(?:\.{0,3}|\u2026)?$/i.test(s)) {
    return { kind: 'serial', portKey: null, value: TARGET_SERIAL_PICK };
  }
  if (s.startsWith('serial:')) {
    return { kind: 'serial', portKey: s, value: s };
  }
  const host = cleanHostSpec(s);
  return { kind: 'ws', host: host || defaultBridgeHost(), value: host || defaultBridgeHost() };
}

export function recordRecentTarget(list, entry, maxItems = 8) {
  if (!entry || !entry.value) return Array.isArray(list) ? list.slice(0, maxItems) : [];
  const kind = entry.kind === 'serial' ? 'serial' : 'ws';
  const value = kind === 'ws' ? cleanHostSpec(entry.value) : String(entry.value).trim();
  if (!value || value === TARGET_DEMO || value === TARGET_SERIAL_PICK) {
    return Array.isArray(list) ? list.slice(0, maxItems) : [];
  }
  const label = String(entry.label || value).trim();
  const next = [{ value, label, kind, lastUsed: Number(entry.lastUsed) || Date.now() }];
  for (const item of (Array.isArray(list) ? list : [])) {
    if (!item || item.value === value) continue;
    next.push(item);
    if (next.length >= maxItems) break;
  }
  return next;
}

export function buildConnectionTargetOptions({
  defaultHost = DEFAULT_BRIDGE_IP,
  pageHost = '',
  grantedSerialPorts = [],
  recentTargets = [],
} = {}) {
  const opts = [];
  const seen = new Set();
  const add = (opt) => {
    if (!opt || !opt.value || seen.has(opt.value)) return;
    seen.add(opt.value);
    opts.push(opt);
  };

  const cleanPage = cleanHostSpec(pageHost);
  const cleanDef = cleanHostSpec(defaultHost) || DEFAULT_BRIDGE_IP;

  if (cleanPage && cleanPage !== cleanDef) {
    add({
      value: cleanPage,
      label: cleanPage,
      sublabel: 'Current page host',
      badge: 'LOCAL',
      searchText: `${cleanPage} local host ip websocket`,
    });
  }

  add({
    value: cleanDef,
    label: cleanDef,
    sublabel: 'Default bridge AP (port 80)',
    badge: 'DEFAULT',
    searchText: `${cleanDef} default ap ip port 80 wifi websocket`,
  });

  for (const sp of (Array.isArray(grantedSerialPorts) ? grantedSerialPorts : [])) {
    if (!sp || !sp.key) continue;
    add({
      value: sp.key,
      label: sp.label || sp.key,
      sublabel: 'Authorized USB Serial port',
      badge: 'SERIAL',
      searchText: `${sp.key} ${sp.label || ''} usb serial jtag com tty`,
    });
  }

  add({
    value: TARGET_SERIAL_PICK,
    label: 'USB Serial device…',
    sublabel: 'Choose ESP32-C3 / USB serial port',
    badge: 'SERIAL',
    searchText: 'usb serial device port jtag com tty esp32',
  });

  for (const rec of (Array.isArray(recentTargets) ? recentTargets : [])) {
    if (!rec || !rec.value || rec.value === TARGET_DEMO || rec.value === TARGET_SERIAL_PICK) continue;
    const isSer = rec.kind === 'serial' || String(rec.value).startsWith('serial:');
    add({
      value: rec.value,
      label: rec.label || rec.value,
      sublabel: isSer ? 'Recent USB Serial device' : 'Recent bridge IP/port',
      badge: 'RECENT',
      searchText: `${rec.value} ${rec.label || ''} recent ${isSer ? 'usb serial' : 'ip port ws'}`,
    });
  }

  add({
    value: TARGET_DEMO,
    label: 'Demo Bus',
    sublabel: 'In-browser simulated DroneCAN bus (WASM)',
    badge: 'DEMO',
    searchText: 'demo bus simulator offline wasm virtual',
  });

  return opts;
}

export function cobsEncode(input) {
  const src = input instanceof Uint8Array ? input : new Uint8Array(input);
  const out = new Uint8Array(src.length + Math.ceil(src.length / 254) + 2);
  let codeIdx = 0;
  let writeIdx = 1;
  let code = 1;

  for (let i = 0; i < src.length; i++) {
    if (src[i] === 0) {
      out[codeIdx] = code;
      codeIdx = writeIdx++;
      code = 1;
    } else {
      out[writeIdx++] = src[i];
      code++;
      if (code === 0xFF) {
        out[codeIdx] = code;
        codeIdx = writeIdx++;
        code = 1;
      }
    }
  }
  out[codeIdx] = code;
  return out.subarray(0, writeIdx);
}

export function cobsDecode(input) {
  const src = input instanceof Uint8Array ? input : new Uint8Array(input);
  if (src.length === 0) return null;
  const out = new Uint8Array(src.length);
  let readIdx = 0;
  let writeIdx = 0;

  while (readIdx < src.length) {
    const code = src[readIdx++];
    if (code === 0) return null;
    const copyLen = code - 1;
    if (readIdx + copyLen > src.length) return null;
    for (let i = 0; i < copyLen; i++) {
      const b = src[readIdx++];
      if (b === 0) return null;
      out[writeIdx++] = b;
    }
    if (code < 0xFF && readIdx < src.length) {
      out[writeIdx++] = 0;
    }
  }
  return out.subarray(0, writeIdx);
}

export function packSerialFrame(frameType, payload) {
  const body = payload instanceof Uint8Array ? payload : new Uint8Array(payload);
  const raw = new Uint8Array(1 + body.length);
  raw[0] = frameType & 0xFF;
  raw.set(body, 1);
  const enc = cobsEncode(raw);
  const framed = new Uint8Array(enc.length + 1);
  framed.set(enc, 0);
  framed[enc.length] = 0x00;
  return framed;
}

export class CobsStreamDecoder {
  constructor(onPacket, maxLen = 2048) {
    this.onPacket = onPacket;
    this.maxLen = maxLen;
    this.buf = new Uint8Array(maxLen);
    this.len = 0;
    this.overflow = false;
  }

  push(chunk) {
    const bytes = chunk instanceof Uint8Array ? chunk : new Uint8Array(chunk);
    for (let i = 0; i < bytes.length; i++) {
      const b = bytes[i];
      if (b === 0x00) {
        if (!this.overflow && this.len > 0) {
          const decoded = cobsDecode(this.buf.subarray(0, this.len));
          if (decoded && decoded.length >= 1) {
            this.onPacket(decoded[0], decoded.subarray(1));
          }
        }
        this.len = 0;
        this.overflow = false;
      } else if (!this.overflow) {
        if (this.len < this.maxLen) {
          this.buf[this.len++] = b;
        } else {
          this.overflow = true;
        }
      }
    }
  }
}

export function isHostedHttpsOrigin() {
  if (typeof window === 'undefined' || !window.location) return false;
  if (window.location.protocol !== 'https:') return false;
  const h = window.location.hostname || '';
  return h !== 'localhost' && h !== '127.0.0.1';
}

export function defaultBridgeHost() {
  if (typeof window !== 'undefined' && window.location && window.location.protocol === 'http:' && window.location.host) {
    return window.location.host;
  }
  return DEFAULT_BRIDGE_IP;
}

export class BridgeTransport {
  constructor(wasm, { onFrame, onStatus, onControlError, onStateChange, onError }) {
    this.wasm = wasm;
    this.onFrame = onFrame;
    this.onStatus = onStatus || (() => {});
    this.onControlError = onControlError || (() => {});
    this.onStateChange = onStateChange || (() => {});
    this.onError = onError || (() => {});

    this.mode = 'disconnected'; // disconnected | connecting | connected | serial | demo | offline
    this.host = defaultBridgeHost();
    this.ws = null;
    this.demo = null;
    this.serialPort = null;
    this.serialReader = null;
    this.serialWriter = null;
    this._serialWriteQueue = Promise.resolve();
    this._serialClosePromise = Promise.resolve();
    this._connectSeq = 0;
    this._wsErrorToasted = false;
    this._serialEncoder = new TextEncoder();
    this._serialDecoder = new TextDecoder('utf-8', { fatal: false });
    this._onSerialDisconnect = null;
    this._reconnectTimer = null;
    this._connectTimer = null;
    this._shouldReconnect = false;
  }

  _handleControlJsonText(text) {
    try {
      const msg = JSON.parse(text);
      if (msg && msg.type === 'status') {
        this.onStatus(msg);
      } else if (msg && msg.type === 'error') {
        this.onControlError(msg.error || 'Bridge rejected command');
      }
    } catch {
      // Ignore malformed JSON control frames.
    }
  }

  _handleBinaryEnvelope(bytes, sourceLabel = 'WS') {
    const parsed = this.wasm.wsUnpack(bytes);
    if (!parsed.ok) {
      this.onError(`Dropped invalid ${sourceLabel} envelope (${parsed.error})`);
      return;
    }
    if (parsed.timestampUs === 0n) {
      parsed.timestampUs = BigInt(Math.round(performance.now() * 1000));
    }
    this.onFrame(parsed);
  }

  connectWebSocket(host) {
    this.disconnect();
    this.host = String(host || defaultBridgeHost()).trim().replace(/^https?:\/\//, '').replace(/^wss?:\/\//, '').replace(/\/+$/, '');
    this._wsErrorToasted = false;
    this._shouldReconnect = true;
    this._openSocket();
  }

  _openSocket() {
    if (!this._shouldReconnect) return;
    const seq = ++this._connectSeq;
    this.mode = 'connecting';
    this.onStateChange({ mode: this.mode, host: this.host });

    // WEBP-12: ESP32-C3 serves plain ws:// (never TLS), and Chromium permits
    // ws:// to loopback and private local-network IPs with user consent.
    const url = `ws://${this.host}/ws`;
    let ws;
    try {
      ws = new WebSocket(url);
    } catch (err) {
      this._shouldReconnect = false;
      this.mode = 'disconnected';
      this.onStateChange({ mode: this.mode, host: this.host });
      const hint = (typeof window !== 'undefined' && window.location?.protocol === 'https:')
        ? ` Browser blocked ws://${this.host}/ws from HTTPS — use "USB Serial device…" or open http://${this.host}/ over Wi-Fi.`
        : '';
      this.onError(`WebSocket error: ${err.message}.${hint}`);
      return;
    }
    ws.binaryType = 'arraybuffer';
    this.ws = ws;

    // Abort hung CONNECTING handshakes (e.g. dropped SYN over Wi-Fi or reload
    // race) after 4.5 s instead of letting the browser stall for 30-75 s.
    clearTimeout(this._connectTimer);
    this._connectTimer = setTimeout(() => {
      if (this.ws !== ws || this._connectSeq !== seq) return;
      if (ws.readyState === WebSocket.CONNECTING) {
        this.ws = null;
        try {
          ws.onopen = ws.onmessage = ws.onerror = ws.onclose = null;
          ws.close();
        } catch {}
        if (this._shouldReconnect) {
          this.mode = 'connecting';
          this.onStateChange({ mode: this.mode, host: this.host });
          this._scheduleReconnect(1000);
        } else {
          this.mode = 'disconnected';
          this.onStateChange({ mode: this.mode, host: this.host });
        }
      }
    }, 4500);

    ws.onopen = () => {
      if (this.ws !== ws || this._connectSeq !== seq) return;
      clearTimeout(this._connectTimer);
      this._connectTimer = null;
      this._wsErrorToasted = false;
      this.mode = 'connected';
      this.onStateChange({ mode: this.mode, host: this.host, url });
      this.sendControl({ type: 'get_status' });
    };

    ws.onmessage = (ev) => {
      if (this.ws !== ws || this._connectSeq !== seq) return;
      if (typeof ev.data === 'string') {
        this._handleControlJsonText(ev.data);
        return;
      }
      this._handleBinaryEnvelope(new Uint8Array(ev.data), 'WS');
    };

    ws.onerror = () => {
      if (this.ws !== ws || this._connectSeq !== seq) return;
      if (!this._wsErrorToasted) {
        this._wsErrorToasted = true;
        this.onError(`Bridge connection error (${url})`);
      }
    };

    ws.onclose = () => {
      if (this.ws !== ws || this._connectSeq !== seq) return;
      clearTimeout(this._connectTimer);
      this._connectTimer = null;
      this.ws = null;
      if (this._shouldReconnect) {
        this.mode = 'connecting';
        this.onStateChange({ mode: this.mode, host: this.host });
        this._scheduleReconnect(1000);
      } else {
        this.mode = 'disconnected';
        this.onStateChange({ mode: this.mode, host: this.host });
      }
    };
  }

  _scheduleReconnect(delayMs = 1500) {
    if (!this._shouldReconnect) return;
    clearTimeout(this._reconnectTimer);
    this._reconnectTimer = setTimeout(() => this._openSocket(), delayMs);
  }

  async connectWebSerial(preferredPort = null, preferredDesc = null) {
    if (typeof navigator === 'undefined' || !('serial' in navigator)) {
      this.onError('WebSerial is not supported in this browser (use Chrome or Edge over HTTPS or localhost)');
      return false;
    }
    this.disconnect();
    const seq = ++this._connectSeq;
    // WEBP-13: wait for any previous port teardown before reopening.
    await this._serialClosePromise.catch(() => {});
    if (this._connectSeq !== seq) return false;

    let port = preferredPort || null;
    if (!port) {
      try {
        port = await navigator.serial.requestPort({
          filters: [
            { usbVendorId: 0x303A }, // Espressif Systems (ESP32-C3 USB Serial/JTAG)
          ],
        });
      } catch (err) {
        if (err && err.name === 'NotFoundError') return false;
        try {
          port = await navigator.serial.requestPort();
        } catch {
          return false;
        }
      }
    }
    if (this._connectSeq !== seq) return false;

    const desc = preferredDesc || describeSerialPortInfo(port.getInfo ? port.getInfo() : {}, 0);
    this.host = desc.key;
    this.mode = 'connecting';
    this.onStateChange({ mode: this.mode, host: desc.key, label: desc.label });

    try {
      await port.open({ baudRate: 115200, bufferSize: 16384 });
    } catch (err) {
      if (this._connectSeq === seq) {
        this.mode = 'disconnected';
        this.onStateChange({ mode: this.mode, host: desc.key, label: desc.label });
        this.onError(`Failed to open USB Serial port: ${err.message}`);
      }
      return false;
    }

    if (this._connectSeq !== seq || this.mode !== 'connecting') {
      // Cancelled or superseded by another connect() while port.open() was pending.
      try { await port.close(); } catch {}
      return false;
    }

    this.serialPort = port;
    this.serialWriter = port.writable ? port.writable.getWriter() : null;
    this.serialReader = port.readable ? port.readable.getReader() : null;
    this._serialWriteQueue = Promise.resolve();
    this.mode = 'serial';
    this.onStateChange({ mode: this.mode, host: desc.key, label: desc.label, port });

    this._onSerialDisconnect = () => {
      if (this.serialPort === port) {
        this.onError('USB Serial device disconnected');
        this.disconnect();
      }
    };
    port.addEventListener('disconnect', this._onSerialDisconnect);

    this._runSerialReadLoop(port);
    this.sendControl({ type: 'get_status' });
    return true;
  }

  async _runSerialReadLoop(port) {
    const decoder = new CobsStreamDecoder((frameType, payload) => {
      if (this.serialPort !== port) return;
      if (frameType === SERIAL_FRAME_JSON) {
        this._handleControlJsonText(this._serialDecoder.decode(payload));
      } else if (frameType === SERIAL_FRAME_CAN_ENV) {
        this._handleBinaryEnvelope(payload, 'USB Serial');
      }
    });

    while (this.serialPort === port && port.readable) {
      if (!this.serialReader) {
        try {
          this.serialReader = port.readable.getReader();
        } catch {
          break;
        }
      }
      try {
        const { value, done } = await this.serialReader.read();
        if (done) break;
        if (value && value.length) {
          decoder.push(value);
        }
      } catch (err) {
        if (this.serialPort !== port) break;
        // WEBP-13: Recover from non-fatal transient framing/overrun errors if
        // the port readable stream is still available.
        const transient = err && (err.name === 'BufferOverrunError' || err.name === 'FramingError' || err.name === 'ParityError' || err.name === 'BreakError');
        try { this.serialReader?.releaseLock(); } catch {}
        this.serialReader = null;
        if (transient && port.readable) {
          continue;
        }
        this.onError(`USB Serial read error: ${err.message}`);
        break;
      }
    }
    if (this.serialPort === port) {
      this.disconnect();
    }
  }

  _writeSerialFrame(frameType, payload) {
    if (!this.serialWriter) return false;
    const framed = packSerialFrame(frameType, payload);
    const writer = this.serialWriter;
    this._serialWriteQueue = this._serialWriteQueue
      .then(() => writer.write(framed))
      .catch(() => {});
    return true;
  }

  startDemo() {
    this.disconnect();
    this.demo = new DemoBusSimulator(this.wasm, (frame) => this.onFrame(frame));
    this.host = TARGET_DEMO;
    this.mode = 'demo';
    this.onStateChange({ mode: this.mode, host: TARGET_DEMO, label: 'Demo Bus' });
    this.onStatus(this.demo.getStatusPayload());
    this.demo.start();
  }

  enterOffline() {
    this.disconnect();
    this.mode = 'offline';
    this.onStateChange({ mode: this.mode, host: 'offline' });
  }

  disconnect() {
    this._connectSeq++;
    this._shouldReconnect = false;
    clearTimeout(this._reconnectTimer);
    this._reconnectTimer = null;
    clearTimeout(this._connectTimer);
    this._connectTimer = null;
    if (this.ws) {
      const old = this.ws;
      this.ws = null;
      try {
        old.onopen = old.onmessage = old.onerror = old.onclose = null;
        if (old.readyState === WebSocket.OPEN || old.readyState === WebSocket.CONNECTING) {
          old.close(1000, 'Client disconnect');
        }
      } catch {
        // Ignore close errors.
      }
    }
    if (this.serialPort) {
      const port = this.serialPort;
      const reader = this.serialReader;
      const writer = this.serialWriter;
      const onDisc = this._onSerialDisconnect;
      this.serialPort = null;
      this.serialReader = null;
      this.serialWriter = null;
      this._onSerialDisconnect = null;
      if (onDisc) {
        try { port.removeEventListener('disconnect', onDisc); } catch {}
      }
      this._serialClosePromise = Promise.resolve()
        .then(async () => {
          if (reader) {
            try { await reader.cancel(); } catch {}
            try { reader.releaseLock(); } catch {}
          }
          if (writer) {
            try { writer.releaseLock(); } catch {}
          }
          try { await port.close(); } catch {}
        })
        .catch(() => {});
    }
    if (this.demo) {
      this.demo.stop();
      this.demo = null;
    }
    this.mode = 'disconnected';
    this.onStateChange({ mode: this.mode, host: this.host });
  }

  sendFrame(frame) {
    if (this.mode === 'connected' && this.ws && this.ws.readyState === WebSocket.OPEN) {
      const env = this.wasm.wsPack({
        canId: frame.canId,
        extended: frame.extended !== false,
        canfd: Boolean(frame.canfd),
        dir: 'tx',
        iface: frame.iface || 0,
        timestampUs: frame.timestampUs || (BigInt(Date.now()) * 1000n),
        data: frame.data,
      });
      this.ws.send(env);
      return true;
    }
    if (this.mode === 'serial' && this.serialWriter) {
      const env = this.wasm.wsPack({
        canId: frame.canId,
        extended: frame.extended !== false,
        canfd: Boolean(frame.canfd),
        dir: 'tx',
        iface: frame.iface || 0,
        timestampUs: frame.timestampUs || (BigInt(Date.now()) * 1000n),
        data: frame.data,
      });
      return this._writeSerialFrame(SERIAL_FRAME_CAN_ENV, env);
    }
    return this.mode === 'demo';
  }

  notifyDemoTransfer(transfer, decoded) {
    if (this.mode === 'demo' && this.demo) {
      this.demo.onGuiTransfer(transfer, decoded);
    }
  }

  sendControl(obj) {
    if (this.mode === 'connected' && this.ws && this.ws.readyState === WebSocket.OPEN) {
      this.ws.send(JSON.stringify(obj));
      return true;
    }
    if (this.mode === 'serial' && this.serialWriter) {
      const bytes = this._serialEncoder.encode(JSON.stringify(obj));
      return this._writeSerialFrame(SERIAL_FRAME_JSON, bytes);
    }
    if (this.mode === 'demo' && this.demo) {
      if (obj.type === 'set_config') {
        Object.assign(this.demo.bridgeConfig, obj);
        delete this.demo.bridgeConfig.type;
        if (this.demo.bridgeConfig.node_mode === 'allocator' && Number(this.demo.bridgeConfig.can_bitrate) === 0) {
          this.demo.bridgeConfig.can_bitrate = 1000000;
        }
        this.demo.bridgeConfig.can_bitrate_active =
          Number(this.demo.bridgeConfig.can_bitrate) === 0
            ? 1000000
            : Number(this.demo.bridgeConfig.can_bitrate) || 1000000;
        if (obj.node_mode === 'static' || obj.node_mode === 'allocator') {
          this.demo.bridgeConfig.node_id = Number(obj.static_node_id) || 127;
        } else if (obj.node_mode === 'dynamic') {
          this.demo.bridgeConfig.node_id = Number(obj.preferred_node_id) || 125;
        }
        this.onStatus(this.demo.getStatusPayload());
      } else if (obj.type === 'get_status') {
        this.onStatus(this.demo.getStatusPayload());
      }
      return true;
    }
    return false;
  }
}
