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
export const SERIAL_FRAME_JSON = 0x01;
export const SERIAL_FRAME_CAN_ENV = 0x02;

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
  constructor(wasm, { onFrame, onStatus, onStateChange, onError }) {
    this.wasm = wasm;
    this.onFrame = onFrame;
    this.onStatus = onStatus || (() => {});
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
    this._serialEncoder = new TextEncoder();
    this._serialDecoder = new TextDecoder('utf-8', { fatal: false });
    this._onSerialDisconnect = null;
    this._reconnectTimer = null;
    this._shouldReconnect = false;
  }

  _handleControlJsonText(text) {
    try {
      const msg = JSON.parse(text);
      if (msg && msg.type === 'status') {
        this.onStatus(msg);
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
    const isHttps = typeof window !== 'undefined' && window.location?.protocol === 'https:';
    const isPlainIp = /^\d{1,3}(\.\d{1,3}){3}(:\d+)?$/.test(this.host);
    if (isHttps && isPlainIp) {
      this.onError(
        `HTTPS pages cannot open insecure ws://${this.host}/ws (browser Mixed Content policy). ` +
        `Click "USB Serial" here, or open http://${this.host}/ directly over Wi-Fi.`
      );
      return;
    }
    this._shouldReconnect = true;
    this._openSocket();
  }

  _openSocket() {
    if (!this._shouldReconnect) return;
    this.mode = 'connecting';
    this.onStateChange({ mode: this.mode, host: this.host });

    const proto = (typeof window !== 'undefined' && window.location?.protocol === 'https:') ? 'wss' : 'ws';
    const url = `${proto}://${this.host}/ws`;
    let ws;
    try {
      ws = new WebSocket(url);
    } catch (err) {
      this.onError(`WebSocket error: ${err.message}`);
      this._scheduleReconnect();
      return;
    }
    ws.binaryType = 'arraybuffer';
    this.ws = ws;

    ws.onopen = () => {
      if (this.ws !== ws) return;
      this.mode = 'connected';
      this.onStateChange({ mode: this.mode, host: this.host, url });
      this.sendControl({ type: 'get_status' });
    };

    ws.onmessage = (ev) => {
      if (this.ws !== ws) return;
      if (typeof ev.data === 'string') {
        this._handleControlJsonText(ev.data);
        return;
      }
      this._handleBinaryEnvelope(new Uint8Array(ev.data), 'WS');
    };

    ws.onerror = () => {
      if (this.ws !== ws) return;
      this.onError(`Bridge connection error (${url})`);
    };

    ws.onclose = () => {
      if (this.ws !== ws) return;
      this.ws = null;
      if (this._shouldReconnect) {
        this.mode = 'connecting';
        this.onStateChange({ mode: this.mode, host: this.host });
        this._scheduleReconnect();
      } else {
        this.mode = 'disconnected';
        this.onStateChange({ mode: this.mode, host: this.host });
      }
    };
  }

  _scheduleReconnect() {
    if (!this._shouldReconnect) return;
    clearTimeout(this._reconnectTimer);
    this._reconnectTimer = setTimeout(() => this._openSocket(), 2000);
  }

  async connectWebSerial() {
    if (typeof navigator === 'undefined' || !('serial' in navigator)) {
      this.onError('WebSerial is not supported in this browser (use Chrome or Edge over HTTPS or localhost)');
      return false;
    }
    this.disconnect();
    let port;
    try {
      port = await navigator.serial.requestPort({
        filters: [
          { usbVendorId: 0x303A }, // Espressif Systems (ESP32-C3 USB Serial/JTAG)
        ],
      });
    } catch (err) {
      // Retry without vendor filter if user needs a generic USB-UART adapter or canceled
      if (err && err.name === 'NotFoundError') return false;
      try {
        port = await navigator.serial.requestPort();
      } catch {
        return false;
      }
    }
    try {
      await port.open({ baudRate: 115200, bufferSize: 16384 });
    } catch (err) {
      this.onError(`Failed to open USB Serial port: ${err.message}`);
      return false;
    }

    this.serialPort = port;
    this.serialWriter = port.writable ? port.writable.getWriter() : null;
    this.serialReader = port.readable ? port.readable.getReader() : null;
    this._serialWriteQueue = Promise.resolve();
    this.mode = 'serial';
    this.onStateChange({ mode: this.mode, host: 'usb-serial' });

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

    try {
      while (this.serialPort === port && this.serialReader) {
        const { value, done } = await this.serialReader.read();
        if (done) break;
        if (value && value.length) {
          decoder.push(value);
        }
      }
    } catch (err) {
      if (this.serialPort === port) {
        this.onError(`USB Serial read error: ${err.message}`);
      }
    } finally {
      if (this.serialPort === port) {
        this.disconnect();
      }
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
    this.mode = 'demo';
    this.onStateChange({ mode: this.mode, host: 'demo-bus' });
    this.onStatus(this.demo.getStatusPayload());
    this.demo.start();
  }

  enterOffline() {
    this.disconnect();
    this.mode = 'offline';
    this.onStateChange({ mode: this.mode, host: 'offline' });
  }

  disconnect() {
    this._shouldReconnect = false;
    clearTimeout(this._reconnectTimer);
    this._reconnectTimer = null;
    if (this.ws) {
      const old = this.ws;
      this.ws = null;
      try {
        old.close();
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
      Promise.resolve()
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
