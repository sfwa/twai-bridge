/* Transport manager connecting the browser GUI to either:
 *   1. ESP32-C3 TWAI-Bridge HTTP/WebSocket endpoint (ws://<host>/ws) carrying
 *      timestamped bridge envelopes (0x2935 header + inner 0x2934 DroneCAN UDP
 *      packet) + JSON control/status frames (allocator / static / dynamic mode).
 *      The bridge broadcasts the inner 0x2934 DroneCAN UDP packets directly over
 *      UDP multicast per the DroneCAN Chapter 4.2 specification.
 *   2. Built-in in-browser Demo Bus simulator (runs 100% offline in WASM).
 *   3. Offline analysis mode (for inspecting & replaying uploaded capture vectors).
 */

import { DemoBusSimulator } from './protocol.js';

export function defaultBridgeHost() {
  if (typeof window !== 'undefined' && window.location && /^https?:$/.test(window.location.protocol) && window.location.host) {
    return window.location.host;
  }
  return '192.168.4.1';
}

export class BridgeTransport {
  constructor(wasm, { onFrame, onStatus, onStateChange, onError }) {
    this.wasm = wasm;
    this.onFrame = onFrame;
    this.onStatus = onStatus || (() => {});
    this.onStateChange = onStateChange || (() => {});
    this.onError = onError || (() => {});

    this.mode = 'disconnected'; // disconnected | connecting | connected | demo | offline
    this.host = defaultBridgeHost();
    this.ws = null;
    this.demo = null;
    this._reconnectTimer = null;
    this._shouldReconnect = false;
  }

  connectWebSocket(host) {
    this.disconnect();
    this.host = String(host || defaultBridgeHost()).trim().replace(/^https?:\/\//, '').replace(/^wss?:\/\//, '').replace(/\/+$/, '');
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
        try {
          const msg = JSON.parse(ev.data);
          if (msg && msg.type === 'status') {
            this.onStatus(msg);
          }
        } catch {
          // Ignore malformed JSON control frames.
        }
        return;
      }
      const bytes = new Uint8Array(ev.data);
      const parsed = this.wasm.wsUnpack(bytes);
      if (!parsed.ok) {
        this.onError(`Dropped invalid WS envelope (${parsed.error})`);
        return;
      }
      if (parsed.timestampUs === 0n) {
        parsed.timestampUs = BigInt(Math.round(performance.now() * 1000));
      }
      this.onFrame(parsed);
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
    if (this.mode === 'demo' && this.demo) {
      if (obj.type === 'set_config') {
        Object.assign(this.demo.bridgeConfig, obj);
        delete this.demo.bridgeConfig.type;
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
