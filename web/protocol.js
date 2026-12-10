/* High-level DroneCAN protocol services for TWAI-Bridge Web GUI:
 *   - NodeMonitor (NodeStatus + automatic GetNodeInfo discovery + offline detection)
 *   - DynamicAllocatorObserver (uavcan.protocol.dynamic_node_id.Allocation)
 *   - LogMonitor (uavcan.protocol.debug.LogMessage)
 *   - ParamClient (uavcan.protocol.param.GetSet + ExecuteOpcode)
 *   - RestartNode (uavcan.protocol.RestartNode)
 *   - FirmwareUpdater + FileServer (BeginFirmwareUpdate + file.GetInfo + file.Read)
 *   - DemoBus (in-browser virtual SFWA DroneCAN bus using real WASM codecs)
 */

import {
  TRANSFER_MESSAGE,
  TRANSFER_REQUEST,
  TRANSFER_RESPONSE,
  bytesToHex,
} from './wasm_bridge.js';

const encoder = new TextEncoder();
const decoder = new TextDecoder('utf-8', { fatal: false });

export function bytesToUtf8(arr) {
  if (!arr || !arr.length) return '';
  return decoder.decode(arr instanceof Uint8Array ? arr : new Uint8Array(arr));
}

export function utf8ToBytes(str) {
  return Array.from(encoder.encode(String(str || '')));
}

export function formatUptime(sec) {
  const s = Math.max(0, Math.floor(Number(sec) || 0));
  const h = Math.floor(s / 3600);
  const m = Math.floor((s % 3600) / 60);
  const r = s % 60;
  return `${h}:${String(m).padStart(2, '0')}:${String(r).padStart(2, '0')}`;
}

export const HEALTH_LABELS = ['OK', 'WARNING', 'ERROR', 'CRITICAL'];
export const MODE_LABELS = ['OPERATIONAL', 'INITIALIZATION', 'MAINTENANCE', 'SOFTWARE_UPDATE', '', '', '', 'OFFLINE'];
export const LOG_LEVEL_LABELS = ['DEBUG', 'INFO', 'WARNING', 'ERROR'];

export function paramValueToDisplay(valUnion) {
  if (!valUnion || typeof valUnion !== 'object') return { type: 'empty', value: null };
  if ('integer_value' in valUnion) return { type: 'integer', value: valUnion.integer_value };
  if ('real_value' in valUnion) return { type: 'real', value: valUnion.real_value };
  if ('boolean_value' in valUnion) return { type: 'boolean', value: Boolean(valUnion.boolean_value) };
  if ('string_value' in valUnion) return { type: 'string', value: bytesToUtf8(valUnion.string_value) };
  return { type: 'empty', value: null };
}

export function buildParamUnion(type, rawVal) {
  if (type === 'integer') {
    const s = String(rawVal ?? '').trim();
    if (!/^-?\d+$/.test(s)) {
      throw new Error(`Invalid integer parameter value "${rawVal}"`);
    }
    const bi = BigInt(s);
    if (bi < -9223372036854775808n || bi > 9223372036854775807n) {
      throw new Error(`Integer value "${s}" out of int64 range`);
    }
    const n = Number(s);
    // Preserve full int64 precision outside IEEE-754 safe integer range (WEBP-8).
    return { integer_value: Number.isSafeInteger(n) ? n : s };
  }
  if (type === 'real') {
    const s = String(rawVal ?? '').trim();
    if (!s) throw new Error('Real parameter value cannot be blank');
    const n = Number(s);
    if (!Number.isFinite(n)) {
      throw new Error(`Invalid numeric parameter value "${rawVal}"`);
    }
    return { real_value: n };
  }
  if (type === 'boolean') {
    if (rawVal === true || rawVal === 'true' || rawVal === 1 || rawVal === '1') return { boolean_value: 1 };
    if (rawVal === false || rawVal === 'false' || rawVal === 0 || rawVal === '0') return { boolean_value: 0 };
    throw new Error(`Invalid boolean parameter value "${rawVal}"`);
  }
  if (type === 'string') return { string_value: utf8ToBytes(rawVal) };
  return { empty: {} };
}

export class DroneCanProtocolManager {
  constructor(wasm, { sendTransfer, getLocalNodeId, onUpdate }) {
    this.wasm = wasm;
    this.sendTransfer = sendTransfer;
    this.getLocalNodeId = getLocalNodeId || (() => 126);
    this.onUpdate = onUpdate || (() => {});

    this.nodes = new Map(); // nodeId -> { nodeId, status, info, lastSeenMs, retries, lastReqMs, params: [] }
    this.logs = [];
    this.allocations = new Map(); // nodeId -> uniqueId hex
    this._tidCounter = new Map(); // key -> 0..31
    this._pending = new Map(); // `${dtid}:${server}:${tid}` -> { resolve, reject, timer }

    // Firmware updater + embedded FileServer state
    this.fw = {
      active: false,
      state: 'idle', // idle | requesting | updating | done | failed
      targetNodeId: null,
      filename: '',
      bytes: null,
      readOffset: 0,
      bytesServed: 0,
      chunksServed: 0,
      getInfoHits: 0,
      startedAtMs: 0,
      sawUpdateMode: false,
      imageReadOk: false,
      message: '',
      log: [],
    };
  }

  reset() {
    this.nodes.clear();
    this.logs = [];
    this.allocations.clear();
    for (const p of this._pending.values()) {
      clearTimeout(p.timer);
      p.resolve(null);
    }
    this._pending.clear();
    this.abortFirmwareUpdate('Reset');
    this.onUpdate('reset');
  }

  nextTid(key) {
    const n = (this._tidCounter.get(key) ?? 0) & 0x1F;
    this._tidCounter.set(key, (n + 1) & 0x1F);
    return n;
  }

  sendServiceRequest(typeName, dstNodeId, reqObj, { priority = 24, timeoutMs = 1500, canfd = false } = {}) {
    const typeDef = this.wasm.resolveType(typeName);
    if (!typeDef || typeDef.kind !== 'service') {
      return Promise.reject(new Error(`Unknown service ${typeName}`));
    }
    const localId = this.getLocalNodeId();
    if (!localId) {
      return Promise.reject(new Error('Cannot send service request while local node ID is 0 (anonymous)'));
    }
    const enc = this.wasm.encodePayload(typeDef, 'request', reqObj, !canfd);
    if (!enc.ok) {
      return Promise.reject(new Error(`Encode ${typeName} failed: ${enc.error}`));
    }
    const tid = this.nextTid(`req:${typeDef.dtid}:${dstNodeId}`);
    const key = `${typeDef.dtid}:${dstNodeId}:${tid}`;

    return new Promise((resolve) => {
      const timer = setTimeout(() => {
        this._pending.delete(key);
        resolve(null);
      }, timeoutMs);
      this._pending.set(key, { resolve, timer, typeName });
      this.sendTransfer({
        type: typeDef,
        transferKind: TRANSFER_REQUEST,
        srcNodeId: localId,
        dstNodeId,
        priority,
        transferId: tid,
        canfd,
        payload: enc.payload,
      });
    });
  }

  sendServiceResponse(typeName, requestTransfer, respObj) {
    const typeDef = this.wasm.resolveType(typeName);
    if (!typeDef) return;
    const canfd = Boolean(requestTransfer.canfd);
    const enc = this.wasm.encodePayload(typeDef, 'response', respObj, !canfd);
    if (!enc.ok) return;
    this.sendTransfer({
      type: typeDef,
      transferKind: TRANSFER_RESPONSE,
      srcNodeId: this.getLocalNodeId(),
      dstNodeId: requestTransfer.source,
      priority: requestTransfer.priority,
      transferId: requestTransfer.transferId,
      canfd,
      payload: enc.payload,
    });
  }

  onDecodedTransfer(transfer, decoded, nowMs = Date.now(), { localReplay = false } = {}) {
    if (!decoded || !decoded.ok) return;
    const name = decoded.type.name;

    // APP-8 / WEBP-7: "Local Sniffer Playback (Offline Safe)" must NEVER emit
    // live bus requests/responses or merge replayed nodes into live tables.
    if (localReplay) {
      if (name === 'uavcan.protocol.debug.LogMessage' && transfer.transferKind === TRANSFER_MESSAGE) {
        this._handleLogMessage(transfer, decoded.value, nowMs);
      }
      return;
    }

    // Resolve any matching pending service response addressed to us.
    if (transfer.transferKind === TRANSFER_RESPONSE && transfer.destination === this.getLocalNodeId()) {
      const key = `${transfer.dtid}:${transfer.source}:${transfer.transferId}`;
      const pending = this._pending.get(key);
      if (pending) {
        clearTimeout(pending.timer);
        this._pending.delete(key);
        pending.resolve({ transfer, response: decoded.value });
      }
    }

    if (name === 'uavcan.protocol.NodeStatus' && transfer.transferKind === TRANSFER_MESSAGE) {
      this._handleNodeStatus(transfer.source, decoded.value, nowMs);
    } else if (name === 'uavcan.protocol.GetNodeInfo' && transfer.transferKind === TRANSFER_RESPONSE) {
      this._handleGetNodeInfoResponse(transfer.source, decoded.value, nowMs);
    } else if (name === 'uavcan.protocol.debug.LogMessage' && transfer.transferKind === TRANSFER_MESSAGE) {
      this._handleLogMessage(transfer, decoded.value, nowMs);
    } else if (name === 'uavcan.protocol.dynamic_node_id.Allocation' && transfer.transferKind === TRANSFER_MESSAGE) {
      this._handleAllocation(decoded.value);
    } else if (name === 'uavcan.protocol.file.GetInfo' && transfer.transferKind === TRANSFER_REQUEST) {
      if (transfer.destination === this.getLocalNodeId()) {
        this._handleFileGetInfo(transfer, decoded.value);
      }
    } else if (name === 'uavcan.protocol.file.Read' && transfer.transferKind === TRANSFER_REQUEST) {
      if (transfer.destination === this.getLocalNodeId()) {
        this._handleFileRead(transfer, decoded.value);
      }
    }
  }

  _ensureNode(nodeId) {
    let entry = this.nodes.get(nodeId);
    if (!entry) {
      entry = {
        nodeId,
        status: null,
        info: null,
        name: '',
        uniqueIdHex: '',
        lastSeenMs: 0,
        online: true,
        retries: 5,
        lastReqMs: 0,
        params: [],
        paramsLoading: false,
      };
      this.nodes.set(nodeId, entry);
    }
    return entry;
  }

  _handleNodeStatus(nodeId, msg, nowMs) {
    if (nodeId === 0) return;
    const entry = this._ensureNode(nodeId);
    const restarted = entry.status && msg.uptime_sec < entry.status.uptime_sec;
    if (restarted) {
      entry.info = null;
      entry.retries = 5;
    }
    entry.status = msg;
    entry.lastSeenMs = nowMs;
    entry.online = true;

    // Automatic GetNodeInfo discovery when local node ID is non-zero and node is undiscovered.
    const localId = this.getLocalNodeId();
    if (!entry.info && entry.retries > 0 && localId > 0 && nodeId !== localId && (nowMs - entry.lastReqMs) > 600) {
      entry.lastReqMs = nowMs;
      entry.retries--;
      this.requestNodeInfo(nodeId).catch(() => {});
    }

    // Track remote firmware update mode transitions (SOFTWARE_UPDATE -> OPERATIONAL).
    if (this.fw.active && this.fw.targetNodeId === nodeId && this.fw.state === 'updating') {
      if (msg.mode === 3) {
        if (!this.fw.sawUpdateMode) {
          this.fw.sawUpdateMode = true;
          this._fwLog(`Node ${nodeId} entered MODE_SOFTWARE_UPDATE`);
        }
      } else if (msg.mode === 0 && (this.fw.sawUpdateMode || (this.fw.imageReadOk && this.fw.bytes && this.fw.readOffset >= this.fw.bytes.length))) {
        this.fw.active = false;
        this.fw.bytes = null;
        this.fw.state = 'done';
        this.fw.message = `Firmware update complete — node ${nodeId} returned to MODE_OPERATIONAL`;
        this._fwLog(this.fw.message);
        // Re-fetch GetNodeInfo to show updated firmware version.
        entry.info = null;
        entry.retries = 3;
        this.onUpdate('firmware');
      }
    }

    this.onUpdate('nodes');
  }

  _handleGetNodeInfoResponse(nodeId, resp, nowMs) {
    const entry = this._ensureNode(nodeId);
    entry.info = resp;
    entry.status = resp.status || entry.status;
    entry.name = bytesToUtf8(resp.name);
    entry.uniqueIdHex = resp.hardware_version?.unique_id ? bytesToHex(resp.hardware_version.unique_id) : '';
    entry.lastSeenMs = nowMs;
    entry.online = true;
    if (entry.uniqueIdHex && !/^0+$/.test(entry.uniqueIdHex)) {
      this.allocations.set(nodeId, entry.uniqueIdHex);
    }
    this.onUpdate('nodes');
  }

  _handleLogMessage(transfer, msg, nowMs) {
    this.logs.push({
      tsMs: nowMs,
      nodeId: transfer.source,
      level: msg.level?.value ?? 0,
      levelName: LOG_LEVEL_LABELS[msg.level?.value ?? 0] || String(msg.level?.value ?? 0),
      source: bytesToUtf8(msg.source),
      text: bytesToUtf8(msg.text),
    });
    if (this.logs.length > 500) {
      this.logs.splice(0, this.logs.length - 500);
    }
    this.onUpdate('logs');
  }

  _handleAllocation(msg) {
    if (msg.node_id > 0 && Array.isArray(msg.unique_id) && msg.unique_id.length === 16) {
      this.allocations.set(msg.node_id, bytesToHex(msg.unique_id));
      this.onUpdate('allocations');
    }
  }

  tick(nowMs = Date.now()) {
    let changed = false;
    for (const entry of this.nodes.values()) {
      const isOnline = (nowMs - entry.lastSeenMs) <= 3500;
      if (entry.online !== isOnline) {
        entry.online = isOnline;
        changed = true;
      }
    }
    if (this.fw.active && this.fw.startedAtMs && (nowMs - this.fw.startedAtMs) > 300000) {
      this.abortFirmwareUpdate('Firmware update timed out after 300s');
    }
    if (changed) this.onUpdate('nodes');
  }

  async requestNodeInfo(nodeId) {
    const res = await this.sendServiceRequest('uavcan.protocol.GetNodeInfo', nodeId, {}, { timeoutMs: 1500 });
    return res ? res.response : null;
  }

  async restartNode(nodeId) {
    const res = await this.sendServiceRequest('uavcan.protocol.RestartNode', nodeId, {
      magic_number: '0xACCE551B1E',
    }, { timeoutMs: 1500 });
    return Boolean(res && res.response && res.response.ok);
  }

  async fetchAllParams(nodeId, onProgress = null) {
    const entry = this._ensureNode(nodeId);
    entry.paramsLoading = true;
    entry.params = [];
    this.onUpdate('params');

    const params = [];
    entry.paramsTruncated = false;
    for (let idx = 0; idx < 512; idx++) {
      let res = null;
      for (let attempt = 0; attempt < 3 && !res; attempt++) {
        res = await this.sendServiceRequest('uavcan.protocol.param.GetSet', nodeId, {
          index: idx,
          value: { empty: {} },
          name: [],
        }, { timeoutMs: 1200 });
      }
      if (!res || !res.response) {
        entry.paramsLoading = false;
        this.onUpdate('params');
        return null;
      }
      const r = res.response;
      const pname = bytesToUtf8(r.name);
      if (!pname) break;
      const v = paramValueToDisplay(r.value);
      const def = paramValueToDisplay(r.default_value);
      const min = paramValueToDisplay(r.min_value);
      const max = paramValueToDisplay(r.max_value);
      const p = {
        index: idx,
        name: pname,
        type: v.type,
        value: v.value,
        defaultValue: def.value,
        minValue: min.value,
        maxValue: max.value,
      };
      params.push(p);
      entry.params = params.slice();
      if (onProgress) onProgress(p);
      this.onUpdate('params');
      if (idx === 511) entry.paramsTruncated = true;
    }
    entry.paramsLoading = false;
    this.onUpdate('params');
    return params;
  }

  async setParam(nodeId, name, type, newValue) {
    const res = await this.sendServiceRequest('uavcan.protocol.param.GetSet', nodeId, {
      index: 0,
      value: buildParamUnion(type, newValue),
      name: utf8ToBytes(name),
    }, { timeoutMs: 1500 });
    if (!res || !res.response) return null;
    const r = res.response;
    const v = paramValueToDisplay(r.value);
    const entry = this._ensureNode(nodeId);
    const idx = entry.params.findIndex((p) => p.name === name);
    if (idx >= 0) {
      entry.params[idx] = { ...entry.params[idx], value: v.value };
      this.onUpdate('params');
    }
    return v;
  }

  async executeParamOpcode(nodeId, opcode) {
    const res = await this.sendServiceRequest('uavcan.protocol.param.ExecuteOpcode', nodeId, {
      opcode,
      argument: 0,
    }, { timeoutMs: 2500 });
    return Boolean(res && res.response && res.response.ok);
  }

  /* ---- Embedded FileServer + FirmwareUpdater (PyDroneCAN parity) ---- */

  _fwLog(msg) {
    const t = new Date().toLocaleTimeString('en-GB', { hour12: false });
    this.fw.log.push(`[${t}] ${msg}`);
    if (this.fw.log.length > 200) this.fw.log.shift();
  }

  async startFirmwareUpdate(targetNodeId, filename, bytes) {
    const localId = this.getLocalNodeId();
    if (!localId) {
      throw new Error('Local node ID must be non-zero to serve firmware files');
    }
    const nid = Number(targetNodeId);
    if (!Number.isInteger(nid) || nid < 1 || nid > 127) {
      throw new Error(`Invalid target node ID "${targetNodeId}" (must be an integer 1..127)`);
    }
    if (nid === localId) {
      throw new Error(`Target node ID ${nid} matches the GUI local node ID`);
    }
    const cleanName = String(filename || 'firmware.bin').split(/[\\/]/).pop().slice(0, 40);
    this.fw = {
      active: true,
      state: 'requesting',
      targetNodeId: nid,
      filename: cleanName,
      bytes: bytes instanceof Uint8Array ? bytes : new Uint8Array(bytes),
      readOffset: 0,
      bytesServed: 0,
      chunksServed: 0,
      getInfoHits: 0,
      startedAtMs: Date.now(),
      sawUpdateMode: false,
      imageReadOk: false,
      message: `Requesting BeginFirmwareUpdate on node ${nid}...`,
      log: [],
    };
    this._fwLog(`Staged ${cleanName} (${this.fw.bytes.length} B) on FileServer (node ${localId})`);
    this.onUpdate('firmware');

    let accepted = false;
    for (let attempt = 1; attempt <= 5 && this.fw.active; attempt++) {
      this._fwLog(`Sending BeginFirmwareUpdate.Request to node ${nid} (attempt ${attempt}/5)...`);
      this.onUpdate('firmware');
      const res = await this.sendServiceRequest('uavcan.protocol.file.BeginFirmwareUpdate', nid, {
        source_node_id: localId,
        image_file_remote_path: { path: utf8ToBytes(cleanName) },
      }, { priority: 16, timeoutMs: 1200 });

      if (!this.fw.active) return false;
      if (!res || !res.response) continue;

      const err = res.response.error;
      const errMsg = bytesToUtf8(res.response.optional_error_message);
      if (err === 0 || err === 2) { // ERROR_OK or ERROR_IN_PROGRESS
        accepted = true;
        this.fw.state = 'updating';
        this.fw.message = `Node ${nid} accepted update; serving ${cleanName}...`;
        this._fwLog(`Accepted (error=${err}). Waiting for uavcan.protocol.file.Read requests...`);
        this.onUpdate('firmware');
        break;
      }
      this.fw.active = false;
      this.fw.bytes = null;
      this.fw.state = 'failed';
      this.fw.message = `Node ${nid} refused update (error ${err}${errMsg ? ': ' + errMsg : ''})`;
      this._fwLog(this.fw.message);
      this.onUpdate('firmware');
      return false;
    }

    if (!accepted && this.fw.active) {
      this.fw.active = false;
      this.fw.bytes = null;
      this.fw.state = 'failed';
      this.fw.message = `Node ${nid} did not answer BeginFirmwareUpdate`;
      this._fwLog(this.fw.message);
      this.onUpdate('firmware');
      return false;
    }
    return accepted;
  }

  abortFirmwareUpdate(reason = 'Aborted by user') {
    const wasActive = this.fw.active || this.fw.bytes !== null;
    this.fw.active = false;
    this.fw.bytes = null;
    if (wasActive) {
      this.fw.state = 'failed';
      this.fw.message = reason;
      this._fwLog(reason);
      this.onUpdate('firmware');
    }
  }

  _handleFileGetInfo(transfer, req) {
    const reqPath = bytesToUtf8(req.path?.path);
    // H8: serve ONLY while an update is active AND only to the target node.
    if (this.fw.active && this.fw.bytes && transfer.source === this.fw.targetNodeId &&
        (reqPath === this.fw.filename || reqPath.endsWith('/' + this.fw.filename))) {
      this.fw.getInfoHits++;
      this._fwLog(`file.GetInfo("${reqPath}") from node ${transfer.source} -> ${this.fw.bytes.length} B`);
      this.sendServiceResponse('uavcan.protocol.file.GetInfo', transfer, {
        size: this.fw.bytes.length,
        error: { value: 0 },
        // WEBP-11: FLAG_FILE (1) | FLAG_READABLE (8) = 9 (bit 4 is FLAG_SYMLINK).
        entry_type: { flags: 1 | 8 },
      });
      this.onUpdate('firmware');
    } else {
      this.sendServiceResponse('uavcan.protocol.file.GetInfo', transfer, {
        size: 0,
        error: { value: 2 }, // NOT_FOUND
        entry_type: { flags: 0 },
      });
    }
  }

  _handleFileRead(transfer, req) {
    const reqPath = bytesToUtf8(req.path?.path);
    const offset = Number(req.offset) || 0;
    // H8: serve ONLY while an update is active AND only to the target node.
    if (this.fw.active && this.fw.bytes && transfer.source === this.fw.targetNodeId &&
        (reqPath === this.fw.filename || reqPath.endsWith('/' + this.fw.filename))) {
      const chunk = offset >= this.fw.bytes.length
        ? new Uint8Array(0)
        : this.fw.bytes.subarray(offset, Math.min(this.fw.bytes.length, offset + 256));
      this.sendServiceResponse('uavcan.protocol.file.Read', transfer, {
        error: { value: 0 },
        data: Array.from(chunk),
      });
      this.fw.imageReadOk = true;
      this.fw.chunksServed++;
      this.fw.readOffset = Math.max(this.fw.readOffset, offset + chunk.length);
      this.fw.bytesServed += chunk.length;
      const pct = this.fw.bytes.length ? Math.min(100, (this.fw.readOffset * 100) / this.fw.bytes.length) : 100;
      this.fw.message = `Flashing node ${transfer.source}: ${this.fw.readOffset} / ${this.fw.bytes.length} B (${pct.toFixed(1)}%)`;
      if (this.fw.chunksServed === 1 || chunk.length < 256 || this.fw.chunksServed % 8 === 0) {
        this._fwLog(`file.Read @ ${offset} (+${chunk.length} B) -> ${pct.toFixed(1)}%`);
      }
      this.onUpdate('firmware');
    } else {
      this.sendServiceResponse('uavcan.protocol.file.Read', transfer, {
        error: { value: 2 },
        data: [],
      });
    }
  }
}

/* ---- In-browser Demo DroneCAN Bus Simulator (uses real WASM codecs) ---- */

export class DemoBusSimulator {
  constructor(wasm, onBusFrame) {
    this.wasm = wasm;
    this.onBusFrame = onBusFrame;
    this._timer = null;
    this._tickCount = 0;
    this._tids = new Map();
    this._startMs = Date.now();
    this.bridgeConfig = {
      type: 'status',
      device: 'twai-bridge (Demo Bus)',
      hardware: 'ESP32-C3 (Simulated)',
      firmware_version: '0.1.0-demo',
      ip: '10.65.82.1',
      dhcp_range: '10.65.82.128-10.65.82.192',
      udp_mcast: '239.65.82.0:57732',
      transport: 'demo-in-browser',
      wifi_ssid: 'twai-bridge DEMO01',
      wifi_password_set: true,
      wifi_password_visible: false,
      can_bitrate: 1000000,
      can_bitrate_active: 1000000,
      can_fd: false,
      node_mode: 'static',
      node_id: 127,
      static_node_id: 127,
      preferred_node_id: 0,
      allocator_min_id: 1,
      allocator_max_id: 125,
    };

    this.nodes = {
      127: {
        id: 127,
        name: 'org.sfwa.twai_bridge',
        swMajor: 0, swMinor: 1, vcs: 0x00000000, crc: '0',
        hwMajor: 1, hwMinor: 0,
        uid: [0x53, 0x46, 0x57, 0x41, 0x00, 0x42, 0x52, 0x49, 0x44, 0x47, 0x45, 0x00, 0x00, 0x00, 0x00, 0x7F],
        health: 0, mode: 0, vssc: 0, uptime: 12,
        params: [],
        ota: null,
      },
      42: {
        id: 42,
        name: 'org.sfwa.airspeed',
        swMajor: 1, swMinor: 4, vcs: 0x3A91C0DE, crc: '0x1122334455667788',
        hwMajor: 2, hwMinor: 1,
        uid: [0x53, 0x46, 0x57, 0x41, 0x00, 0x41, 0x49, 0x52, 0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x42],
        health: 0, mode: 0, vssc: 0, uptime: 120,
        params: [
          { name: 'CAN_NODE_ID', type: 'integer', value: 42, defaultValue: 0, minValue: 0, maxValue: 125 },
          { name: 'PITOT_CAL_SCALE', type: 'real', value: 1.015, defaultValue: 1.0, minValue: 0.5, maxValue: 1.5 },
          { name: 'PUB_RATE_HZ', type: 'integer', value: 25, defaultValue: 20, minValue: 1, maxValue: 100 },
          { name: 'HEATER_ENABLE', type: 'boolean', value: true, defaultValue: false, minValue: null, maxValue: null },
        ],
        ota: null,
      },
      51: {
        id: 51,
        name: 'org.sfwa.globalnav',
        swMajor: 2, swMinor: 0, vcs: 0xBEEF2026, crc: '0xAABBCCDDEEFF0011',
        hwMajor: 1, hwMinor: 3,
        uid: [0x53, 0x46, 0x57, 0x41, 0x00, 0x47, 0x4E, 0x53, 0x53, 0x10, 0x20, 0x30, 0x40, 0x50, 0x60, 0x51],
        health: 1, mode: 0, vssc: 0x0004, uptime: 482,
        params: [
          { name: 'GNSS_CONSTELLATION', type: 'integer', value: 7, defaultValue: 7, minValue: 1, maxValue: 15 },
          { name: 'MAG_DECLINATION', type: 'real', value: 11.4, defaultValue: 0.0, minValue: -180.0, maxValue: 180.0 },
          { name: 'RTK_ENABLED', type: 'boolean', value: false, defaultValue: false, minValue: null, maxValue: null },
        ],
        ota: null,
      },
      18: {
        id: 18,
        name: 'org.sfwa.stabesc',
        swMajor: 0, swMinor: 9, vcs: 0x00F0C123, crc: '0x0F1E2D3C4B5A6978',
        hwMajor: 1, hwMinor: 0,
        uid: [0x53, 0x46, 0x57, 0x41, 0x00, 0x45, 0x53, 0x43, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x18],
        health: 0, mode: 0, vssc: 0, uptime: 95,
        rpm: 3200,
        params: [
          { name: 'ESC_INDEX', type: 'integer', value: 0, defaultValue: 0, minValue: 0, maxValue: 15 },
          { name: 'POLE_PAIRS', type: 'integer', value: 7, defaultValue: 7, minValue: 1, maxValue: 24 },
          { name: 'FOC_KP', type: 'real', value: 0.42, defaultValue: 0.4, minValue: 0.01, maxValue: 5.0 },
        ],
        ota: null,
      },
    };
  }

  _nextTid(key) {
    const v = (this._tids.get(key) ?? 0) & 0x1F;
    this._tids.set(key, (v + 1) & 0x1F);
    return v;
  }

  _emitTransfer(srcNodeId, typeName, transferKind, obj, { dstNodeId = 0, priority = 20, transferId = null, canfd = false } = {}) {
    const typeDef = this.wasm.resolveType(typeName);
    if (!typeDef) return;
    const partName = transferKind === TRANSFER_RESPONSE ? 'response' : (transferKind === TRANSFER_REQUEST ? 'request' : 'message');
    const enc = this.wasm.encodePayload(typeDef, partName, obj, !canfd);
    if (!enc.ok) return;
    const tid = transferId !== null ? transferId : this._nextTid(`${srcNodeId}:${transferKind}:${typeDef.dtid}:${dstNodeId}`);
    const nowUs = BigInt(Date.now()) * 1000n;
    const frames = this.wasm.segmentTransfer({
      type: typeDef,
      transferKind,
      srcNodeId,
      dstNodeId,
      priority,
      transferId: tid,
      canfd,
      payload: enc.payload,
      nowUs,
    });
    for (let i = 0; i < frames.length; i++) {
      const f = frames[i];
      this.onBusFrame({
        timestampUs: nowUs + BigInt(i * 150),
        canId: f.canId,
        extended: true,
        canfd: f.canfd,
        dir: 'rx',
        iface: 0,
        data: f.data,
        udp: f.udp,
      });
    }
  }

  getStatusPayload() {
    return {
      ...this.bridgeConfig,
      allocations: Object.values(this.nodes).map((n) => ({
        node_id: n.id,
        unique_id: bytesToHex(n.uid),
      })),
    };
  }

  start() {
    if (this._timer) return;
    this._tickCount = 0;
    this._step();
    this._timer = setInterval(() => this._step(), 250);
  }

  stop() {
    if (this._timer) {
      clearInterval(this._timer);
      this._timer = null;
    }
  }

  _step() {
    this._tickCount++;
    const tSec = (Date.now() - this._startMs) / 1000;

    // 4 Hz telemetry: airspeed static pressure & differential pressure, ESC status
    const dp = 240 + 45 * Math.sin(tSec * 0.9);
    const sp = 101325 + 12 * Math.cos(tSec * 0.3);
    this._emitTransfer(42, 'uavcan.equipment.air_data.RawAirData', TRANSFER_MESSAGE, {
      flags: 0,
      static_pressure: sp,
      differential_pressure: dp,
      static_pressure_sensor_temperature: 294.5,
      differential_pressure_sensor_temperature: 295.1,
      static_air_temperature: 291.2 + 0.4 * Math.sin(tSec * 0.2),
      pitot_temperature: 308.0,
      covariance: [],
    }, { priority: 16 });

    const esc = this.nodes[18];
    const rpm = Math.round(esc.rpm + 180 * Math.sin(tSec * 1.4));
    this._emitTransfer(18, 'uavcan.equipment.esc.Status', TRANSFER_MESSAGE, {
      error_count: 0,
      voltage: 23.4 - 0.1 * Math.sin(tSec * 0.5),
      current: 6.2 + 1.5 * Math.sin(tSec * 1.4),
      temperature: 312.5,
      rpm,
      power_rating_pct: 38,
      esc_index: 0,
    }, { priority: 18 });

    // 2 Hz: GNSS Fix2 + magnetic field
    if (this._tickCount % 2 === 0) {
      this._emitTransfer(51, 'uavcan.equipment.gnss.Fix2', TRANSFER_MESSAGE, {
        timestamp: { usec: Date.now() * 1000 },
        gnss_timestamp: { usec: Date.now() * 1000 },
        gnss_time_standard: 2,
        num_leap_seconds: 18,
        longitude_deg_1e8: Math.round(15120930000 + 2500 * Math.cos(tSec * 0.2)),
        latitude_deg_1e8: Math.round(-3386880000 + 2500 * Math.sin(tSec * 0.2)),
        height_ellipsoid_mm: 58400,
        height_msl_mm: 42100 + Math.round(350 * Math.sin(tSec * 0.4)),
        ned_velocity: [14.2, 0.8 * Math.sin(tSec), -0.1],
        sats_used: 14,
        status: 3,
        mode: 0,
        sub_mode: 0,
        covariance: [0.8, 0.8, 1.4],
        pdop: 1.25,
        ecef_position_velocity: [],
      }, { priority: 16 });
    }

    // 1 Hz: NodeStatus from all 3 nodes
    if (this._tickCount % 4 === 1) {
      for (const n of Object.values(this.nodes)) {
        n.uptime++;
        this._emitTransfer(n.id, 'uavcan.protocol.NodeStatus', TRANSFER_MESSAGE, {
          uptime_sec: n.uptime,
          health: n.health,
          mode: n.mode,
          sub_mode: 0,
          vendor_specific_status_code: n.vssc,
        }, { priority: 24 });
      }
    }

    // Periodic LogMessage every ~5 seconds
    if (this._tickCount % 20 === 6) {
      this._emitTransfer(51, 'uavcan.protocol.debug.LogMessage', TRANSFER_MESSAGE, {
        level: { value: 2 },
        source: utf8ToBytes('gnss'),
        text: utf8ToBytes('RTK base correction stream not present; operating in 3D fix'),
      }, { priority: 28 });
    }

    // Drive active simulated OTA firmware update pulls
    for (const n of Object.values(this.nodes)) {
      if (n.ota && n.ota.active && !n.ota.inFlight) {
        n.ota.inFlight = true;
        this._emitTransfer(n.id, 'uavcan.protocol.file.Read', TRANSFER_REQUEST, {
          offset: n.ota.offset,
          path: { path: utf8ToBytes(n.ota.path) },
        }, { dstNodeId: n.ota.serverNodeId, priority: 16 });
      }
    }
  }

  // Handle a decoded transfer transmitted by the GUI onto the demo bus.
  onGuiTransfer(transfer, decoded) {
    if (!decoded || !decoded.ok) return;
    const name = decoded.type.name;

    if (name === 'uavcan.equipment.esc.RawCommand' && transfer.transferKind === TRANSFER_MESSAGE) {
      const cmd0 = decoded.value.cmd?.[0] ?? 0;
      this.nodes[18].rpm = Math.max(0, Math.round(Math.abs(cmd0) * 1.1));
      return;
    }

    if (transfer.transferKind === TRANSFER_RESPONSE && name === 'uavcan.protocol.file.Read') {
      const n = this.nodes[transfer.destination];
      if (n && n.ota && n.ota.active) {
        n.ota.inFlight = false;
        const err = decoded.value.error?.value ?? 1;
        const data = decoded.value.data || [];
        if (err !== 0) {
          n.ota.active = false;
          n.mode = 0;
          return;
        }
        n.ota.offset += data.length;
        if (data.length < 256) {
          // Simulated flash verify + reboot into new firmware version!
          n.ota.active = false;
          n.swMinor += 1;
          n.uptime = 0;
          n.mode = 0;
          setTimeout(() => {
            this._emitTransfer(n.id, 'uavcan.protocol.NodeStatus', TRANSFER_MESSAGE, {
              uptime_sec: 0, health: 0, mode: 0, sub_mode: 0, vendor_specific_status_code: 0,
            }, { priority: 24 });
            this._emitTransfer(n.id, 'uavcan.protocol.debug.LogMessage', TRANSFER_MESSAGE, {
              level: { value: 1 },
              source: utf8ToBytes('mubl'),
              text: utf8ToBytes(`Booted updated image v${n.swMajor}.${n.swMinor} (${n.ota.offset} B)`),
            }, { priority: 26 });
          }, 300);
        }
      }
      return;
    }

    if (transfer.transferKind !== TRANSFER_REQUEST) return;
    const node = this.nodes[transfer.destination];
    if (!node) return;

    if (name === 'uavcan.protocol.GetNodeInfo') {
      this._emitTransfer(node.id, 'uavcan.protocol.GetNodeInfo', TRANSFER_RESPONSE, {
        status: {
          uptime_sec: node.uptime,
          health: node.health,
          mode: node.mode,
          sub_mode: 0,
          vendor_specific_status_code: node.vssc,
        },
        software_version: {
          major: node.swMajor,
          minor: node.swMinor,
          optional_field_flags: 3,
          vcs_commit: node.vcs,
          image_crc: node.crc,
        },
        hardware_version: {
          major: node.hwMajor,
          minor: node.hwMinor,
          unique_id: node.uid,
          certificate_of_authenticity: [],
        },
        name: utf8ToBytes(node.name),
      }, { dstNodeId: transfer.source, priority: transfer.priority, transferId: transfer.transferId });
    } else if (name === 'uavcan.protocol.RestartNode') {
      const ok = String(decoded.value.magic_number) === String(0xACCE551B1E);
      if (ok) node.uptime = 0;
      this._emitTransfer(node.id, 'uavcan.protocol.RestartNode', TRANSFER_RESPONSE, { ok }, {
        dstNodeId: transfer.source, priority: transfer.priority, transferId: transfer.transferId,
      });
    } else if (name === 'uavcan.protocol.param.GetSet') {
      const req = decoded.value;
      const reqName = bytesToUtf8(req.name);
      let p = reqName ? node.params.find((x) => x.name === reqName) : node.params[req.index];
      if (!p) {
        this._emitTransfer(node.id, 'uavcan.protocol.param.GetSet', TRANSFER_RESPONSE, {
          value: { empty: {} }, default_value: { empty: {} },
          max_value: { empty: {} }, min_value: { empty: {} }, name: [],
        }, { dstNodeId: transfer.source, priority: transfer.priority, transferId: transfer.transferId });
        return;
      }
      const newV = paramValueToDisplay(req.value);
      if (newV.type !== 'empty') {
        p.value = newV.value;
      }
      const numVal = (v) => (v === null || v === undefined ? { empty: {} }
        : (p.type === 'real' ? { real_value: Number(v) } : { integer_value: Number(v) }));
      this._emitTransfer(node.id, 'uavcan.protocol.param.GetSet', TRANSFER_RESPONSE, {
        value: buildParamUnion(p.type, p.value),
        default_value: buildParamUnion(p.type, p.defaultValue),
        max_value: numVal(p.maxValue),
        min_value: numVal(p.minValue),
        name: utf8ToBytes(p.name),
      }, { dstNodeId: transfer.source, priority: transfer.priority, transferId: transfer.transferId });
    } else if (name === 'uavcan.protocol.param.ExecuteOpcode') {
      if (decoded.value.opcode === 1) {
        for (const p of node.params) p.value = p.defaultValue;
      }
      this._emitTransfer(node.id, 'uavcan.protocol.param.ExecuteOpcode', TRANSFER_RESPONSE, {
        argument: 0, ok: true,
      }, { dstNodeId: transfer.source, priority: transfer.priority, transferId: transfer.transferId });
    } else if (name === 'uavcan.protocol.file.BeginFirmwareUpdate') {
      const pathStr = bytesToUtf8(decoded.value.image_file_remote_path?.path);
      const serverNodeId = decoded.value.source_node_id || transfer.source;
      node.mode = 3; // MODE_SOFTWARE_UPDATE
      node.ota = { active: true, path: pathStr, serverNodeId, offset: 0, inFlight: false };
      this._emitTransfer(node.id, 'uavcan.protocol.file.BeginFirmwareUpdate', TRANSFER_RESPONSE, {
        error: 0, optional_error_message: [],
      }, { dstNodeId: transfer.source, priority: transfer.priority, transferId: transfer.transferId });
      // Immediately announce SOFTWARE_UPDATE and probe file.GetInfo.
      this._emitTransfer(node.id, 'uavcan.protocol.NodeStatus', TRANSFER_MESSAGE, {
        uptime_sec: node.uptime, health: 0, mode: 3, sub_mode: 0, vendor_specific_status_code: 0,
      }, { priority: 24 });
      this._emitTransfer(node.id, 'uavcan.protocol.file.GetInfo', TRANSFER_REQUEST, {
        path: { path: utf8ToBytes(pathStr) },
      }, { dstNodeId: serverNodeId, priority: 16 });
    }
  }
}
