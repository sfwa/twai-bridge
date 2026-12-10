/* Timestamped CAN/DroneCAN capture store (localStorage), filtered export,
 * vector upload parser, and timed replay controller.
 *
 * Wire format: twai-bridge-capture-v1 (NDJSON or JSON object).
 */

import { bytesToHex, decodeCanId, hexToBytes } from './wasm_bridge.js';

export const CAPTURE_FORMAT = 'twai-bridge-capture-v1';
export const STORAGE_KEY = 'sfwa.twai_bridge.capture.v1';
export const DEFAULT_MAX_FRAMES = 5000;
export const MIN_MAX_FRAMES = 100;
export const MAX_MAX_FRAMES = 500000;
export const DEFAULT_STORAGE_BUDGET_BYTES = 1800000; // ~1.8 MB safe across browsers

export function clampMaxFrames(val, fallback = DEFAULT_MAX_FRAMES) {
  const n = Number(val);
  if (!Number.isFinite(n)) return fallback;
  return Math.max(MIN_MAX_FRAMES, Math.min(MAX_MAX_FRAMES, Math.trunc(n)));
}

export function frameToRecord(frame, baseTsUs = 0n) {
  const tsUs = typeof frame.timestampUs === 'bigint'
    ? frame.timestampUs
    : BigInt(Math.max(0, Math.floor(frame.timestampUs || 0)));
  const relUs = tsUs >= baseTsUs ? tsUs - baseTsUs : 0n;
  const dataBytes = frame.data instanceof Uint8Array ? frame.data : new Uint8Array(frame.data || []);
  const udpBytes = frame.udp instanceof Uint8Array ? frame.udp : new Uint8Array(frame.udp || []);
  return {
    ts_us: Number(tsUs),
    rel_us: Number(relUs),
    dir: frame.dir === 'tx' ? 'tx' : 'rx',
    iface: frame.iface || 0,
    can_id: '0x' + (frame.canId >>> 0).toString(16).toUpperCase().padStart(8, '0'),
    extended: frame.extended !== false,
    canfd: Boolean(frame.canfd),
    data: bytesToHex(dataBytes),
    udp: udpBytes.length ? bytesToHex(udpBytes) : undefined,
  };
}

export function recordToFrame(rec, wasm = null) {
  let canId;
  let extended = rec.extended !== false;
  let canfd = Boolean(rec.canfd);
  let data;
  let udp;

  if (typeof rec.can_id === 'string') {
    canId = parseInt(rec.can_id, rec.can_id.startsWith('0x') || rec.can_id.startsWith('0X') ? 16 : 10) >>> 0;
  } else {
    canId = (Number(rec.can_id) || 0) >>> 0;
  }

  if (rec.udp && wasm) {
    const rawUdp = hexToBytes(rec.udp);
    const u = wasm.udpUnpack(rawUdp);
    if (u.ok) {
      canId = u.canId;
      extended = u.extended;
      canfd = u.canfd;
      data = u.data;
      udp = u.udp;
    }
  }
  if (!data) {
    data = hexToBytes(rec.data || '');
  }
  if (!udp && wasm) {
    udp = wasm.udpPack({ canId, extended, canfd, data });
  }
  const tsUs = BigInt(Math.max(0, Math.floor(Number(rec.ts_us ?? rec.rel_us ?? 0))));
  const relUs = BigInt(Math.max(0, Math.floor(Number(rec.rel_us ?? 0))));
  return {
    timestampUs: tsUs,
    relUs,
    dir: rec.dir === 'tx' ? 'tx' : 'rx',
    iface: Number(rec.iface) || 0,
    canId,
    extended,
    canfd,
    data,
    udp: udp || new Uint8Array(0),
  };
}

export function parseNodeFilter(spec) {
  if (!spec || !String(spec).trim()) return null;
  const set = new Set();
  for (const part of String(spec).split(',')) {
    const s = part.trim();
    if (!s) continue;
    const range = s.match(/^(\d+)\s*-\s*(\d+)$/);
    if (range) {
      const a = Math.max(0, Math.min(127, parseInt(range[1], 10)));
      const b = Math.max(0, Math.min(127, parseInt(range[2], 10)));
      for (let i = Math.min(a, b); i <= Math.max(a, b); i++) set.add(i);
    } else if (/^\d+$/.test(s)) {
      set.add(parseInt(s, 10));
    }
  }
  return set.size ? set : null;
}

export function filterCapturedFrames(frames, filters = {}, wasm = null) {
  if (!frames.length) return [];
  const baseTs = frames[0].timestampUs;
  const startSec = filters.startSec !== '' && filters.startSec !== undefined && filters.startSec !== null
    ? Number(filters.startSec) : null;
  const endSec = filters.endSec !== '' && filters.endSec !== undefined && filters.endSec !== null
    ? Number(filters.endSec) : null;
  const nodeMin = filters.nodeMin !== '' && filters.nodeMin !== undefined && filters.nodeMin !== null
    ? Number(filters.nodeMin) : null;
  const nodeMax = filters.nodeMax !== '' && filters.nodeMax !== undefined && filters.nodeMax !== null
    ? Number(filters.nodeMax) : null;
  const nodeSet = parseNodeFilter(filters.nodeList);
  const nodeMatch = filters.nodeMatch || 'either'; // 'src' | 'dst' | 'either'
  const trafficType = filters.trafficType || 'all'; // 'all' | 'message' | 'request' | 'response' | 'anonymous'
  const dirFilter = filters.dir || 'all'; // 'all' | 'rx' | 'tx'
  const dtidSet = filters.dtidSet instanceof Set && filters.dtidSet.size > 0 && !filters.dtidAll
    ? filters.dtidSet : null;
  const dtidFilter = (filters.dtidQuery || '').trim().toLowerCase();
  const dtidIsAll = Boolean(filters.dtidAll) || dtidFilter === 'all' || dtidFilter === '*';

  return frames.filter((f) => {
    if (dirFilter !== 'all' && f.dir !== dirFilter) return false;
    const relSec = Number(f.timestampUs - baseTs) / 1e6;
    if (startSec !== null && !Number.isNaN(startSec) && relSec < startSec) return false;
    if (endSec !== null && !Number.isNaN(endSec) && relSec > endSec) return false;

    const idInfo = decodeCanId(f.canId);
    if (trafficType === 'message' && (idInfo.isService || idInfo.isAnonymous)) return false;
    if (trafficType === 'request' && (!idInfo.isService || idInfo.transferKind !== 1)) return false;
    if (trafficType === 'response' && (!idInfo.isService || idInfo.transferKind !== 0)) return false;
    if (trafficType === 'anonymous' && !idInfo.isAnonymous) return false;

    const matchNode = (nid) => {
      if (nodeMin !== null && !Number.isNaN(nodeMin) && nid < nodeMin) return false;
      if (nodeMax !== null && !Number.isNaN(nodeMax) && nid > nodeMax) return false;
      if (nodeSet && !nodeSet.has(nid)) return false;
      return true;
    };
    const hasNodeFilter = (nodeMin !== null && !Number.isNaN(nodeMin)) ||
      (nodeMax !== null && !Number.isNaN(nodeMax)) || Boolean(nodeSet);
    if (hasNodeFilter) {
      if (nodeMatch === 'src') {
        if (!matchNode(idInfo.srcNodeId)) return false;
      } else if (nodeMatch === 'dst') {
        if (!idInfo.isService || !matchNode(idInfo.dstNodeId)) return false;
      } else {
        const okSrc = matchNode(idInfo.srcNodeId);
        const okDst = idInfo.isService && matchNode(idInfo.dstNodeId);
        if (!okSrc && !okDst) return false;
      }
    }

    if (dtidSet) {
      const typeDef = wasm ? wasm.lookupByTransfer(idInfo.transferKind, idInfo.dtid) : null;
      if (!typeDef || !dtidSet.has(typeDef.name)) return false;
    } else if (dtidFilter && !dtidIsAll) {
      const typeDef = wasm ? wasm.lookupByTransfer(idInfo.transferKind, idInfo.dtid) : null;
      const hay = `${idInfo.dtid} ${typeDef ? typeDef.name.toLowerCase() : ''}`;
      if (!hay.includes(dtidFilter)) return false;
    }

    return true;
  });
}

export function exportCaptureNdjson(frames, meta = {}) {
  const baseTs = frames.length ? frames[0].timestampUs : 0n;
  const header = {
    format: CAPTURE_FORMAT,
    version: 1,
    exported_at: new Date().toISOString(),
    codec: meta.codec || 'sfwa',
    frame_count: frames.length,
    filters: meta.filters || {},
  };
  const lines = [JSON.stringify(header)];
  for (const f of frames) {
    lines.push(JSON.stringify(frameToRecord(f, baseTs)));
  }
  return lines.join('\n') + '\n';
}

export function exportCaptureJson(frames, meta = {}) {
  const baseTs = frames.length ? frames[0].timestampUs : 0n;
  return JSON.stringify({
    format: CAPTURE_FORMAT,
    version: 1,
    exported_at: new Date().toISOString(),
    codec: meta.codec || 'sfwa',
    frame_count: frames.length,
    filters: meta.filters || {},
    frames: frames.map((f) => frameToRecord(f, baseTs)),
  }, null, 2) + '\n';
}

export function parseCaptureVector(text, wasm = null) {
  const trimmed = String(text || '').trim();
  if (!trimmed) {
    throw new Error('Empty capture file');
  }
  let meta = { format: CAPTURE_FORMAT, version: 1 };
  let records = [];

  if (trimmed.startsWith('{') && !trimmed.includes('\n{')) {
    const parsed = JSON.parse(trimmed);
    if (Array.isArray(parsed.frames)) {
      meta = { ...parsed };
      delete meta.frames;
      records = parsed.frames;
    } else if (parsed.can_id !== undefined) {
      records = [parsed];
    } else {
      throw new Error('Unrecognized JSON capture object (missing frames array)');
    }
  } else if (trimmed.startsWith('[')) {
    records = JSON.parse(trimmed);
  } else {
    const lines = trimmed.split(/\r?\n/);
    for (let i = 0; i < lines.length; i++) {
      const line = lines[i].trim();
      if (!line) continue;
      const obj = JSON.parse(line);
      if (obj.format === CAPTURE_FORMAT && obj.can_id === undefined) {
        meta = obj;
      } else if (obj.can_id !== undefined || obj.udp !== undefined) {
        records.push(obj);
      }
    }
  }

  const frames = records.map((r) => recordToFrame(r, wasm));
  // Normalize timestamps so playback deltas are monotonic and non-negative.
  if (frames.length > 0) {
    const base = frames[0].timestampUs;
    for (const f of frames) {
      if (f.relUs === 0n && f.timestampUs >= base) {
        f.relUs = f.timestampUs - base;
      }
    }
  }
  return { meta, frames };
}

export class CaptureStore {
  constructor(storage = null, { maxFrames = DEFAULT_MAX_FRAMES, budgetBytes = DEFAULT_STORAGE_BUDGET_BYTES } = {}) {
    this.storage = storage || (typeof globalThis.localStorage !== 'undefined' ? globalThis.localStorage : null);
    this.maxFrames = clampMaxFrames(maxFrames, DEFAULT_MAX_FRAMES);
    this.budgetBytes = budgetBytes;
    this._buf = [];
    this._head = 0;
    this.recording = true;
    this.autoPersist = true;
    this._dirty = false;
    this._lastPersistBytes = 0;
    this._lastPersistCount = 0;
  }

  get count() {
    return this._buf.length - this._head;
  }

  get frames() {
    if (this._head > 0) {
      this._buf = this._buf.slice(this._head);
      this._head = 0;
    }
    return this._buf;
  }

  set frames(arr) {
    this._buf = Array.isArray(arr) ? arr : [];
    this._head = 0;
  }

  setMaxFrames(nextMax) {
    const clamped = clampMaxFrames(nextMax, this.maxFrames);
    this.maxFrames = clamped;
    const excess = this.count - this.maxFrames;
    if (excess > 0) {
      this._head += excess;
      if (this._head >= 1024 || this._head >= this._buf.length) {
        this._buf = this._buf.slice(this._head);
        this._head = 0;
      }
      this._dirty = true;
    }
    return this.maxFrames;
  }

  append(frame) {
    if (!this.recording) return;
    this._buf.push(frame);
    if (this.count > this.maxFrames) {
      this._head += this.count - this.maxFrames;
      if (this._head >= 2048 && this._head >= this.maxFrames) {
        this._buf = this._buf.slice(this._head);
        this._head = 0;
      }
    }
    this._dirty = true;
  }

  clear() {
    this._buf = [];
    this._head = 0;
    this._dirty = false;
    this._lastPersistBytes = 0;
    this._lastPersistCount = 0;
    if (this.storage) {
      try {
        this.storage.removeItem(STORAGE_KEY);
      } catch {
        // Ignore storage quota / privacy mode errors.
      }
    }
  }

  persist(codecName = 'sfwa', { force = false } = {}) {
    if (!this.storage) return this._lastPersistBytes;
    if (!force && (!this.autoPersist || !this._dirty)) return this._lastPersistBytes;
    const total = this.count;
    const savedAt = new Date().toISOString();
    const headerReserve = 160;
    let startIdx = this._buf.length;
    let estBytes = headerReserve;

    // Walk backwards from newest frame so large RAM buffers (e.g. 100k+ frames)
    // only inspect the newest tail that fits inside localStorage budgetBytes.
    for (let i = this._buf.length - 1; i >= this._head; i--) {
      const lineLen = JSON.stringify(frameToRecord(this._buf[i], 0n)).length + 1;
      if (estBytes + lineLen > this.budgetBytes && startIdx < this._buf.length) {
        break;
      }
      if (estBytes + lineLen > this.budgetBytes) {
        break;
      }
      estBytes += lineLen;
      startIdx = i;
    }

    const sliceCount = this._buf.length - startIdx;
    const baseTs = sliceCount > 0 ? this._buf[startIdx].timestampUs : 0n;
    const header = JSON.stringify({
      format: CAPTURE_FORMAT,
      version: 1,
      saved_at: savedAt,
      codec: codecName,
      frame_count: sliceCount,
    });
    const lines = [header];
    for (let i = startIdx; i < this._buf.length; i++) {
      lines.push(JSON.stringify(frameToRecord(this._buf[i], baseTs)));
    }
    const payload = lines.join('\n');

    try {
      this.storage.setItem(STORAGE_KEY, payload);
      this._lastPersistBytes = payload.length;
      this._lastPersistCount = sliceCount;
      this._dirty = false;
    } catch {
      // If browser quota is tighter than budgetBytes, retry once with the newest half
      // of the persist slice without discarding in-RAM frames.
      if (sliceCount > 64) {
        const halfStart = startIdx + Math.floor(sliceCount / 2);
        const halfSlice = this._buf.slice(halfStart);
        try {
          const compact = exportCaptureNdjson(halfSlice, { codec: codecName });
          this.storage.setItem(STORAGE_KEY, compact);
          this._lastPersistBytes = compact.length;
          this._lastPersistCount = halfSlice.length;
          this._dirty = false;
        } catch {
          // Keep all frames in RAM even if localStorage is unavailable or full.
        }
      } else if (total === 0) {
        this._dirty = false;
      }
    }
    return this._lastPersistBytes;
  }

  restore(wasm = null) {
    if (!this.storage) return 0;
    try {
      const raw = this.storage.getItem(STORAGE_KEY);
      if (!raw) return 0;
      const parsed = parseCaptureVector(raw, wasm);
      this._buf = parsed.frames.slice(-this.maxFrames);
      this._head = 0;
      this._lastPersistBytes = raw.length;
      this._lastPersistCount = this.count;
      this._dirty = false;
      return this.count;
    } catch {
      return 0;
    }
  }

  getStats() {
    const frameCount = this.count;
    const durationSec = frameCount >= 2
      ? Number(this._buf[this._buf.length - 1].timestampUs - this._buf[this._head].timestampUs) / 1e6
      : 0;
    return {
      frameCount,
      maxFrames: this.maxFrames,
      persistedFrames: this._lastPersistCount,
      persistedBytes: this._lastPersistBytes,
      budgetBytes: this.budgetBytes,
      durationSec,
    };
  }
}

export class ReplayController {
  constructor({ onEmitFrame, onStateChange }) {
    this.onEmitFrame = onEmitFrame;
    this.onStateChange = onStateChange || (() => {});
    this.frames = [];
    this.meta = null;
    this.index = 0;
    this.playing = false;
    this.speed = 1.0; // 0 means burst / max speed
    this.loop = false;
    this.target = 'local'; // 'local' | 'tx'
    this._timer = null;
  }

  load(frames, meta = null) {
    this.stop();
    this.frames = frames.slice();
    this.meta = meta;
    this.index = 0;
    this._notify();
  }

  play() {
    if (!this.frames.length) return;
    if (this.index >= this.frames.length) this.index = 0;
    this.playing = true;
    this._notify();
    this._scheduleNext();
  }

  pause() {
    this.playing = false;
    if (this._timer) {
      clearTimeout(this._timer);
      this._timer = null;
    }
    this._notify();
  }

  stop() {
    this.pause();
    this.index = 0;
    this._notify();
  }

  step() {
    if (!this.frames.length) return;
    if (this.index >= this.frames.length) this.index = 0;
    this.onEmitFrame(this.frames[this.index], this.target);
    this.index++;
    this._notify();
  }

  seek(idx) {
    this.index = Math.max(0, Math.min(this.frames.length, idx));
    this._notify();
  }

  _scheduleNext() {
    if (!this.playing) return;
    if (this.index >= this.frames.length) {
      if (this.loop && this.frames.length > 0) {
        this.index = 0;
      } else {
        this.pause();
        return;
      }
    }

    const current = this.frames[this.index];
    this.onEmitFrame(current, this.target);
    this.index++;
    this._notify();

    if (this.index >= this.frames.length) {
      if (this.loop) {
        this._timer = setTimeout(() => {
          this.index = 0;
          this._scheduleNext();
        }, 250);
      } else {
        this.pause();
      }
      return;
    }

    let delayMs = 0;
    if (this.speed > 0) {
      const prevTs = current.relUs ?? current.timestampUs;
      const nextTs = this.frames[this.index].relUs ?? this.frames[this.index].timestampUs;
      const deltaUs = nextTs > prevTs ? Number(nextTs - prevTs) : 0;
      delayMs = Math.min(5000, Math.max(0, (deltaUs / 1000) / this.speed));
    }
    this._timer = setTimeout(() => this._scheduleNext(), delayMs);
  }

  _notify() {
    this.onStateChange({
      playing: this.playing,
      index: this.index,
      total: this.frames.length,
      speed: this.speed,
      loop: this.loop,
      target: this.target,
    });
  }
}
