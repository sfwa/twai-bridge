/* Timestamped CAN/DroneCAN capture store (IndexedDB), filtered export,
 * vector upload parser, and timed replay controller.
 *
 * Export/replay wire format: twai-bridge-capture-v1 (NDJSON or JSON object).
 * Browser persistence: chunked compact binary records ("TCH1") in IndexedDB
 * (23 bytes per 8-byte Classic CAN frame, async off-main-thread writes, with
 * automatic one-time migration from legacy localStorage captures).
 */

import { bytesToHex, decodeCanId, hexToBytes } from './wasm_bridge.js';

export const CAPTURE_FORMAT = 'twai-bridge-capture-v1';
export const LEGACY_STORAGE_KEY = 'sfwa.twai_bridge.capture.v1';
export const STORAGE_KEY = LEGACY_STORAGE_KEY;
export const IDB_NAME = 'sfwa_twai_bridge_capture';
export const IDB_VERSION = 1;
export const IDB_STORE = 'chunks';
export const DEFAULT_MAX_FRAMES = 50000;
export const MIN_MAX_FRAMES = 100;
export const MAX_MAX_FRAMES = 500000;

const CHUNK_MAGIC = 0x31484354; // "TCH1" little-endian
const CHUNK_HEADER_BYTES = 8;
const FRAME_FIXED_BYTES = 15; // tsUs(8) + canId(4) + flags(1) + iface(1) + dataLen(1)
const REWRITE_SLICE_FRAMES = 32768;
const COMPACT_CHUNK_LIMIT = 512;

export function clampMaxFrames(val, fallback = DEFAULT_MAX_FRAMES) {
  const n = Number(val);
  if (!Number.isFinite(n)) return fallback;
  return Math.max(MIN_MAX_FRAMES, Math.min(MAX_MAX_FRAMES, Math.trunc(n)));
}

export function encodeFramesChunk(frames) {
  const list = Array.isArray(frames) ? frames : [];
  let totalBytes = CHUNK_HEADER_BYTES;
  for (let i = 0; i < list.length; i++) {
    const d = list[i].data;
    const dlen = d ? Math.min(64, d.length) : 0;
    totalBytes += FRAME_FIXED_BYTES + dlen;
  }
  const out = new Uint8Array(totalBytes);
  const dv = new DataView(out.buffer);
  dv.setUint32(0, CHUNK_MAGIC, true);
  dv.setUint32(4, list.length >>> 0, true);
  let off = CHUNK_HEADER_BYTES;
  for (let i = 0; i < list.length; i++) {
    const f = list[i];
    const tsUs = typeof f.timestampUs === 'bigint'
      ? (f.timestampUs >= 0n ? f.timestampUs : 0n)
      : BigInt(Math.max(0, Math.floor(Number(f.timestampUs) || 0)));
    const data = f.data instanceof Uint8Array ? f.data : new Uint8Array(f.data || []);
    const dlen = Math.min(64, data.length);
    const flags =
      (f.dir === 'tx' ? 1 : 0) |
      (f.extended !== false ? 2 : 0) |
      (f.canfd ? 4 : 0);

    dv.setBigUint64(off, tsUs, true);
    dv.setUint32(off + 8, (f.canId >>> 0), true);
    out[off + 12] = flags;
    out[off + 13] = (Number(f.iface) || 0) & 0xFF;
    out[off + 14] = dlen;
    if (dlen > 0) {
      out.set(data.subarray(0, dlen), off + 15);
    }
    off += FRAME_FIXED_BYTES + dlen;
  }
  return out;
}

export function decodeFramesChunk(bytes, wasm = null) {
  const src = bytes instanceof Uint8Array
    ? bytes
    : (bytes instanceof ArrayBuffer ? new Uint8Array(bytes) : new Uint8Array(bytes || []));
  if (src.byteLength < CHUNK_HEADER_BYTES) return [];
  const dv = new DataView(src.buffer, src.byteOffset, src.byteLength);
  if (dv.getUint32(0, true) !== CHUNK_MAGIC) return [];
  const count = dv.getUint32(4, true);
  const frames = [];
  let off = CHUNK_HEADER_BYTES;
  for (let i = 0; i < count; i++) {
    if (off + FRAME_FIXED_BYTES > src.byteLength) break;
    const timestampUs = dv.getBigUint64(off, true);
    const canId = dv.getUint32(off + 8, true) >>> 0;
    const flags = src[off + 12];
    const iface = src[off + 13];
    const dlen = src[off + 14];
    off += FRAME_FIXED_BYTES;
    if (off + dlen > src.byteLength) break;
    const data = src.slice(off, off + dlen);
    off += dlen;
    const dir = (flags & 1) ? 'tx' : 'rx';
    const extended = (flags & 2) !== 0;
    const canfd = (flags & 4) !== 0;
    const udp = wasm ? wasm.udpPack({ canId, extended, canfd, data }) : new Uint8Array(0);
    frames.push({
      timestampUs,
      dir,
      iface,
      canId,
      extended,
      canfd,
      data,
      udp,
    });
  }
  return frames;
}

function idbReq(req) {
  return new Promise((resolve, reject) => {
    req.onsuccess = () => resolve(req.result);
    req.onerror = () => reject(req.error || new Error('IndexedDB request failed'));
  });
}

function idbTxDone(tx) {
  return new Promise((resolve, reject) => {
    tx.oncomplete = () => resolve();
    tx.onabort = () => reject(tx.error || new Error('IndexedDB transaction aborted'));
    tx.onerror = () => reject(tx.error || new Error('IndexedDB transaction error'));
  });
}

export class IndexedDbCaptureBackend {
  constructor(dbName = IDB_NAME) {
    this.dbName = dbName;
    this._dbPromise = null;
  }

  open() {
    if (this._dbPromise) return this._dbPromise;
    if (typeof globalThis.indexedDB === 'undefined') {
      return Promise.reject(new Error('IndexedDB unavailable'));
    }
    this._dbPromise = new Promise((resolve, reject) => {
      const req = globalThis.indexedDB.open(this.dbName, IDB_VERSION);
      req.onupgradeneeded = () => {
        const db = req.result;
        if (!db.objectStoreNames.contains(IDB_STORE)) {
          db.createObjectStore(IDB_STORE, { keyPath: 'id', autoIncrement: true });
        }
      };
      req.onsuccess = () => {
        const db = req.result;
        db.onversionchange = () => {
          db.close();
          this._dbPromise = null;
        };
        resolve(db);
      };
      req.onerror = () => {
        this._dbPromise = null;
        reject(req.error || new Error('Failed to open IndexedDB'));
      };
    });
    return this._dbPromise;
  }

  async putChunk({ count, byteLength, bytes }) {
    const db = await this.open();
    const tx = db.transaction(IDB_STORE, 'readwrite');
    const store = tx.objectStore(IDB_STORE);
    const id = await idbReq(store.put({ count, byteLength, bytes }));
    await idbTxDone(tx);
    return id;
  }

  async deleteChunks(ids) {
    if (!ids || !ids.length) return;
    const db = await this.open();
    const tx = db.transaction(IDB_STORE, 'readwrite');
    const store = tx.objectStore(IDB_STORE);
    for (let i = 0; i < ids.length; i++) {
      store.delete(ids[i]);
    }
    await idbTxDone(tx);
  }

  async replaceAll(chunks) {
    const db = await this.open();
    const tx = db.transaction(IDB_STORE, 'readwrite');
    const store = tx.objectStore(IDB_STORE);
    store.clear();
    const pendingReqs = [];
    for (let i = 0; i < chunks.length; i++) {
      const c = chunks[i];
      pendingReqs.push({
        meta: { count: c.count, byteLength: c.byteLength },
        req: store.put({ count: c.count, byteLength: c.byteLength, bytes: c.bytes }),
      });
    }
    await idbTxDone(tx);
    return pendingReqs.map((p) => ({ id: p.req.result, ...p.meta }));
  }

  async getAllChunks() {
    const db = await this.open();
    const tx = db.transaction(IDB_STORE, 'readonly');
    const store = tx.objectStore(IDB_STORE);
    const rows = await idbReq(store.getAll());
    rows.sort((a, b) => a.id - b.id);
    return rows;
  }

  async clear() {
    const db = await this.open();
    const tx = db.transaction(IDB_STORE, 'readwrite');
    tx.objectStore(IDB_STORE).clear();
    await idbTxDone(tx);
  }

  async estimateQuota() {
    try {
      if (typeof navigator !== 'undefined' && navigator.storage && typeof navigator.storage.estimate === 'function') {
        const est = await navigator.storage.estimate();
        return {
          usage: Number(est.usage) || 0,
          quota: Number(est.quota) || 0,
        };
      }
    } catch {
      // Ignore estimate errors in restricted contexts.
    }
    return null;
  }
}

export class MemoryIndexedDbBackend {
  constructor({ quota = 512 * 1024 * 1024 } = {}) {
    this._rows = new Map();
    this._nextId = 1;
    this._quota = quota;
  }

  async putChunk({ count, byteLength, bytes }) {
    const id = this._nextId++;
    this._rows.set(id, { id, count, byteLength, bytes: new Uint8Array(bytes) });
    return id;
  }

  async deleteChunks(ids) {
    for (const id of (ids || [])) this._rows.delete(id);
  }

  async replaceAll(chunks) {
    this._rows.clear();
    const meta = [];
    for (const c of (chunks || [])) {
      const id = this._nextId++;
      this._rows.set(id, { id, count: c.count, byteLength: c.byteLength, bytes: new Uint8Array(c.bytes) });
      meta.push({ id, count: c.count, byteLength: c.byteLength });
    }
    return meta;
  }

  async getAllChunks() {
    return Array.from(this._rows.values()).sort((a, b) => a.id - b.id);
  }

  async clear() {
    this._rows.clear();
  }

  async estimateQuota() {
    let usage = 0;
    for (const r of this._rows.values()) usage += r.byteLength;
    return { usage, quota: this._quota };
  }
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
  if (!rec || typeof rec !== 'object' || Array.isArray(rec)) {
    throw new Error('Capture record must be a JSON object');
  }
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
  const maxPayload = canfd ? 64 : 8;
  if (data.length > maxPayload) {
    throw new Error(`Capture frame payload length ${data.length} exceeds ${maxPayload} B (${canfd ? 'CAN FD' : 'classic CAN'})`);
  }
  if (!udp && wasm) {
    udp = wasm.udpPack({ canId, extended, canfd, data });
  }
  const rawTs = Number(rec.ts_us ?? rec.rel_us ?? 0);
  const rawRel = Number(rec.rel_us ?? 0);
  const tsUs = BigInt(Number.isFinite(rawTs) ? Math.max(0, Math.floor(rawTs)) : 0);
  const relUs = BigInt(Number.isFinite(rawRel) ? Math.max(0, Math.floor(rawRel)) : 0);
  return {
    timestampUs: tsUs,
    relUs,
    dir: rec.dir === 'tx' ? 'tx' : 'rx',
    iface: Number.isFinite(Number(rec.iface)) ? (Number(rec.iface) & 0x7F) : 0,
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
    if (!parsed || typeof parsed !== 'object' || Array.isArray(parsed)) {
      throw new Error('Unrecognized JSON capture object');
    }
    if (Array.isArray(parsed.frames)) {
      meta = { ...parsed };
      delete meta.frames;
      records = parsed.frames;
    } else if (parsed.format === CAPTURE_FORMAT && parsed.can_id === undefined) {
      // Empty NDJSON export (header-only line) is a valid 0-frame capture (WEBP-21).
      meta = parsed;
      records = [];
    } else if (parsed.can_id !== undefined || parsed.udp !== undefined) {
      records = [parsed];
    } else {
      throw new Error('Unrecognized JSON capture object (missing frames array)');
    }
  } else if (trimmed.startsWith('[')) {
    const parsed = JSON.parse(trimmed);
    if (!Array.isArray(parsed)) throw new Error('Expected JSON array of capture frames');
    records = parsed;
  } else {
    const lines = trimmed.split(/\r?\n/);
    for (let i = 0; i < lines.length; i++) {
      const line = lines[i].trim();
      if (!line) continue;
      const obj = JSON.parse(line);
      if (!obj || typeof obj !== 'object' || Array.isArray(obj)) {
        throw new Error(`Invalid capture record on line ${i + 1}`);
      }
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
  constructor({ backend = null, legacyStorage = undefined, maxFrames = DEFAULT_MAX_FRAMES } = {}) {
    this._backend = backend || (typeof globalThis.indexedDB !== 'undefined' ? new IndexedDbCaptureBackend() : null);
    this._legacyStorage = legacyStorage !== undefined
      ? legacyStorage
      : (typeof globalThis.localStorage !== 'undefined' ? globalThis.localStorage : null);
    this.maxFrames = clampMaxFrames(maxFrames, DEFAULT_MAX_FRAMES);
    this._buf = [];
    this._head = 0;
    this._pending = [];
    this._chunksMeta = []; // [{ id, count, byteLength }]
    this.recording = true;
    this.autoPersist = true;
    this._dirty = false;
    this._needsPrune = false;
    this._needsRewrite = false;
    this._persistedBytes = 0;
    this._persistedFrames = 0;
    this._quotaBytes = 0;
    this._generation = 0;
    this._persistInFlight = null;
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

  _recomputePersistedTotals() {
    let bytes = 0;
    let count = 0;
    for (let i = 0; i < this._chunksMeta.length; i++) {
      bytes += this._chunksMeta[i].byteLength;
      count += this._chunksMeta[i].count;
    }
    this._persistedBytes = bytes;
    this._persistedFrames = count;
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
    if (this._pending.length > this.maxFrames) {
      this._pending = this._pending.slice(-this.maxFrames);
    }
    if (this._persistedFrames > this.maxFrames) {
      this._needsPrune = true;
      this._needsRewrite = true;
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
    this._pending.push(frame);
    if (this._pending.length > this.maxFrames) {
      // Pending queue wrapped past maxFrames while unpersisted: rewrite snapshot on next flush.
      this._pending = [];
      this._needsRewrite = true;
    }
    this._dirty = true;
  }

  async clear() {
    this._generation++;
    this._buf = [];
    this._head = 0;
    this._pending = [];
    this._chunksMeta = [];
    this._dirty = false;
    this._needsPrune = false;
    this._needsRewrite = false;
    this._persistedBytes = 0;
    this._persistedFrames = 0;
    if (this._legacyStorage) {
      try {
        this._legacyStorage.removeItem(LEGACY_STORAGE_KEY);
      } catch {
        // Ignore storage errors.
      }
    }
    if (this._backend) {
      try {
        await this._backend.clear();
      } catch {
        // Ignore IndexedDB errors in restricted contexts.
      }
    }
  }

  async persist({ force = false } = {}) {
    if (!this._backend) return this._persistedBytes;
    if (!force && (!this.autoPersist || (!this._dirty && !this._needsPrune && !this._needsRewrite))) {
      return this._persistedBytes;
    }
    if (this._persistInFlight) {
      await this._persistInFlight;
      if (!force && (!this._dirty && !this._needsPrune && !this._needsRewrite)) {
        return this._persistedBytes;
      }
    }

    const gen = this._generation;
    const run = (async () => {
      try {
        if (this._needsRewrite || this._chunksMeta.length > COMPACT_CHUNK_LIMIT) {
          const all = this.frames.slice();
          this._pending = [];
          this._needsRewrite = false;
          this._needsPrune = false;
          const chunks = [];
          for (let i = 0; i < all.length; i += REWRITE_SLICE_FRAMES) {
            const part = all.slice(i, i + REWRITE_SLICE_FRAMES);
            const bytes = encodeFramesChunk(part);
            chunks.push({ count: part.length, byteLength: bytes.byteLength, bytes });
          }
          const newMeta = await this._backend.replaceAll(chunks);
          if (gen !== this._generation) return this._persistedBytes;
          this._chunksMeta = newMeta;
          this._recomputePersistedTotals();
          this._dirty = this._pending.length > 0;
        } else {
          const batch = this._pending.splice(0, this._pending.length);
          if (batch.length > 0) {
            try {
              const bytes = encodeFramesChunk(batch);
              const id = await this._backend.putChunk({
                count: batch.length,
                byteLength: bytes.byteLength,
                bytes,
              });
              if (gen !== this._generation) {
                await this._backend.deleteChunks([id]).catch(() => {});
                return this._persistedBytes;
              }
              this._chunksMeta.push({ id, count: batch.length, byteLength: bytes.byteLength });
            } catch (err) {
              // WEBP-15: restore failed batch to pending queue rather than dropping it.
              if (gen === this._generation) {
                this._pending = batch.concat(this._pending);
                if (this._pending.length > this.maxFrames) {
                  this._pending = [];
                  this._needsRewrite = true;
                }
                this._dirty = true;
              }
              throw err;
            }
          }

          this._recomputePersistedTotals();

          // Drop expired oldest whole chunks while keeping at least maxFrames persisted.
          const deleteIds = [];
          while (
            this._chunksMeta.length > 1 &&
            (this._persistedFrames - this._chunksMeta[0].count) >= this.maxFrames
          ) {
            const oldest = this._chunksMeta.shift();
            deleteIds.push(oldest.id);
            this._persistedFrames -= oldest.count;
            this._persistedBytes -= oldest.byteLength;
          }
          if (deleteIds.length > 0) {
            await this._backend.deleteChunks(deleteIds);
            if (gen !== this._generation) return this._persistedBytes;
          }

          // If a single large oldest chunk causes >25% overhang above maxFrames, compact next cycle.
          if (this._persistedFrames > this.maxFrames + Math.max(256, Math.floor(this.maxFrames * 0.25))) {
            this._needsRewrite = true;
          }
          this._needsPrune = false;
          this._dirty = this._pending.length > 0;
        }

        if (this._quotaBytes === 0 && typeof this._backend.estimateQuota === 'function') {
          const est = await this._backend.estimateQuota();
          if (est && est.quota > 0 && gen === this._generation) {
            this._quotaBytes = est.quota;
          }
        }
      } catch {
        // Keep all frames in RAM even if IndexedDB is unavailable or quota is exceeded.
      }
      return this._persistedBytes;
    })();

    this._persistInFlight = run;
    try {
      return await run;
    } finally {
      if (this._persistInFlight === run) {
        this._persistInFlight = null;
      }
    }
  }

  async restore(wasm = null) {
    let loaded = [];
    if (this._backend) {
      try {
        const rows = await this._backend.getAllChunks();
        this._chunksMeta = [];
        for (let i = 0; i < rows.length; i++) {
          const r = rows[i];
          const decoded = decodeFramesChunk(r.bytes, wasm);
          this._chunksMeta.push({
            id: r.id,
            count: decoded.length,
            byteLength: r.byteLength || (r.bytes ? r.bytes.byteLength : 0),
          });
          for (let j = 0; j < decoded.length; j++) {
            loaded.push(decoded[j]);
          }
        }
        this._recomputePersistedTotals();
        if (typeof this._backend.estimateQuota === 'function') {
          const est = await this._backend.estimateQuota();
          if (est && est.quota > 0) this._quotaBytes = est.quota;
        }
      } catch {
        loaded = [];
      }
    }

    // One-time transparent migration from legacy localStorage capture format.
    if (loaded.length === 0 && this._legacyStorage) {
      try {
        const raw = this._legacyStorage.getItem(LEGACY_STORAGE_KEY);
        if (raw) {
          const parsed = parseCaptureVector(raw, wasm);
          loaded = parsed.frames.slice(-this.maxFrames);
          if (loaded.length > 0) {
            this._buf = loaded;
            this._head = 0;
            this._pending = [];
            this._needsRewrite = true;
            this._dirty = true;
            await this.persist({ force: true });
            // WEBP-15: remove legacy key ONLY if IndexedDB persist actually succeeded.
            if (this._persistedFrames > 0) {
              this._legacyStorage.removeItem(LEGACY_STORAGE_KEY);
            }
          } else {
            this._legacyStorage.removeItem(LEGACY_STORAGE_KEY);
          }
          return this.count;
        }
      } catch {
        // Ignore corrupt legacy localStorage payload.
      }
    }

    if (loaded.length > this.maxFrames) {
      loaded = loaded.slice(-this.maxFrames);
      this._needsRewrite = true;
    }
    this._buf = loaded;
    this._head = 0;
    this._pending = [];
    this._dirty = false;
    return this.count;
  }

  getStats() {
    const frameCount = this.count;
    const durationSec = frameCount >= 2
      ? Number(this._buf[this._buf.length - 1].timestampUs - this._buf[this._head].timestampUs) / 1e6
      : 0;
    return {
      frameCount,
      maxFrames: this.maxFrames,
      persistedFrames: this._persistedFrames,
      persistedBytes: this._persistedBytes,
      quotaBytes: this._quotaBytes,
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
