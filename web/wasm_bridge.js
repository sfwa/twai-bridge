/* JS <-> WASM bridge for the sfwa-dronecan C11 core.
 * Works identically in browsers and Node.js unit tests (zero external deps).
 */

export const TRANSFER_RESPONSE = 0;
export const TRANSFER_REQUEST = 1;
export const TRANSFER_MESSAGE = 2;

const DC_VALUE_BOOL = 1;
const DC_VALUE_UINT = 2;
const DC_VALUE_INT = 3;
const DC_VALUE_FLOAT = 4;
const DC_VALUE_COUNT = 5;
const DC_VALUE_TAG = 6;

const CODE_NAMES = {
  1: 'bool',
  2: 'uint',
  3: 'int',
  4: 'float',
  5: 'void',
  6: 'struct',
};

const ERROR_NAMES = {
  [-1]: 'DC_ERR_ARGUMENT',
  [-2]: 'DC_ERR_SCHEMA',
  [-3]: 'DC_ERR_SHORT',
  [-4]: 'DC_ERR_UNION_TAG',
  [-5]: 'DC_ERR_ARRAY_LENGTH',
  [-6]: 'DC_ERR_BUFFER',
  [-7]: 'DC_ERR_VALUE',
  [-8]: 'DC_ERR_DEPTH',
  [-9]: 'DC_ERR_NO_LAYOUT',
  [-10]: 'DC_ERR_FULL',
  [-11]: 'DC_ERR_ANONYMOUS',
  [-12]: 'DC_ERR_ARENA',
  [-20]: 'DC_RX_NOT_WANTED',
  [-21]: 'DC_RX_WRONG_ADDRESS',
  [-22]: 'DC_RX_BAD_FRAME',
  [-23]: 'DC_RX_MISSED_START',
  [-24]: 'DC_RX_WRONG_TOGGLE',
  [-25]: 'DC_RX_UNEXPECTED_TID',
  [-26]: 'DC_RX_BAD_CRC',
  [-27]: 'DC_RX_NO_MEMORY',
  [-28]: 'DC_RX_TOO_LONG',
  [-29]: 'DC_RX_OTHER_IFACE',
};

export function errorName(code) {
  return ERROR_NAMES[code] || `ERR(${code})`;
}

export function bytesToHex(bytes, sep = '') {
  const out = [];
  for (let i = 0; i < bytes.length; i++) {
    out.push(bytes[i].toString(16).toUpperCase().padStart(2, '0'));
  }
  return out.join(sep);
}

export function hexToBytes(hex) {
  const clean = String(hex || '').replace(/0[xX]/g, '').replace(/[^0-9a-fA-F]/g, '');
  if (clean.length % 2 !== 0) {
    throw new Error('Hex string must have an even number of digits');
  }
  const out = new Uint8Array(clean.length / 2);
  for (let i = 0; i < out.length; i++) {
    out[i] = parseInt(clean.slice(i * 2, i * 2 + 2), 16);
  }
  return out;
}

export function bytesToAscii(bytes) {
  let s = '';
  for (let i = 0; i < bytes.length; i++) {
    const b = bytes[i];
    s += (b >= 32 && b <= 126) ? String.fromCharCode(b) : '.';
  }
  return s;
}

export function decodeCanId(canId) {
  const id = canId >>> 0;
  const priority = (id >>> 24) & 0x1F;
  const srcNodeId = id & 0x7F;
  const isService = ((id >>> 7) & 1) !== 0;
  if (isService) {
    const dstNodeId = (id >>> 8) & 0x7F;
    const isRequest = ((id >>> 15) & 1) !== 0;
    const dtid = (id >>> 16) & 0xFF;
    return {
      priority,
      isService: true,
      isAnonymous: false,
      transferKind: isRequest ? TRANSFER_REQUEST : TRANSFER_RESPONSE,
      dtid,
      srcNodeId,
      dstNodeId,
      discriminator: 0,
    };
  }
  if (srcNodeId === 0) {
    return {
      priority,
      isService: false,
      isAnonymous: true,
      transferKind: TRANSFER_MESSAGE,
      dtid: (id >>> 8) & 0x03,
      srcNodeId: 0,
      dstNodeId: 0,
      discriminator: (id >>> 10) & 0x3FFF,
    };
  }
  return {
    priority,
    isService: false,
    isAnonymous: false,
    transferKind: TRANSFER_MESSAGE,
    dtid: (id >>> 8) & 0xFFFF,
    srcNodeId,
    dstNodeId: 0,
    discriminator: 0,
  };
}

export function decodeTailByte(byte) {
  const b = byte & 0xFF;
  return {
    sot: (b & 0x80) !== 0,
    eot: (b & 0x40) !== 0,
    toggle: (b & 0x20) !== 0,
    tid: b & 0x1F,
  };
}

function readCString(bytes, offset) {
  if (offset === 0xFFFFFFFF || offset >= bytes.length) return null;
  let end = offset;
  while (end < bytes.length && bytes[end] !== 0) end++;
  let out = '';
  for (let i = offset; i < end; i++) out += String.fromCharCode(bytes[i]);
  return out;
}

export function parseDcsbSchema(bytes, constantsMap = {}) {
  const dv = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);
  if (
    bytes.length < 64 ||
    bytes[0] !== 0x44 || bytes[1] !== 0x43 || bytes[2] !== 0x53 || bytes[3] !== 0x42
  ) {
    throw new Error('Invalid DCSB schema magic');
  }
  const version = dv.getUint16(4, true);
  if (version !== 4) {
    throw new Error(`Unsupported DCSB version ${version}`);
  }
  const flags = dv.getUint16(6, true);
  const hasMeta = (flags & 1) !== 0;
  const wideIndex = (flags & 2) !== 0;
  const typeCount = dv.getUint16(12, true);
  const offTypes = dv.getUint32(28, true);
  const offFields = dv.getUint32(40, true);
  const fieldCount = dv.getUint32(44, true);
  const offMeta = dv.getUint32(48, true);
  const offDescs = dv.getUint32(56, true);

  const offFieldMeta = offMeta + typeCount * 12;
  const offStrings = offFieldMeta + fieldCount * 4;
  const stringsSlice = hasMeta ? bytes.subarray(offStrings) : new Uint8Array(0);

  const types = [];
  const byName = new Map();
  const byId = new Map();

  const readField = (globalFieldIdx) => {
    const descIdx = wideIndex
      ? dv.getUint16(offFields + globalFieldIdx * 2, true)
      : bytes[offFields + globalFieldIdx];
    const dOff = offDescs + descIdx * 8;
    const code = bytes[dOff];
    const bits = bytes[dOff + 1];
    const fflags = bytes[dOff + 2];
    const lengthBits = bytes[dOff + 3];
    const maxSize = dv.getUint16(dOff + 4, true);
    const nestedType = dv.getUint16(dOff + 6, true);
    let name = null;
    if (hasMeta) {
      const nOff = dv.getUint32(offFieldMeta + globalFieldIdx * 4, true);
      name = readCString(stringsSlice, nOff);
    }
    const arrayMode = (fflags & 0x02) ? 'static' : ((fflags & 0x04) ? 'dynamic' : 'none');
    return {
      name,
      code: CODE_NAMES[code] || 'unknown',
      codeNum: code,
      bits,
      truncated: (fflags & 0x01) !== 0,
      arrayMode,
      taoEligible: (fflags & 0x08) !== 0,
      lengthBits,
      maxSize,
      nestedType,
    };
  };

  for (let i = 0; i < typeCount; i++) {
    const tOff = offTypes + i * 16;
    const rawDtid = dv.getUint16(tOff, true);
    const crcSeed = dv.getUint16(tOff + 2, true);
    const firstField = dv.getUint16(tOff + 4, true);
    const reqCount = bytes[tOff + 6];
    const respCount = bytes[tOff + 7];
    const reqMaxBytes = dv.getUint16(tOff + 8, true);
    const respMaxBytes = dv.getUint16(tOff + 10, true);
    const kind = bytes[tOff + 12] === 0 ? 'message' : 'service';
    const tflags = bytes[tOff + 13];
    const reqUnion = (tflags & 1) !== 0;
    const respUnion = (tflags & 2) !== 0;
    const noId = (tflags & 4) !== 0;
    const tagBitsByte = bytes[tOff + 14];
    const depth = bytes[tOff + 15];

    let signature = 0n;
    let name = `type_${i}`;
    if (hasMeta) {
      const mOff = offMeta + i * 12;
      signature = dv.getBigUint64(mOff, true);
      const nOff = dv.getUint32(mOff + 8, true);
      name = readCString(stringsSlice, nOff) || name;
    }

    const reqFields = [];
    for (let f = 0; f < reqCount; f++) reqFields.push(readField(firstField + f));
    const respFields = [];
    for (let f = 0; f < respCount; f++) respFields.push(readField(firstField + reqCount + f));

    const typeDef = {
      index: i,
      name,
      kind,
      dtid: noId ? null : rawDtid,
      crcSeed,
      signature,
      reqFields,
      respFields,
      reqUnion,
      respUnion,
      reqMaxBytes,
      respMaxBytes,
      reqTagBits: tagBitsByte & 0x0F,
      respTagBits: (tagBitsByte >> 4) & 0x0F,
      depth,
      constants: constantsMap[name] || {},
    };
    types.push(typeDef);
    byName.set(name, typeDef);
    if (typeDef.dtid !== null) {
      byId.set(`${kind}:${typeDef.dtid}`, typeDef);
    }
  }

  return { types, byName, byId };
}

export class DroneCanWasm {
  constructor(instance, constantsMap = {}) {
    this.instance = instance;
    this.e = instance.exports;
    const rc = this.e.twai_init();
    if (rc !== 0) {
      throw new Error(`twai_init failed: ${errorName(rc)}`);
    }
    this.ioPtr = this.e.twai_io_buf_ptr();
    this.ioSize = this.e.twai_io_buf_size();
    this.auxPtr = this.e.twai_aux_buf_ptr();
    this.auxSize = this.e.twai_aux_buf_size();
    this.valuesPtr = this.e.twai_values_ptr();
    this.valuesCap = this.e.twai_values_cap();
    this.valueSize = this.e.twai_value_sizeof();
    this.valueVOff = this.e.twai_value_v_offset();
    this.outMetaPtr = this.e.twai_out_meta_ptr();
    this.frameInfoPtr = this.e.twai_frame_info_ptr();
    this.statsPtr = this.e.twai_stats_ptr();
    this.constantsMap = constantsMap || {};
    this._reloadSchemaView();
  }

  static async fromBytes(wasmBytes, constantsMap = {}) {
    const { instance } = await WebAssembly.instantiate(wasmBytes, {});
    return new DroneCanWasm(instance, constantsMap);
  }

  _memU8() {
    return new Uint8Array(this.e.memory.buffer);
  }

  _memDV() {
    return new DataView(this.e.memory.buffer);
  }

  _reloadSchemaView() {
    const ptr = this.e.twai_schema_ptr();
    const size = this.e.twai_schema_size();
    const copy = this._memU8().slice(ptr, ptr + size);
    this.schema = parseDcsbSchema(copy, this.constantsMap);
  }

  loadCustomSchema(dcsbBytes, constantsMap = {}) {
    const ptr = this.e.twai_custom_schema_buf_ptr();
    const cap = this.e.twai_custom_schema_buf_cap();
    if (dcsbBytes.length > cap) {
      throw new Error(`Schema blob ${dcsbBytes.length} exceeds ${cap} B limit`);
    }
    this._memU8().set(dcsbBytes, ptr);
    const rc = this.e.twai_load_custom_schema(dcsbBytes.length);
    if (rc !== 0) {
      throw new Error(`Schema validation failed: ${errorName(rc)}`);
    }
    this.constantsMap = constantsMap;
    this._reloadSchemaView();
  }

  resetTransport() {
    this.e.twai_reset_transport();
  }

  setNodeId(nodeId) {
    this.e.twai_set_node_id(nodeId & 0x7F);
  }

  tick(nowUs) {
    const ts = typeof nowUs === 'bigint'
      ? (nowUs >= 0n ? nowUs : 0n)
      : BigInt(Math.max(0, Math.floor(Number(nowUs) || 0)));
    this.e.twai_tick(ts);
  }

  getStats() {
    const dv = this._memDV();
    const p = this.statsPtr;
    return {
      rxFrames: dv.getUint32(p + 0, true),
      rxTransfers: dv.getUint32(p + 4, true),
      rxErrors: dv.getUint32(p + 8, true),
      txFrames: dv.getUint32(p + 12, true),
    };
  }

  crc16(bytes, seed = 0xFFFF) {
    if (bytes.length > this.ioSize) throw new Error('CRC input exceeds scratch buffer');
    this._memU8().set(bytes, this.ioPtr);
    return this.e.twai_crc16(seed & 0xFFFF, this.ioPtr, bytes.length);
  }

  udpPack({ canId, extended = true, canfd = false, data }) {
    const payload = data instanceof Uint8Array ? data : new Uint8Array(data || []);
    const maxLen = canfd ? 64 : 8;
    if (payload.length > maxLen || payload.length > this.ioSize) {
      throw new Error(`CAN ${canfd ? 'FD' : 'classic'} payload length ${payload.length} exceeds ${maxLen} B limit`);
    }
    this._memU8().set(payload, this.ioPtr);
    const n = this.e.twai_udp_pack(
      canId >>> 0,
      extended ? 1 : 0,
      canfd ? 1 : 0,
      this.ioPtr,
      payload.length,
      this.auxPtr,
      this.auxSize
    );
    if (n < 0) {
      throw new Error(`twai_udp_pack failed: ${errorName(n)}`);
    }
    return this._memU8().slice(this.auxPtr, this.auxPtr + n);
  }

  udpUnpack(packetBytes) {
    const pkt = packetBytes instanceof Uint8Array ? packetBytes : new Uint8Array(packetBytes);
    if (pkt.length > this.ioSize) {
      return { ok: false, error: 'Packet exceeds scratch buffer', errorCode: -6 };
    }
    this._memU8().set(pkt, this.ioPtr);
    const rc = this.e.twai_udp_unpack(this.ioPtr, pkt.length);
    if (rc < 0) {
      return { ok: false, error: errorName(rc), errorCode: rc };
    }
    return { ok: true, ...this._readFrameInfo(this.frameInfoPtr) };
  }

  wsPack({ canId, extended = true, canfd = false, dir = 'tx', iface = 0, timestampUs = 0n, data }) {
    const payload = data instanceof Uint8Array ? data : new Uint8Array(data || []);
    const maxLen = canfd ? 64 : 8;
    if (payload.length > maxLen || payload.length > this.ioSize) {
      throw new Error(`CAN ${canfd ? 'FD' : 'classic'} payload length ${payload.length} exceeds ${maxLen} B limit`);
    }
    const ts = typeof timestampUs === 'bigint' ? timestampUs : BigInt(Math.max(0, Math.floor(timestampUs)));
    this._memU8().set(payload, this.ioPtr);
    const n = this.e.twai_ws_pack(
      canId >>> 0,
      extended ? 1 : 0,
      canfd ? 1 : 0,
      dir === 'tx' ? 1 : 0,
      iface & 0x7F,
      ts,
      this.ioPtr,
      payload.length,
      this.auxPtr,
      this.auxSize
    );
    if (n < 0) {
      throw new Error(`twai_ws_pack failed: ${errorName(n)}`);
    }
    return this._memU8().slice(this.auxPtr, this.auxPtr + n);
  }

  wsUnpack(envBytes) {
    const env = envBytes instanceof Uint8Array ? envBytes : new Uint8Array(envBytes);
    if (env.length > this.ioSize) {
      return { ok: false, error: 'Envelope exceeds scratch buffer', errorCode: -6 };
    }
    this._memU8().set(env, this.ioPtr);
    const rc = this.e.twai_ws_unpack(this.ioPtr, env.length);
    if (rc < 0) {
      return { ok: false, error: errorName(rc), errorCode: rc };
    }
    return { ok: true, ...this._readFrameInfo(this.frameInfoPtr) };
  }

  _readFrameInfo(ptr) {
    const dv = this._memDV();
    const u8 = this._memU8();
    const timestampUs = dv.getBigUint64(ptr, true);
    const canId = dv.getUint32(ptr + 8, true);
    const extended = u8[ptr + 12] !== 0;
    const canfd = u8[ptr + 13] !== 0;
    const dir = u8[ptr + 14] === 1 ? 'tx' : 'rx';
    const iface = u8[ptr + 15];
    const dataLen = dv.getUint16(ptr + 16, true);
    const udpLen = dv.getUint16(ptr + 18, true);
    const data = u8.slice(ptr + 20, ptr + 20 + dataLen);
    const udp = u8.slice(ptr + 84, ptr + 84 + udpLen);
    return { timestampUs, canId, extended, canfd, dir, iface, data, udp };
  }

  rxFrame({ canId, extended = true, canfd = false, iface = 0, data, timestampUs = 0n }) {
    const payload = data instanceof Uint8Array ? data : new Uint8Array(data || []);
    const maxLen = canfd ? 64 : 8;
    if (payload.length > maxLen || payload.length > this.ioSize) {
      return { rc: -6, transfers: [] };
    }
    this._memU8().set(payload, this.ioPtr);
    const ts = typeof timestampUs === 'bigint' ? timestampUs : BigInt(Math.max(0, Math.floor(timestampUs)));
    const rc = this.e.twai_rx_frame(
      canId >>> 0,
      extended ? 1 : 0,
      canfd ? 1 : 0,
      iface & 0xFF,
      this.ioPtr,
      payload.length,
      ts
    );
    const transfers = [];
    while (this.e.twai_rx_transfer_count() > 0) {
      const p = this.e.twai_rx_transfer_peek();
      const dv = this._memDV();
      const u8 = this._memU8();
      const tTs = dv.getBigUint64(p, true);
      const dtid = dv.getUint16(p + 8, true);
      const plen = dv.getUint16(p + 10, true);
      transfers.push({
        timestampUs: tTs,
        dtid,
        transferKind: u8[p + 12],
        source: u8[p + 13],
        destination: u8[p + 14],
        transferId: u8[p + 15],
        priority: u8[p + 16],
        canfd: u8[p + 17] !== 0,
        mixedFormats: u8[p + 18] !== 0,
        payload: u8.slice(p + 20, p + 20 + plen),
      });
      this.e.twai_rx_transfer_pop();
    }
    return { rc, transfers };
  }

  resolveType(typeOrName) {
    if (typeof typeOrName === 'number') return this.schema.types[typeOrName] || null;
    if (typeof typeOrName === 'string') return this.schema.byName.get(typeOrName) || null;
    return typeOrName || null;
  }

  lookupByTransfer(transferKind, dtid) {
    const kind = transferKind === TRANSFER_MESSAGE ? 'message' : 'service';
    return this.schema.byId.get(`${kind}:${dtid}`) || null;
  }

  _partInfo(typeDef, partName) {
    const isResp = partName === 'response' || partName === 1;
    return {
      partNum: isResp ? 1 : 0,
      partKey: typeDef.kind === 'message' ? 'message' : (isResp ? 'response' : 'request'),
      fields: isResp ? typeDef.respFields : typeDef.reqFields,
      isUnion: isResp ? typeDef.respUnion : typeDef.reqUnion,
      maxBytes: isResp ? typeDef.respMaxBytes : typeDef.reqMaxBytes,
    };
  }

  _writeValues(flat) {
    if (flat.length > this.valuesCap) {
      throw new Error(`Value list length ${flat.length} exceeds capacity ${this.valuesCap}`);
    }
    const dv = this._memDV();
    const u8 = this._memU8();
    const stride = this.valueSize;
    const vOff = this.valueVOff;
    for (let i = 0; i < flat.length; i++) {
      const base = this.valuesPtr + i * stride;
      const item = flat[i];
      u8[base] = item.kind;
      if (item.kind === DC_VALUE_FLOAT) {
        dv.setFloat64(base + vOff, Number(item.value), true);
      } else if (item.kind === DC_VALUE_INT) {
        dv.setBigInt64(base + vOff, BigInt(item.value), true);
      } else {
        dv.setBigUint64(base + vOff, BigInt(item.value), true);
      }
    }
  }

  _readValues(count) {
    const dv = this._memDV();
    const u8 = this._memU8();
    const stride = this.valueSize;
    const vOff = this.valueVOff;
    const out = new Array(count);
    for (let i = 0; i < count; i++) {
      const base = this.valuesPtr + i * stride;
      const kind = u8[base];
      if (kind === DC_VALUE_FLOAT) {
        out[i] = { kind, value: dv.getFloat64(base + vOff, true) };
      } else if (kind === DC_VALUE_INT) {
        out[i] = { kind, value: dv.getBigInt64(base + vOff, true) };
      } else {
        out[i] = { kind, value: dv.getBigUint64(base + vOff, true) };
      }
    }
    return out;
  }

  _toIntBigInt(val) {
    if (typeof val === 'bigint') return val;
    if (typeof val === 'boolean') return val ? 1n : 0n;
    if (typeof val === 'string') {
      const s = val.trim();
      if (s === '') return 0n;
      return BigInt(s);
    }
    return BigInt(Math.trunc(Number(val) || 0));
  }

  _flattenObject(typeDef, partName, obj, out) {
    const { fields, isUnion } = this._partInfo(typeDef, partName);
    const data = obj && typeof obj === 'object' ? obj : {};

    const flattenScalar = (f, raw) => {
      if (f.code === 'bool') {
        out.push({ kind: DC_VALUE_BOOL, value: raw ? 1n : 0n });
      } else if (f.code === 'uint') {
        const v = this._toIntBigInt(raw ?? 0);
        out.push({ kind: v < 0n ? DC_VALUE_INT : DC_VALUE_UINT, value: v });
      } else if (f.code === 'int') {
        out.push({ kind: DC_VALUE_INT, value: this._toIntBigInt(raw ?? 0) });
      } else if (f.code === 'float') {
        const n = raw === 'nan' ? Number.NaN : (raw === 'inf' ? Infinity : (raw === '-inf' ? -Infinity : Number(raw ?? 0)));
        out.push({ kind: DC_VALUE_FLOAT, value: n });
      }
    };

    const flattenField = (f, val) => {
      if (f.code === 'void') return;
      if (f.arrayMode === 'none') {
        if (f.code === 'struct') {
          this._flattenObject(this.schema.types[f.nestedType], 'message', val, out);
        } else {
          flattenScalar(f, val);
        }
        return;
      }

      let arr;
      if (typeof val === 'string' && f.code === 'uint' && f.bits === 8) {
        arr = Array.from(new TextEncoder().encode(val));
      } else if (val instanceof Uint8Array) {
        arr = Array.from(val);
      } else if (Array.isArray(val)) {
        arr = val;
      } else {
        arr = [];
      }

      if (f.arrayMode === 'dynamic') {
        out.push({ kind: DC_VALUE_COUNT, value: BigInt(arr.length) });
        for (let k = 0; k < arr.length; k++) {
          if (f.code === 'struct') {
            this._flattenObject(this.schema.types[f.nestedType], 'message', arr[k], out);
          } else {
            flattenScalar(f, arr[k]);
          }
        }
      } else {
        for (let k = 0; k < f.maxSize; k++) {
          const elem = k < arr.length ? arr[k] : (f.code === 'struct' ? {} : 0);
          if (f.code === 'struct') {
            this._flattenObject(this.schema.types[f.nestedType], 'message', elem, out);
          } else {
            flattenScalar(f, elem);
          }
        }
      }
    };

    if (isUnion) {
      let tagIdx = 0;
      let chosenVal = undefined;
      for (let i = 0; i < fields.length; i++) {
        if (fields[i].name && Object.prototype.hasOwnProperty.call(data, fields[i].name)) {
          tagIdx = i;
          chosenVal = data[fields[i].name];
          break;
        }
      }
      out.push({ kind: DC_VALUE_TAG, value: BigInt(tagIdx) });
      flattenField(fields[tagIdx], chosenVal);
      return;
    }

    for (const f of fields) {
      if (f.code === 'void') continue;
      flattenField(f, data[f.name]);
    }
  }

  _unflattenObject(typeDef, partName, flat, cursor) {
    const { fields, isUnion } = this._partInfo(typeDef, partName);

    const readScalar = (f) => {
      const item = flat[cursor.pos++];
      if (f.code === 'bool') return item.value !== 0n;
      if (f.code === 'float') return item.value;
      const bi = item.value;
      if (bi >= -9007199254740991n && bi <= 9007199254740991n) return Number(bi);
      return bi.toString();
    };

    const readField = (f) => {
      if (f.code === 'void') return undefined;
      if (f.arrayMode === 'none') {
        if (f.code === 'struct') {
          return this._unflattenObject(this.schema.types[f.nestedType], 'message', flat, cursor);
        }
        return readScalar(f);
      }
      let len = f.maxSize;
      if (f.arrayMode === 'dynamic') {
        len = Number(flat[cursor.pos++].value);
      }
      const arr = new Array(len);
      for (let k = 0; k < len; k++) {
        arr[k] = f.code === 'struct'
          ? this._unflattenObject(this.schema.types[f.nestedType], 'message', flat, cursor)
          : readScalar(f);
      }
      return arr;
    };

    if (isUnion) {
      const tag = Number(flat[cursor.pos++].value);
      const f = fields[tag];
      return { [f.name]: readField(f) };
    }

    const obj = {};
    for (const f of fields) {
      if (f.code === 'void') continue;
      obj[f.name] = readField(f);
    }
    return obj;
  }

  buildDefaultValue(typeOrName, partName = 'message') {
    const typeDef = this.resolveType(typeOrName);
    if (!typeDef) return {};
    const { fields, isUnion } = this._partInfo(typeDef, partName);

    const defScalar = (f) => {
      if (f.code === 'bool') return false;
      return 0;
    };
    const defField = (f) => {
      if (f.arrayMode === 'dynamic') return [];
      if (f.arrayMode === 'static') {
        const arr = [];
        for (let k = 0; k < f.maxSize; k++) {
          arr.push(f.code === 'struct' ? this.buildDefaultValue(f.nestedType, 'message') : defScalar(f));
        }
        return arr;
      }
      return f.code === 'struct' ? this.buildDefaultValue(f.nestedType, 'message') : defScalar(f);
    };

    if (isUnion) {
      const f = fields[0];
      return f ? { [f.name]: defField(f) } : {};
    }
    const out = {};
    for (const f of fields) {
      if (f.code === 'void') continue;
      out[f.name] = defField(f);
    }
    return out;
  }

  encodePayload(typeOrName, partName, jsObj, tao = true) {
    const typeDef = this.resolveType(typeOrName);
    if (!typeDef) return { ok: false, error: `Unknown type ${typeOrName}`, errorCode: -1 };
    const { partNum } = this._partInfo(typeDef, partName);
    const flat = [];
    this._flattenObject(typeDef, partName, jsObj, flat);
    this._writeValues(flat);
    const n = this.e.twai_encode(typeDef.index, partNum, flat.length, this.auxPtr, this.auxSize, tao ? 1 : 0);
    const dv = this._memDV();
    const bits = dv.getUint32(this.outMetaPtr + 4, true);
    if (n < 0) {
      return { ok: false, error: errorName(n), errorCode: n, bits };
    }
    return {
      ok: true,
      payload: this._memU8().slice(this.auxPtr, this.auxPtr + n),
      bits,
      bytesUsed: n,
    };
  }

  decodePayload(typeOrName, partName, payloadBytes, tao = true) {
    const typeDef = this.resolveType(typeOrName);
    if (!typeDef) return { ok: false, error: `Unknown type ${typeOrName}`, errorCode: -1 };
    const bytes = payloadBytes instanceof Uint8Array ? payloadBytes : new Uint8Array(payloadBytes || []);
    if (bytes.length > this.ioSize) return { ok: false, error: 'DC_ERR_BUFFER', errorCode: -6 };
    const { partNum, partKey } = this._partInfo(typeDef, partName);
    this._memU8().set(bytes, this.ioPtr);
    const n = this.e.twai_decode(typeDef.index, partNum, this.ioPtr, bytes.length, tao ? 1 : 0);
    const dv = this._memDV();
    const valCount = dv.getUint32(this.outMetaPtr, true);
    const bits = dv.getUint32(this.outMetaPtr + 4, true);
    if (n < 0) {
      return { ok: false, type: typeDef, part: partKey, error: errorName(n), errorCode: n, bits };
    }
    const flat = this._readValues(valCount);
    const cursor = { pos: 0 };
    const value = this._unflattenObject(typeDef, partName, flat, cursor);
    return {
      ok: true,
      type: typeDef,
      part: partKey,
      value,
      bytesUsed: n,
      bits,
    };
  }

  decodeTransfer(transfer) {
    const typeDef = this.lookupByTransfer(transfer.transferKind, transfer.dtid);
    if (!typeDef) {
      return {
        ok: false,
        unknownType: true,
        error: `Unknown ${transfer.transferKind === TRANSFER_MESSAGE ? 'message' : 'service'} DTID ${transfer.dtid}`,
      };
    }
    const partName = transfer.transferKind === TRANSFER_RESPONSE ? 'response'
      : (transfer.transferKind === TRANSFER_REQUEST ? 'request' : 'message');
    return this.decodePayload(typeDef, partName, transfer.payload, !transfer.canfd);
  }

  segmentTransfer({
    type,
    transferKind = TRANSFER_MESSAGE,
    dtid,
    crcSeed,
    srcNodeId = 127,
    dstNodeId = 0,
    priority = 16,
    transferId = 0,
    canfd = false,
    payload,
    nowUs = 0n,
  }) {
    const typeDef = type ? this.resolveType(type) : this.lookupByTransfer(transferKind, dtid);
    const effDtid = dtid ?? typeDef?.dtid;
    if (!Number.isInteger(effDtid) || effDtid < 0) {
      throw new Error(`Data type "${typeDef?.name || type || 'unknown'}" has no default data type ID`);
    }
    const effSeed = crcSeed ?? typeDef?.crcSeed ?? 0xFFFF;
    const bytes = payload instanceof Uint8Array ? payload : new Uint8Array(payload || []);
    if (bytes.length > this.ioSize) throw new Error('Payload exceeds scratch buffer');
    this._memU8().set(bytes, this.ioPtr);

    const ts = typeof nowUs === 'bigint' ? nowUs : BigInt(Math.max(0, Math.floor(nowUs)));

    const rc = this.e.twai_tx_transfer(
      transferKind,
      effDtid,
      effSeed,
      srcNodeId & 0x7F,
      dstNodeId & 0x7F,
      priority & 0x1F,
      transferId & 0x1F,
      canfd ? 1 : 0,
      this.ioPtr,
      bytes.length,
      ts
    );
    if (rc < 0) {
      throw new Error(`twai_tx_transfer failed: ${errorName(rc)}`);
    }
    const frames = [];
    while (this.e.twai_tx_frame_count() > 0) {
      const p = this.e.twai_tx_frame_peek();
      frames.push(this._readFrameInfo(p));
      this.e.twai_tx_frame_pop();
    }
    return frames;
  }

  findEnumAnnotation(typeDef, partKey, fieldName, value) {
    const ctable = typeDef.constants?.[partKey];
    if (!ctable || !fieldName) return null;
    const prefix = fieldName.toUpperCase() + '_';
    for (const [k, v] of Object.entries(ctable)) {
      if (k.startsWith(prefix) && String(v) === String(value)) {
        return k;
      }
    }
    // Only fall back to generic enum prefixes when the field itself is a
    // generic single-value wrapper (`value`, `error`, `opcode`, `status`).
    const fLow = fieldName.toLowerCase();
    if (fLow === 'value' || fLow === 'error' || fLow === 'opcode' || fLow === 'status') {
      for (const [k, v] of Object.entries(ctable)) {
        if (String(v) === String(value) && (k.startsWith('ERROR_') || k.startsWith('OPCODE_') || k.startsWith('STATUS_') || k.startsWith('LEVEL_'))) {
          return k;
        }
      }
    }
    return null;
  }

  formatYaml(typeOrName, partName, obj, indent = 0) {
    const typeDef = this.resolveType(typeOrName);
    if (!typeDef || !obj || typeof obj !== 'object') return JSON.stringify(obj, null, 2);
    const { fields, partKey, isUnion } = this._partInfo(typeDef, partName);
    const pad = '  '.repeat(indent);
    const lines = [];

    const fmtVal = (f, val) => {
      if (f.arrayMode !== 'none') {
        if (!Array.isArray(val)) return String(val);
        if (f.code === 'struct') {
          if (val.length === 0) return '[]';
          const items = val.map((el) => {
            const sub = this.formatYaml(f.nestedType, 'message', el, indent + 2);
            const firstLine = sub.split('\n');
            return `${pad}  - ${firstLine[0].trimStart()}` +
              (firstLine.length > 1 ? '\n' + firstLine.slice(1).join('\n') : '');
          });
          return '\n' + items.join('\n');
        }
        if (f.code === 'uint' && f.bits === 8 && val.length > 0) {
          const printable = val.every((b) => (b >= 32 && b <= 126) || b === 9 || b === 10 || b === 13);
          const arrText = val.length <= 24 ? `[${val.join(', ')}]` : `[${val.slice(0, 16).join(', ')}, ... (${val.length} B)]`;
          if (printable) {
            const txt = String.fromCharCode(...val);
            return `${JSON.stringify(txt)}  # ${val.length} bytes`;
          }
          return `${arrText}  # hex: ${bytesToHex(val)}`;
        }
        if (val.length <= 16) return `[${val.map((x) => typeof x === 'number' && !Number.isInteger(x) ? Number(x.toPrecision(6)) : x).join(', ')}]`;
        return `[${val.slice(0, 12).join(', ')}, ... (${val.length} items)]`;
      }
      if (f.code === 'struct') {
        const sub = this.formatYaml(f.nestedType, 'message', val, indent + 1);
        return sub ? '\n' + sub : '{}';
      }
      if (f.code === 'float') {
        if (Number.isNaN(val)) return 'nan';
        if (!Number.isFinite(val)) return val > 0 ? 'inf' : '-inf';
        return String(Number(val.toPrecision(7)));
      }
      const ann = this.findEnumAnnotation(typeDef, partKey, f.name, val);
      return ann ? `${val}  # ${ann}` : String(val);
    };

    const activeFields = isUnion
      ? fields.filter((f) => f.name && Object.prototype.hasOwnProperty.call(obj, f.name))
      : fields.filter((f) => f.code !== 'void');

    for (const f of activeFields) {
      const formatted = fmtVal(f, obj[f.name]);
      if (formatted.startsWith('\n')) {
        lines.push(`${pad}${f.name}:${formatted}`);
      } else {
        lines.push(`${pad}${f.name}: ${formatted}`);
      }
    }
    return lines.join('\n');
  }
}
