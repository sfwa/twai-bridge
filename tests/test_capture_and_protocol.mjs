import assert from 'node:assert/strict';
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import vm from 'node:vm';

import {
  BusUtilizationTracker,
  CAN_EXT_8B_BITS,
  calcFrameUtilizationPct,
  formatUtilPair,
  formatUtilPct,
  maxCanFramesPerSec,
} from '../web/bus_util.js';
import {
  CaptureStore,
  LEGACY_STORAGE_KEY,
  MAX_MAX_FRAMES,
  MIN_MAX_FRAMES,
  MemoryIndexedDbBackend,
  decodeFramesChunk,
  encodeFramesChunk,
  exportCaptureJson,
  exportCaptureNdjson,
  filterCapturedFrames,
  parseCaptureVector,
} from '../web/capture.js';
import {
  computeShiftRangeSelection,
  formatNodeIdRanges,
  listNumericFieldPaths,
} from '../web/combobox.js';
import {
  CONFIG_FORMAT,
  clearConfigStorage,
  loadConfigFromStorage,
  parseConfigJson,
  saveConfigToStorage,
  serializeConfig,
} from '../web/config_store.js';
import {
  extractNumericField,
  formatAxisTick,
  resolveAxisRange,
} from '../web/plotter.js';
import {
  DemoBusSimulator,
  DroneCanProtocolManager,
} from '../web/protocol.js';
import {
  CobsStreamDecoder,
  DEFAULT_BRIDGE_IP,
  SERIAL_FRAME_CAN_ENV,
  SERIAL_FRAME_JSON,
  TARGET_DEMO,
  TARGET_SERIAL_PICK,
  buildConnectionTargetOptions,
  cobsDecode,
  cobsEncode,
  describeSerialPortInfo,
  packSerialFrame,
  parseConnectionTarget,
  recordRecentTarget,
} from '../web/transport.js';
import {
  DroneCanWasm,
  TRANSFER_MESSAGE,
  TRANSFER_REQUEST,
} from '../web/wasm_bridge.js';

const ROOT = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..');
const wasmBytes = fs.readFileSync(path.join(ROOT, 'build', 'twai_bridge.wasm'));
const constants = JSON.parse(fs.readFileSync(path.join(ROOT, 'build', 'dsdl_constants.json'), 'utf8'));

class MemoryStorage {
  constructor() { this.map = new Map(); }
  getItem(k) { return this.map.has(k) ? this.map.get(k) : null; }
  setItem(k, v) { this.map.set(k, String(v)); }
  removeItem(k) { this.map.delete(k); }
}

let passed = 0;
async function test(name, fn) {
  await fn();
  passed++;
  console.log(`  PASS  ${name}`);
}

const dc = await DroneCanWasm.fromBytes(wasmBytes, constants);

console.log('Running capture, replay, protocol, and bundle verification suite...');

await test('CaptureStore persists binary chunks to IndexedDB, restores, migrates legacy localStorage, filters, and round-trips NDJSON & JSON', async () => {
  const backend = new MemoryIndexedDbBackend();
  const store = new CaptureStore({ backend, legacyStorage: null, maxFrames: 500 });

  const makeMsgFrame = (src, typeName, val, tsUs, tid) => {
    const enc = dc.encodePayload(typeName, 'message', val, true);
    const segs = dc.segmentTransfer({
      type: typeName,
      transferKind: TRANSFER_MESSAGE,
      srcNodeId: src,
      priority: 16,
      transferId: tid,
      payload: enc.payload,
      nowUs: tsUs,
    });
    return { ...segs[0], dir: 'rx', timestampUs: tsUs };
  };

  const makeReqFrame = (src, dst, typeName, val, tsUs, tid) => {
    const enc = dc.encodePayload(typeName, 'request', val, true);
    const segs = dc.segmentTransfer({
      type: typeName,
      transferKind: TRANSFER_REQUEST,
      srcNodeId: src,
      dstNodeId: dst,
      priority: 20,
      transferId: tid,
      payload: enc.payload,
      nowUs: tsUs,
    });
    return { ...segs[0], dir: 'tx', timestampUs: tsUs };
  };

  const t0 = 1_000_000_000n;
  store.append(makeMsgFrame(18, 'uavcan.protocol.NodeStatus', { uptime_sec: 1, health: 0, mode: 0, sub_mode: 0, vendor_specific_status_code: 0 }, t0, 0));
  store.append(makeMsgFrame(42, 'uavcan.protocol.NodeStatus', { uptime_sec: 2, health: 0, mode: 0, sub_mode: 0, vendor_specific_status_code: 0 }, t0 + 1_000_000n, 1));
  store.append(makeReqFrame(127, 42, 'uavcan.protocol.GetNodeInfo', {}, t0 + 2_000_000n, 2));
  store.append(makeMsgFrame(51, 'uavcan.equipment.esc.RawCommand', { cmd: [100, 200] }, t0 + 3_000_000n, 3));

  // Verify compact binary chunk encoding (8B header + 15B/frame + payload bytes)
  const rawChunk = encodeFramesChunk(store.frames);
  const decodedChunk = decodeFramesChunk(rawChunk, dc);
  assert.equal(decodedChunk.length, 4);
  assert.equal(decodedChunk[2].dir, 'tx');
  assert.equal(decodedChunk[2].timestampUs, t0 + 2_000_000n);
  assert.ok(decodedChunk[0].udp.length >= 10);

  const bytes = await store.persist();
  assert.equal(bytes, rawChunk.byteLength);

  const restoredStore = new CaptureStore({ backend, legacyStorage: null, maxFrames: 500 });
  assert.equal(await restoredStore.restore(dc), 4);
  assert.equal(restoredStore.getStats().persistedFrames, 4);
  assert.equal(restoredStore.getStats().persistedBytes, bytes);

  // Filter by time range [0.5s, 2.5s] -> frames at 1s and 2s
  const byTime = filterCapturedFrames(restoredStore.frames, { startSec: 0.5, endSec: 2.5 }, dc);
  assert.equal(byTime.length, 2);

  // Filter by node range [40, 50] matching src or dst -> node 42 message + request to dst 42
  const byNode = filterCapturedFrames(restoredStore.frames, { nodeMin: 40, nodeMax: 50, nodeMatch: 'either' }, dc);
  assert.equal(byNode.length, 2);

  // Filter by traffic type = request -> GetNodeInfo request only
  const byType = filterCapturedFrames(restoredStore.frames, { trafficType: 'request' }, dc);
  assert.equal(byType.length, 1);

  // Filter by DSDL name -> RawCommand only
  const byName = filterCapturedFrames(restoredStore.frames, { dtidQuery: 'RawCommand' }, dc);
  assert.equal(byName.length, 1);

  // Multi-select dtidSet + dtidAll filtering
  const byMultiType = filterCapturedFrames(restoredStore.frames, {
    dtidSet: new Set(['uavcan.protocol.NodeStatus', 'uavcan.equipment.esc.RawCommand']),
    dtidAll: false,
  }, dc);
  assert.equal(byMultiType.length, 3);
  const byAllTypes = filterCapturedFrames(restoredStore.frames, {
    dtidSet: new Set(['uavcan.protocol.NodeStatus']),
    dtidAll: true,
  }, dc);
  assert.equal(byAllTypes.length, 4);

  // NDJSON and JSON export -> parse round-trip
  const ndjson = exportCaptureNdjson(restoredStore.frames, { codec: 'sfwa' });
  const parsedNd = parseCaptureVector(ndjson, dc);
  assert.equal(parsedNd.frames.length, 4);
  assert.equal(parsedNd.frames[1].canId, restoredStore.frames[1].canId);

  const jsonTxt = exportCaptureJson(restoredStore.frames, { codec: 'sfwa' });
  const parsedJs = parseCaptureVector(jsonTxt, dc);
  assert.equal(parsedJs.frames.length, 4);
  assert.equal(parsedJs.frames[3].canId, restoredStore.frames[3].canId);

  // One-time transparent migration from legacy localStorage NDJSON into IndexedDB
  const legacyStorage = new MemoryStorage();
  legacyStorage.setItem(LEGACY_STORAGE_KEY, ndjson);
  const freshBackend = new MemoryIndexedDbBackend();
  const migratedStore = new CaptureStore({ backend: freshBackend, legacyStorage, maxFrames: 500 });
  assert.equal(await migratedStore.restore(dc), 4);
  assert.equal(legacyStorage.getItem(LEGACY_STORAGE_KEY), null);
  assert.equal((await freshBackend.getAllChunks()).length, 1);
});

await test('end-to-end DroneCAN NodeMonitor, ParamClient, RestartNode, and Remote Firmware Update over DemoBus', async () => {
  dc.resetTransport();
  dc.setNodeId(127);

  let sim;
  let proto;

  const deliverFrame = (frame, fromTx) => {
    const { transfers } = dc.rxFrame(frame);
    for (const x of transfers) {
      const dec = dc.decodeTransfer(x);
      if (dec.ok) {
        proto.onDecodedTransfer(x, dec, Date.now());
        if (fromTx) {
          sim.onGuiTransfer(x, dec);
        }
      }
    }
  };

  sim = new DemoBusSimulator(dc, (frame) => deliverFrame(frame, false));
  proto = new DroneCanProtocolManager(dc, {
    sendTransfer: ({ type, transferKind, srcNodeId, dstNodeId, priority, transferId, canfd, payload }) => {
      const frames = dc.segmentTransfer({
        type, transferKind, srcNodeId, dstNodeId, priority, transferId, canfd, payload, nowUs: BigInt(Date.now()) * 1000n,
      });
      for (const f of frames) deliverFrame({ ...f, dir: 'tx' }, true);
    },
    getLocalNodeId: () => 127,
  });

  // Step simulator once to publish NodeStatus
  sim._step();
  assert.ok(proto.nodes.has(42));
  assert.ok(proto.nodes.has(51));
  assert.ok(proto.nodes.has(18));

  // Query GetNodeInfo
  const info = await proto.requestNodeInfo(42);
  assert.ok(info);
  assert.equal(Buffer.from(info.name).toString(), 'org.sfwa.airspeed');
  assert.equal(info.software_version.minor, 4);

  // Fetch all parameters & edit one
  const params = await proto.fetchAllParams(42);
  assert.equal(params.length, 4);
  assert.equal(params[1].name, 'PITOT_CAL_SCALE');
  const updated = await proto.setParam(42, 'PUB_RATE_HZ', 'integer', 50);
  assert.equal(updated.value, 50);

  // Save & Restart
  assert.equal(await proto.executeParamOpcode(42, 0), true);
  assert.equal(await proto.restartNode(42), true);

  // Full multi-chunk Remote Firmware Update (1024 B = 4 x 256 B chunks + final 0-byte EOF read)
  const image = new Uint8Array(1024);
  for (let i = 0; i < image.length; i++) image[i] = i & 0xFF;
  const accepted = await proto.startFirmwareUpdate(42, 'airspeed-1.5.bin', image);
  assert.equal(accepted, true);
  assert.equal(proto.fw.getInfoHits, 1);

  // Drive simulated bootloader reads until complete
  for (let step = 0; step < 10 && proto.fw.state !== 'done'; step++) {
    sim._step();
  }
  await new Promise((r) => setTimeout(r, 400));
  assert.equal(proto.fw.state, 'done', `expected firmware update done, got ${proto.fw.state}: ${proto.fw.message}`);
  assert.equal(proto.fw.readOffset, 1024);
  assert.equal(sim.nodes[42].swMinor, 5);
});

await test('combobox helpers enumerate valid DSDL numeric field paths and compute shift-click node ranges', () => {
  const airPaths = listNumericFieldPaths(dc, 'uavcan.equipment.air_data.RawAirData', 'message').map((p) => p.path);
  assert.ok(airPaths.includes('static_pressure'));
  assert.ok(airPaths.includes('differential_pressure'));
  assert.ok(!airPaths.includes('nonexistent_field'));

  const fixPaths = listNumericFieldPaths(dc, 'uavcan.equipment.gnss.Fix2', 'message').map((p) => p.path);
  assert.ok(fixPaths.includes('timestamp.usec'));
  assert.ok(fixPaths.includes('ned_velocity.0'));
  assert.ok(fixPaths.includes('ned_velocity.2'));
  assert.ok(!fixPaths.includes('ned_velocity.3'));

  assert.equal(formatNodeIdRanges(['42', '18', '19', '20', '51']), '18-20,42,51');
  assert.equal(formatNodeIdRanges(new Set(['51', '18', '42'])), '18,42,51');

  const visible = ['10', '18', '42', '51', '127'];
  const afterShift = computeShiftRangeSelection(visible, new Set(['18']), 1, 3, true);
  assert.deepEqual(Array.from(afterShift).sort(), ['18', '42', '51']);
  const afterUnshift = computeShiftRangeSelection(visible, afterShift, 1, 2, false);
  assert.deepEqual(Array.from(afterUnshift), ['51']);
});

await test('plotter axis scale resolution supports auto, fixed, rolling negative time windows, and nested fields', () => {
  assert.equal(extractNumericField({ a: { b: [10, 25.5] } }, 'a.b.1'), 25.5);
  assert.equal(extractNumericField({ flag: true }, 'flag'), 1);
  assert.equal(extractNumericField({ flag: false }, 'flag'), 0);
  assert.equal(extractNumericField({ a: 1 }, 'missing.path'), undefined);

  const autoY = resolveAxisRange([10, 20], { mode: 'auto' });
  assert.equal(autoY.fixed, false);
  assert.ok(autoY.min < 10 && autoY.max > 20);

  const fixedY = resolveAxisRange([10, 20], { mode: 'fixed', min: -5, max: 50 });
  assert.equal(fixedY.fixed, true);
  assert.equal(fixedY.min, -5);
  assert.equal(fixedY.max, 50);

  // Invalid fixed range (min >= max) falls back to auto
  const invalidFixed = resolveAxisRange([10, 20], { mode: 'fixed', min: 30, max: 10 });
  assert.equal(invalidFixed.fixed, false);

  // Rolling time window [-10, 0] anchored at latest timestamp 42.5s
  const rollingT = resolveAxisRange([10, 42.5], { mode: 'fixed', min: -10, max: 0 }, { isTime: true });
  assert.equal(rollingT.fixed, true);
  assert.equal(rollingT.rolling, true);
  assert.equal(rollingT.min, 32.5);
  assert.equal(rollingT.max, 42.5);

  assert.equal(formatAxisTick(0), '0');
  assert.equal(formatAxisTick(12.345), '12.345');
});

await test('config_store persists UI and bridge configuration to localStorage and round-trips JSON export/import', () => {
  const storage = new MemoryStorage();
  const sample = {
    connection: {
      bridgeHost: '192.168.4.1',
      localNodeId: 120,
      recentTargets: [
        { value: '192.168.4.1', label: '192.168.4.1', kind: 'ws', lastUsed: 1700000000000 },
        { value: 'serial:303a:1001', label: 'USB Serial (ESP32-C3 303A:1001)', kind: 'serial', lastUsed: 1699999999000 },
      ],
    },
    bridge: {
      node_mode: 'static',
      static_node_id: 99,
      preferred_node_id: 12,
      allocator_min_id: 10,
      allocator_max_id: 110,
      can_bitrate: 500000,
    },
    ui: {
      activeTab: 'plotter',
      monitor: { view: 'transfers', dir: 'rx', kind: 'message', nodes: '18,42', types: ['uavcan.protocol.NodeStatus'], autoScroll: false },
      logs: { nodes: '42', level: '2', text: 'pitot' },
      capture: { maxFrames: 25000, autoPersist: false },
      plotter: {
        charts: [
          {
            title: 'Airspeed XY',
            xAxis: { mode: 'field', typeName: 'uavcan.equipment.air_data.RawAirData', fieldPath: 'static_pressure' },
            xScale: { mode: 'fixed', min: 95000, max: 105000 },
            yScale: { mode: 'fixed', min: -50, max: 400 },
            draft: { nodeSpec: '42', typeName: 'uavcan.equipment.air_data.RawAirData', fields: ['differential_pressure', 'static_air_temperature'] },
            traces: [
              { nodeSpec: '42', typeName: 'uavcan.equipment.air_data.RawAirData', fieldPath: 'differential_pressure', color: '#FF8000' },
            ],
          },
        ],
      },
    },
  };

  const saved = saveConfigToStorage(sample, storage);
  assert.ok(saved && saved.bytes > 0);
  const loaded = loadConfigFromStorage(storage);
  assert.equal(loaded.format, CONFIG_FORMAT);
  assert.equal(loaded.connection.bridgeHost, '192.168.4.1');
  assert.equal(loaded.connection.localNodeId, 120);
  assert.equal(loaded.connection.recentTargets.length, 2);
  assert.equal(loaded.connection.recentTargets[1].kind, 'serial');
  assert.equal(loaded.bridge.node_mode, 'static');
  assert.equal(loaded.bridge.can_bitrate, 500000);
  assert.equal(loaded.ui.activeTab, 'plotter');
  assert.equal(loaded.ui.monitor.autoScroll, false);
  assert.equal(loaded.ui.capture.maxFrames, 25000);
  assert.equal(loaded.ui.capture.autoPersist, false);
  assert.equal(loaded.ui.plotter.charts.length, 1);
  assert.equal(loaded.ui.plotter.charts[0].xAxis.mode, 'field');
  assert.deepEqual(loaded.ui.plotter.charts[0].xScale, { mode: 'fixed', min: 95000, max: 105000 });
  assert.deepEqual(loaded.ui.plotter.charts[0].draft.fields, ['differential_pressure', 'static_air_temperature']);

  const jsonText = serializeConfig(loaded);
  const reparsed = parseConfigJson(jsonText);
  assert.deepEqual(reparsed.bridge, loaded.bridge);
  assert.deepEqual(reparsed.ui.plotter.charts, loaded.ui.plotter.charts);

  assert.throws(() => parseConfigJson('{"format":"twai-bridge-capture-v1"}'), /Unsupported config format/);
  // Auto TWAI bitrate (0) allowed for static/dynamic, clamped to 1 Mbps for allocator
  const autoStatic = parseConfigJson(JSON.stringify({
    bridge: { node_mode: 'static', can_bitrate: 0, wifi_ssid: 'twai-bridge ABCDEF', wifi_password: 'twai-abcdef' },
  }));
  assert.equal(autoStatic.bridge.can_bitrate, 0);
  assert.equal(autoStatic.bridge.wifi_ssid, 'twai-bridge ABCDEF');
  assert.equal(autoStatic.bridge.wifi_password, 'twai-abcdef');
  const autoAlloc = parseConfigJson(JSON.stringify({
    bridge: { node_mode: 'allocator', can_bitrate: 0 },
  }));
  assert.equal(autoAlloc.bridge.can_bitrate, 1000000);

  // Capture maxFrames clamping in config_store
  const clampedCap = parseConfigJson(JSON.stringify({
    ui: { capture: { maxFrames: 12 } },
  }));
  assert.equal(clampedCap.ui.capture.maxFrames, MIN_MAX_FRAMES);
  const clampedCapHi = parseConfigJson(JSON.stringify({
    ui: { capture: { maxFrames: 9_999_999 } },
  }));
  assert.equal(clampedCapHi.ui.capture.maxFrames, MAX_MAX_FRAMES);

  clearConfigStorage(storage);
  assert.equal(loadConfigFromStorage(storage), null);
});

await test('CaptureStore supports runtime-configurable buffer sizing, incremental IndexedDB pruning, and trimming', async () => {
  const backend = new MemoryIndexedDbBackend();
  const store = new CaptureStore({ backend, legacyStorage: null, maxFrames: 200 });
  assert.equal(store.maxFrames, 200);

  for (let i = 0; i < 250; i++) {
    store.append({
      timestampUs: BigInt(1_000_000 + i * 1000),
      canId: 0x1801552A,
      extended: true,
      canfd: false,
      dir: 'rx',
      iface: 0,
      data: new Uint8Array([i & 0xFF, 0, 0, 0, 0, 0, 0, 0xC0]),
    });
    if (i === 99 || i === 199 || i === 249) {
      await store.persist();
    }
  }
  assert.equal(store.count, 200);
  assert.equal(store.frames[0].data[0], 50);
  assert.equal(store.frames[199].data[0], 249);

  // Shrink below current count -> keeps newest 120 in RAM and compacts IndexedDB to 120 frames
  assert.equal(store.setMaxFrames(120), 120);
  assert.equal(store.count, 120);
  assert.equal(store.frames[0].data[0], 130);
  assert.equal(store.frames[119].data[0], 249);

  await store.persist();
  assert.equal(store.getStats().persistedFrames, 120);
  assert.equal(store.getStats().persistedBytes, 8 + 120 * 23);

  const reloaded = new CaptureStore({ backend, legacyStorage: null, maxFrames: 120 });
  assert.equal(await reloaded.restore(dc), 120);
  assert.equal(reloaded.frames[0].data[0], 130);
  assert.equal(reloaded.frames[119].data[0], 249);

  // Clear wipes IndexedDB as well
  await store.clear();
  assert.equal(store.count, 0);
  assert.equal((await backend.getAllChunks()).length, 0);

  // Out-of-range clamps to [MIN_MAX_FRAMES, MAX_MAX_FRAMES]
  assert.equal(store.setMaxFrames(5), MIN_MAX_FRAMES);
  assert.equal(store.maxFrames, MIN_MAX_FRAMES);
  assert.equal(store.setMaxFrames(10_000_000), MAX_MAX_FRAMES);
  assert.equal(store.maxFrames, MAX_MAX_FRAMES);
});

await test('BusUtilizationTracker computes 1-sec frame utilization avg and peak across 1/2/5 minute windows', () => {
  const max1m = maxCanFramesPerSec(1_000_000);
  assert.ok(Math.abs(max1m - (1_000_000 / CAN_EXT_8B_BITS)) < 1e-6);
  assert.equal(maxCanFramesPerSec(0), 0);
  assert.equal(calcFrameUtilizationPct(100, 0), null);
  assert.ok(Math.abs(calcFrameUtilizationPct(max1m / 2, 1_000_000) - 50) < 1e-6);
  // 500 kbps doubles utilization for identical frame count
  assert.ok(Math.abs(calcFrameUtilizationPct(max1m / 4, 500_000) - 50) < 1e-6);

  const tracker = new BusUtilizationTracker();
  const baseMs = 1_700_000_000_000; // aligned on whole second
  tracker.reset({ active: true });

  // Helper to inject N frames in a given second offset
  const pushSec = (secOffset, count, bitrate = 1_000_000) => {
    const t = baseMs + secOffset * 1000 + 10;
    if (count === 0) {
      tracker.tick(t, bitrate);
    } else {
      for (let i = 0; i < count; i++) tracker.recordFrame(t, bitrate);
    }
  };

  // Second 10 (in 5m window only): ~50% peak (3817 frames @ 1 Mbps)
  pushSec(0, 0);
  pushSec(10, 3817);
  // Second 200 (in 2m & 5m windows): ~25% peak (1908 frames @ 1 Mbps)
  pushSec(200, 1908);
  // Seconds 240..299 (last 1m): steady ~10% (763 frames/sec @ 1 Mbps)
  for (let s = 240; s < 300; s++) {
    pushSec(s, 763);
  }
  // Roll over second 299 -> completed 300 samples [0..299]
  tracker.tick(baseMs + 300 * 1000, 1_000_000);

  const sum = tracker.getSummary();
  assert.equal(sum.totalSamples, 300);
  assert.equal(sum.m1.sampleCount, 60);
  assert.equal(sum.m2.sampleCount, 120);
  assert.equal(sum.m5.sampleCount, 300);

  const pct10 = calcFrameUtilizationPct(763, 1_000_000);
  const pct25 = calcFrameUtilizationPct(1908, 1_000_000);
  const pct50 = calcFrameUtilizationPct(3817, 1_000_000);

  assert.ok(Math.abs(sum.m1.avgPct - pct10) < 1e-6);
  assert.ok(Math.abs(sum.m1.peakPct - pct10) < 1e-6);
  assert.ok(Math.abs(sum.m2.peakPct - pct25) < 1e-6);
  assert.ok(Math.abs(sum.m2.avgPct - ((60 * pct10 + pct25) / 120)) < 1e-6);
  assert.ok(Math.abs(sum.m5.peakPct - pct50) < 1e-6);
  assert.ok(Math.abs(sum.m5.avgPct - ((60 * pct10 + pct25 + pct50) / 300)) < 1e-6);

  assert.equal(formatUtilPct(null), '—');
  assert.equal(formatUtilPct(0), '0.0%');
  assert.equal(formatUtilPct(0.013), '0.01%');
  assert.equal(formatUtilPct(12.34), '12.3%');
  assert.equal(formatUtilPct(100), '100%');
  assert.equal(formatUtilPair(sum.m1), '10.0/10.0%');
  assert.equal(formatUtilPair({ sampleCount: 0, avgPct: null, peakPct: null }), '—');
});

await test('COBS WebSerial framing round-trips zero-heavy binary envelopes and JSON control frames across split chunks', () => {
  const sample = new Uint8Array([0x00, 0x11, 0x00, 0x00, 0x22, 0x33, 0x00]);
  const enc = cobsEncode(sample);
  assert.ok(!enc.includes(0));
  assert.deepEqual(cobsDecode(enc), sample);

  const jsonBytes = new TextEncoder().encode('{"type":"get_status"}');
  const envBytes = new Uint8Array([0x35, 0x29, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x34, 0x29]);
  const wire = new Uint8Array([...packSerialFrame(SERIAL_FRAME_JSON, jsonBytes), ...packSerialFrame(SERIAL_FRAME_CAN_ENV, envBytes)]);

  const received = [];
  const dec = new CobsStreamDecoder((t, p) => received.push({ t, p: new Uint8Array(p) }));
  // Feed 3 bytes at a time to simulate arbitrary USB CDC chunking
  for (let i = 0; i < wire.length; i += 3) {
    dec.push(wire.subarray(i, i + 3));
  }
  assert.equal(received.length, 2);
  assert.equal(received[0].t, SERIAL_FRAME_JSON);
  assert.equal(new TextDecoder().decode(received[0].p), '{"type":"get_status"}');
  assert.equal(received[1].t, SERIAL_FRAME_CAN_ENV);
  assert.deepEqual(received[1].p, envBytes);
});

await test('connection target parser, serial descriptors, recent history, and autocomplete option builder work cleanly', () => {
  assert.deepEqual(parseConnectionTarget('demo'), { kind: 'demo', value: TARGET_DEMO });
  assert.deepEqual(parseConnectionTarget('Demo Bus'), { kind: 'demo', value: TARGET_DEMO });
  assert.deepEqual(parseConnectionTarget('serial:pick'), { kind: 'serial', portKey: null, value: TARGET_SERIAL_PICK });
  assert.deepEqual(parseConnectionTarget('USB Serial device…'), { kind: 'serial', portKey: null, value: TARGET_SERIAL_PICK });
  assert.deepEqual(parseConnectionTarget('serial:303a:1001'), { kind: 'serial', portKey: 'serial:303a:1001', value: 'serial:303a:1001' });
  assert.deepEqual(parseConnectionTarget('ws://10.65.82.1:80/'), { kind: 'ws', host: '10.65.82.1:80', value: '10.65.82.1:80' });

  const esp0 = describeSerialPortInfo({ usbVendorId: 0x303A, usbProductId: 0x1001 }, 0);
  assert.equal(esp0.key, 'serial:303a:1001');
  assert.equal(esp0.label, 'USB Serial (ESP32-C3 303A:1001)');
  const esp1 = describeSerialPortInfo({ usbVendorId: 0x303A, usbProductId: 0x1001 }, 1);
  assert.equal(esp1.key, 'serial:303a:1001#2');

  let recents = [];
  recents = recordRecentTarget(recents, { value: '192.168.1.50:8080', kind: 'ws', lastUsed: 1 });
  recents = recordRecentTarget(recents, { value: esp0.key, label: esp0.label, kind: 'serial', lastUsed: 2 });
  recents = recordRecentTarget(recents, { value: TARGET_DEMO, kind: 'demo', lastUsed: 3 }); // ignored
  recents = recordRecentTarget(recents, { value: '192.168.1.50:8080', kind: 'ws', lastUsed: 4 }); // promoted to front
  assert.equal(recents.length, 2);
  assert.equal(recents[0].value, '192.168.1.50:8080');
  assert.equal(recents[1].value, 'serial:303a:1001');

  const opts = buildConnectionTargetOptions({
    defaultHost: DEFAULT_BRIDGE_IP,
    pageHost: '127.0.0.1:18080',
    grantedSerialPorts: [esp0],
    recentTargets: recents,
  });
  const vals = opts.map((o) => o.value);
  assert.deepEqual(vals, [
    '127.0.0.1:18080',
    '10.65.82.1',
    'serial:303a:1001',
    'serial:pick',
    '192.168.1.50:8080',
    'demo',
  ]);
});

await test('bundled dist/index.html inline JS parses cleanly, has zero native selects, and embeds valid WASM archive', async () => {
  const html = fs.readFileSync(path.join(ROOT, 'dist', 'index.html'), 'utf8');
  assert.ok(html.includes('window.__TWAI_WASM_B64__='));
  assert.ok(html.includes('#FF8000'));
  assert.ok(html.includes('id="conn-target-combo"'));
  assert.ok(html.includes('id="btn-connect"'));
  assert.ok(!html.includes('id="conn-pill"'), 'connected status pill should be removed');
  assert.ok(!html.includes('id="btn-serial"'), 'separate USB Serial button should be removed');
  assert.ok(!html.includes('id="btn-demo"'), 'separate Demo Bus button should be removed');
  assert.ok(!html.includes('id="btn-disconnect"'), 'separate Disconnect button should be removed');
  assert.ok(html.includes('id="cap-max-frames"'));
  assert.ok(html.includes('IndexedDB Footprint'));
  assert.ok(!html.includes('localStorage Footprint'), 'capture footprint label should use IndexedDB');
  assert.ok(html.includes('id="meta-util-1m"'));
  assert.ok(html.includes('id="meta-util-2m"'));
  assert.ok(html.includes('id="meta-util-5m"'));
  assert.ok(!/<select[\s>]/i.test(html), 'bundled HTML should not contain raw native <select> elements');
  const m = html.match(/<script>([\s\S]*)<\/script>/);
  assert.ok(m, 'inline <script> block must exist');
  // Parse-check the bundled JS with Node's V8 compiler (does not execute DOM code).
  new vm.Script(m[1], { filename: 'dist/index.html' });

  const b64Match = m[1].match(/window\.__TWAI_WASM_B64__="([^"]+)"/);
  assert.ok(b64Match);
  const embeddedWasm = Buffer.from(b64Match[1], 'base64');
  const mod = await DroneCanWasm.fromBytes(embeddedWasm);
  assert.equal(mod.schema.types.length, 147);
});

console.log(`All ${passed} capture, protocol, and bundle tests passed!`);
