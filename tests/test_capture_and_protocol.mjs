import assert from 'node:assert/strict';
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import vm from 'node:vm';

import {
  CaptureStore,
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
  DemoBusSimulator,
  DroneCanProtocolManager,
} from '../web/protocol.js';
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

await test('CaptureStore persists to localStorage, restores, filters by time/node/type, and round-trips NDJSON & JSON', () => {
  const storage = new MemoryStorage();
  const store = new CaptureStore(storage, { maxFrames: 500, budgetBytes: 200000 });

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

  const bytes = store.persist('sfwa');
  assert.ok(bytes > 0);

  const restoredStore = new CaptureStore(storage);
  assert.equal(restoredStore.restore(dc), 4);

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

await test('bundled dist/index.html inline JS parses cleanly and embeds valid WASM archive', async () => {
  const html = fs.readFileSync(path.join(ROOT, 'dist', 'index.html'), 'utf8');
  assert.ok(html.includes('window.__TWAI_WASM_B64__='));
  assert.ok(html.includes('#FF8000'));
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
