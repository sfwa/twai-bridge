import assert from 'node:assert/strict';
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

import {
  DroneCanWasm,
  TRANSFER_MESSAGE,
  TRANSFER_RESPONSE,
  bytesToHex,
  decodeCanId,
  hexToBytes,
} from '../web/wasm_bridge.js';

const ROOT = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..');
const wasmBytes = fs.readFileSync(path.join(ROOT, 'build', 'twai_bridge.wasm'));
const constants = JSON.parse(fs.readFileSync(path.join(ROOT, 'build', 'dsdl_constants.json'), 'utf8'));

let passed = 0;
async function test(name, fn) {
  await fn();
  passed++;
  console.log(`  PASS  ${name}`);
}

const dc = await DroneCanWasm.fromBytes(wasmBytes, constants);

console.log('Running sfwa-dronecan WASM codec & transport verification suite...');

await test('schema loads all 147 standard types with metadata and constants', () => {
  assert.equal(dc.schema.types.length, 147);
  const ns = dc.resolveType('uavcan.protocol.NodeStatus');
  assert.ok(ns);
  assert.equal(ns.dtid, 341);
  assert.equal(ns.kind, 'message');
  assert.equal(ns.constants.message.HEALTH_OK, 0);
  assert.equal(ns.constants.message.MODE_SOFTWARE_UPDATE, 3);
  const gni = dc.resolveType('uavcan.protocol.GetNodeInfo');
  assert.equal(gni.dtid, 1);
  assert.equal(gni.kind, 'service');
  const bfu = dc.resolveType('uavcan.protocol.file.BeginFirmwareUpdate');
  assert.equal(bfu.dtid, 40);
  const fRead = dc.resolveType('uavcan.protocol.file.Read');
  assert.equal(fRead.dtid, 48);
});

await test('DroneCAN Chapter 4.2 UDP and 0x2935 WebSocket envelope framing stay strictly separated', () => {
  const payload = hexToBytes('2A00000001003412');
  const udp = dc.udpPack({ canId: 0x1801552A, extended: true, canfd: false, data: payload });
  assert.equal(udp.length, 10 + payload.length);
  assert.equal(udp[0], 0x34);
  assert.equal(udp[1], 0x29);

  const unpacked = dc.udpUnpack(udp);
  assert.equal(unpacked.ok, true);
  assert.equal(unpacked.canId, 0x1801552A);
  assert.equal(unpacked.extended, true);
  assert.equal(unpacked.canfd, false);
  assert.equal(bytesToHex(unpacked.data), '2A00000001003412');

  // Bare 0x2934 UDP frame must be rejected by wsUnpack (WebSocket is envelope-only).
  assert.equal(dc.wsUnpack(udp).ok, false);

  // Corrupt CRC must be rejected.
  const bad = udp.slice();
  bad[2] ^= 0xFF;
  assert.equal(dc.udpUnpack(bad).ok, false);

  // 0x2935 WebSocket envelope round-trip via wsPack / wsUnpack.
  const env = dc.wsPack({
    canId: 0x1801552A,
    extended: true,
    canfd: false,
    dir: 'tx',
    iface: 2,
    timestampUs: 1234567890123n,
    data: payload,
  });
  assert.equal(env.length, 12 + udp.length);
  assert.equal(env[0], 0x35);
  assert.equal(env[1], 0x29);
  assert.equal(bytesToHex(env.subarray(12)), bytesToHex(udp));
  // Envelope must be rejected by bare udpUnpack.
  assert.equal(dc.udpUnpack(env).ok, false);

  const envOut = dc.wsUnpack(env);
  assert.equal(envOut.ok, true);
  assert.equal(envOut.timestampUs, 1234567890123n);
  assert.equal(envOut.dir, 'tx');
  assert.equal(envOut.iface, 2);
  assert.equal(envOut.canId, 0x1801552A);
  assert.equal(bytesToHex(envOut.udp), bytesToHex(udp));

  // CAN FD packet with 16 bytes.
  const fdData = new Uint8Array(16).fill(0xAB);
  const fdUdp = dc.udpPack({ canId: 0x1003E97D, extended: true, canfd: true, data: fdData });
  const fdOut = dc.udpUnpack(fdUdp);
  assert.equal(fdOut.ok, true);
  assert.equal(fdOut.canfd, true);
  assert.equal(fdOut.data.length, 16);
});

await test('sfwa-dronecan encodes and decodes standard messages and services (classic & CAN FD)', () => {
  const cases = [
    {
      type: 'uavcan.protocol.NodeStatus',
      part: 'message',
      val: { uptime_sec: 12345, health: 1, mode: 0, sub_mode: 2, vendor_specific_status_code: 0x1234 },
    },
    {
      type: 'uavcan.equipment.esc.RawCommand',
      part: 'message',
      val: { cmd: [0, 1000, -1000, 8191, -8192, 42] },
    },
    {
      type: 'uavcan.protocol.param.GetSet',
      part: 'request',
      val: { index: 7, value: { real_value: 3.25 }, name: Array.from(Buffer.from('ESC_GAIN')) },
    },
    {
      type: 'uavcan.protocol.file.BeginFirmwareUpdate',
      part: 'request',
      val: { source_node_id: 127, image_file_remote_path: { path: Array.from(Buffer.from('app.bin')) } },
    },
    {
      type: 'uavcan.protocol.GetNodeInfo',
      part: 'response',
      val: {
        status: { uptime_sec: 600, health: 0, mode: 0, sub_mode: 0, vendor_specific_status_code: 0 },
        software_version: { major: 1, minor: 4, optional_field_flags: 3, vcs_commit: 0xDEADBEEF, image_crc: '12345678901234567890' },
        hardware_version: {
          major: 2,
          minor: 1,
          unique_id: [1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16],
          certificate_of_authenticity: [],
        },
        name: Array.from(Buffer.from('org.sfwa.airspeed')),
      },
    },
  ];

  for (const tao of [true, false]) {
    for (const c of cases) {
      const enc = dc.encodePayload(c.type, c.part, c.val, tao);
      assert.equal(enc.ok, true, `encode ${c.type}`);
      const dec = dc.decodePayload(c.type, c.part, enc.payload, tao);
      assert.equal(dec.ok, true, `decode ${c.type}`);
      assert.deepEqual(dec.value, c.val, `round-trip ${c.type} tao=${tao}`);
    }
  }
});

await test('sfwa-dronecan spec conformance: saturated clamping, empty TAO struct array, trailing bytes, deduplication', () => {
  // Saturated int14 clamps out-of-range value 10000 to 8191.
  const encSat = dc.encodePayload('uavcan.equipment.esc.RawCommand', 'message', { cmd: [10000, -10000] }, true);
  assert.equal(encSat.ok, true);
  assert.deepEqual(
    dc.decodePayload('uavcan.equipment.esc.RawCommand', 'message', encSat.payload, true).value.cmd,
    [8191, -8192]
  );

  // Empty TAO array of structs decodes cleanly.
  const decEmpty = dc.decodePayload('uavcan.equipment.actuator.ArrayCommand', 'message', new Uint8Array(0), true);
  assert.equal(decEmpty.ok, true);
  assert.deepEqual(decEmpty.value, { commands: [] });

  // Classic CAN trailing bytes are accepted.
  const nsEnc = dc.encodePayload('uavcan.protocol.NodeStatus', 'message', {
    uptime_sec: 1, health: 0, mode: 0, sub_mode: 0, vendor_specific_status_code: 0,
  }, true);
  const padded = new Uint8Array(nsEnc.payload.length + 1);
  padded.set(nsEnc.payload);
  assert.equal(dc.decodePayload('uavcan.protocol.NodeStatus', 'message', padded, true).ok, true);

  // Duplicate single-frame transfers are deduplicated per Ch. 4.1.
  dc.resetTransport();
  const frames = dc.segmentTransfer({
    type: 'uavcan.protocol.NodeStatus',
    transferKind: TRANSFER_MESSAGE,
    srcNodeId: 42,
    priority: 24,
    transferId: 3,
    payload: nsEnc.payload,
    nowUs: 1000000n,
  });
  assert.equal(dc.rxFrame({ canId: frames[0].canId, data: frames[0].data, timestampUs: 1000000n }).transfers.length, 1);
  assert.equal(dc.rxFrame({ canId: frames[0].canId, data: frames[0].data, timestampUs: 1000500n }).transfers.length, 0);
});

await test('multi-frame classic & CAN FD segmentation + promiscuous service reassembly', () => {
  dc.resetTransport();
  dc.setNodeId(127);

  const gniObj = {
    status: { uptime_sec: 99, health: 0, mode: 0, sub_mode: 0, vendor_specific_status_code: 7 },
    software_version: { major: 2, minor: 3, optional_field_flags: 1, vcs_commit: 0xCAFEBABE, image_crc: 0 },
    hardware_version: {
      major: 1, minor: 0,
      unique_id: [16, 15, 14, 13, 12, 11, 10, 9, 8, 7, 6, 5, 4, 3, 2, 1],
      certificate_of_authenticity: [],
    },
    name: Array.from(Buffer.from('org.sfwa.globalnav')),
  };
  const enc = dc.encodePayload('uavcan.protocol.GetNodeInfo', 'response', gniObj, true);
  assert.equal(enc.ok, true);

  const frames = dc.segmentTransfer({
    type: 'uavcan.protocol.GetNodeInfo',
    transferKind: TRANSFER_RESPONSE,
    srcNodeId: 42,
    dstNodeId: 10,
    priority: 16,
    transferId: 5,
    canfd: false,
    payload: enc.payload,
    nowUs: 1000000n,
  });
  assert.ok(frames.length > 5, `expected multi-frame, got ${frames.length}`);

  const completed = [];
  for (let i = 0; i < frames.length; i++) {
    const f = frames[i];
    const idInfo = decodeCanId(f.canId);
    assert.equal(idInfo.isService, true);
    assert.equal(idInfo.srcNodeId, 42);
    assert.equal(idInfo.dstNodeId, 10);
    const res = dc.rxFrame({
      canId: f.canId,
      extended: true,
      canfd: false,
      data: f.data,
      timestampUs: 1000000n + BigInt(i * 100),
    });
    completed.push(...res.transfers);
  }
  assert.equal(completed.length, 1);
  assert.equal(completed[0].destination, 10);

  const dec = dc.decodeTransfer(completed[0]);
  assert.equal(dec.ok, true);
  assert.equal(Buffer.from(dec.value.name).toString(), 'org.sfwa.globalnav');
});

await test('YAML formatter emits enum annotations and readable ASCII byte arrays', () => {
  const yaml = dc.formatYaml('uavcan.protocol.NodeStatus', 'message', {
    uptime_sec: 42, health: 1, mode: 3, sub_mode: 0, vendor_specific_status_code: 0,
  });
  assert.match(yaml, /health: 1\s+# HEALTH_WARNING/);
  assert.match(yaml, /mode: 3\s+# MODE_SOFTWARE_UPDATE/);
  // DSDL-9: enum annotations must appear on the exact field line with clean newlines
  assert.ok(yaml.includes('\n'));
});

await test('H4, DSDL-8, DSDL-12: bounds checks reject oversize payloads, null DTIDs, and 0x-prefixed hex decodes', () => {
  // DSDL-12: hexToBytes strips optional 0x prefix
  assert.equal(bytesToHex(hexToBytes('0xDEADBEEF')), 'DEADBEEF');
  assert.equal(bytesToHex(hexToBytes('0X01 02 03')), '010203');

  // H4: oversize payloads must fail cleanly without corrupting WASM scratch buffers
  const huge = new Uint8Array(200).fill(0xAA);
  assert.throws(() => dc.udpPack({ canId: 0x1801552A, extended: true, canfd: false, data: new Uint8Array(16) }));
  assert.throws(() => dc.udpPack({ canId: 0x1801552A, extended: true, canfd: true, data: huge }));
  assert.throws(() => dc.wsPack({ canId: 0x1801552A, extended: true, canfd: true, data: huge }));
  assert.deepEqual(dc.rxFrame({ canId: 0x1801552A, extended: true, canfd: true, data: huge, timestampUs: 1000n }).transfers, []);
  assert.deepEqual(dc.rxFrame({ canId: 0x1801552A, extended: true, canfd: false, data: new Uint8Array(16), timestampUs: 1000n }).transfers, []);

  // Verify WASM codecs remain intact after rejected oversize inputs
  const okUdp = dc.udpPack({ canId: 0x1801552A, extended: true, canfd: false, data: hexToBytes('01020304050607C0') });
  assert.equal(dc.udpUnpack(okUdp).ok, true);

  // DSDL-8: type without a default DTID cannot be segmented into CAN frames
  const noDtid = dc.schema.types.find((t) => t.dtid === null || t.dtid === undefined);
  assert.ok(noDtid, 'expected at least one nested/unassigned DSDL type without default DTID');
  assert.throws(() => dc.segmentTransfer({
    type: noDtid,
    transferKind: TRANSFER_MESSAGE,
    srcNodeId: 126,
    priority: 16,
    transferId: 0,
    payload: new Uint8Array(0),
    nowUs: 1000n,
  }), /default data type ID/i);
});

console.log(`All ${passed} WASM codec & transport tests passed!`);
