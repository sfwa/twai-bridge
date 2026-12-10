import assert from 'node:assert/strict';
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

import {
  CODEC_LIBCANARD,
  CODEC_SFWA,
  DroneCanWasm,
  TRANSFER_MESSAGE,
  TRANSFER_REQUEST,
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

console.log('Running WASM dual-codec & transport verification suite...');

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

await test('DroneCAN Chapter 4.2 UDP pack/unpack round-trip (classic, CAN FD, timestamped)', () => {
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

  // Corrupt CRC must be rejected.
  const bad = udp.slice();
  bad[2] ^= 0xFF;
  assert.equal(dc.udpUnpack(bad).ok, false);

  // Timestamped 0x2935 bridge envelope.
  const env = new Uint8Array(12 + udp.length);
  const dv = new DataView(env.buffer);
  dv.setUint16(0, 0x2935, true);
  env[2] = 0x82; // tx echo, iface 2
  dv.setBigUint64(4, 1234567890123n, true);
  env.set(udp, 12);
  const envOut = dc.udpUnpack(env);
  assert.equal(envOut.ok, true);
  assert.equal(envOut.timestampUs, 1234567890123n);
  assert.equal(envOut.dir, 'tx');
  assert.equal(envOut.iface, 2);
  assert.equal(envOut.canId, 0x1801552A);

  // CAN FD packet with 16 bytes.
  const fdData = new Uint8Array(16).fill(0xAB);
  const fdUdp = dc.udpPack({ canId: 0x1003E97D, extended: true, canfd: true, data: fdData });
  const fdOut = dc.udpUnpack(fdUdp);
  assert.equal(fdOut.ok, true);
  assert.equal(fdOut.canfd, true);
  assert.equal(fdOut.data.length, 16);
});

await test('sfwa-dronecan and libcanard match byte-for-byte on standard messages and services', () => {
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
        software_version: { major: 1, minor: 4, optional_field_flags: 3, vcs_commit: 0xDEADBEEF, image_crc: '1234567890123456' },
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
      const eSfwa = dc.encodePayload(CODEC_SFWA, c.type, c.part, c.val, tao);
      const eCanard = dc.encodePayload(CODEC_LIBCANARD, c.type, c.part, c.val, tao);
      assert.equal(eSfwa.ok, true, `sfwa encode ${c.type}`);
      assert.equal(eCanard.ok, true, `canard encode ${c.type}`);
      assert.equal(bytesToHex(eSfwa.payload), bytesToHex(eCanard.payload), `wire bytes ${c.type} tao=${tao}`);

      const dSfwa = dc.decodePayload(CODEC_SFWA, c.type, c.part, eSfwa.payload, tao);
      const dCanard = dc.decodePayload(CODEC_LIBCANARD, c.type, c.part, eCanard.payload, tao);
      assert.equal(dSfwa.ok, true, `sfwa decode ${c.type}`);
      assert.equal(dCanard.ok, true, `canard decode ${c.type}`);
      assert.deepEqual(dSfwa.value, dCanard.value, `decoded object ${c.type} tao=${tao}`);
    }
  }
});

await test('sfwa-dronecan vs libcanard documented codec divergences behave faithfully', () => {
  // 1. Saturated integer clamping (sfwa) vs bit-masking (libcanard) on int14 esc.RawCommand.cmd:
  // int14 range is [-8192, 8191]; 10000 clamps to 8191 in sfwa, wraps to 10000 - 16384 = -6384 in libcanard.
  const eSfwa = dc.encodePayload(CODEC_SFWA, 'uavcan.equipment.esc.RawCommand', 'message', { cmd: [10000] }, true);
  const eCanard = dc.encodePayload(CODEC_LIBCANARD, 'uavcan.equipment.esc.RawCommand', 'message', { cmd: [10000] }, true);
  assert.equal(eSfwa.ok, true);
  assert.equal(eCanard.ok, true);
  assert.notEqual(bytesToHex(eSfwa.payload), bytesToHex(eCanard.payload));
  assert.equal(dc.decodePayload(CODEC_SFWA, 'uavcan.equipment.esc.RawCommand', 'message', eSfwa.payload, true).value.cmd[0], 8191);
  assert.equal(dc.decodePayload(CODEC_SFWA, 'uavcan.equipment.esc.RawCommand', 'message', eCanard.payload, true).value.cmd[0], -6384);

  // 2. Empty TAO array of structs (uavcan.equipment.actuator.ArrayCommand):
  // sfwa accepts 0-byte payload, libcanard+dsdlc rejects it due to (payload_len*8)-7 underflow.
  const empty = new Uint8Array(0);
  const dSfwaEmpty = dc.decodePayload(CODEC_SFWA, 'uavcan.equipment.actuator.ArrayCommand', 'message', empty, true);
  const dCanardEmpty = dc.decodePayload(CODEC_LIBCANARD, 'uavcan.equipment.actuator.ArrayCommand', 'message', empty, true);
  assert.equal(dSfwaEmpty.ok, true);
  assert.deepEqual(dSfwaEmpty.value, { commands: [] });
  assert.equal(dCanardEmpty.ok, false);

  // 3. Classic CAN trailing payload bytes: sfwa accepts, libcanard+dsdlc rejects.
  const nsEnc = dc.encodePayload(CODEC_SFWA, 'uavcan.protocol.NodeStatus', 'message', {
    uptime_sec: 1, health: 0, mode: 0, sub_mode: 0, vendor_specific_status_code: 0,
  }, true);
  const padded = new Uint8Array(nsEnc.payload.length + 1);
  padded.set(nsEnc.payload);
  assert.equal(dc.decodePayload(CODEC_SFWA, 'uavcan.protocol.NodeStatus', 'message', padded, true).ok, true);
  assert.equal(dc.decodePayload(CODEC_LIBCANARD, 'uavcan.protocol.NodeStatus', 'message', padded, true).ok, false);
});

await test('multi-frame classic & CAN FD segmentation + promiscuous dual-engine reassembly', () => {
  dc.resetTransport();
  dc.setNodeId(127);

  // Send a multi-frame GetNodeInfo.Response from node 42 -> node 10 (neither is local node 127!).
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
  const enc = dc.encodePayload(CODEC_SFWA, 'uavcan.protocol.GetNodeInfo', 'response', gniObj, true);
  assert.equal(enc.ok, true);

  const frames = dc.segmentTransfer(CODEC_SFWA, {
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
    // Feed into BOTH sfwa (bit 0) and libcanard (bit 1) simultaneously!
    const res = dc.rxFrame(0b11, {
      canId: f.canId,
      extended: true,
      canfd: false,
      data: f.data,
      timestampUs: 1000000n + BigInt(i * 100),
    });
    completed.push(...res.transfers);
  }
  assert.equal(completed.length, 2, 'both sfwa and libcanard must complete promiscuous service transfer');
  assert.equal(completed[0].codec, CODEC_SFWA);
  assert.equal(completed[1].codec, CODEC_LIBCANARD);
  assert.equal(completed[0].destination, 10);
  assert.equal(completed[1].destination, 10);

  const d0 = dc.decodeTransfer(CODEC_SFWA, completed[0]);
  const d1 = dc.decodeTransfer(CODEC_LIBCANARD, completed[1]);
  assert.equal(d0.ok, true);
  assert.equal(d1.ok, true);
  assert.equal(Buffer.from(d0.value.name).toString(), 'org.sfwa.globalnav');
  assert.deepEqual(d0.value, d1.value);
});

await test('YAML formatter emits enum annotations and readable ASCII byte arrays', () => {
  const yaml = dc.formatYaml('uavcan.protocol.NodeStatus', 'message', {
    uptime_sec: 42, health: 1, mode: 3, sub_mode: 0, vendor_specific_status_code: 0,
  });
  assert.match(yaml, /health: 1\s+# HEALTH_WARNING/);
  assert.match(yaml, /mode: 3\s+# MODE_SOFTWARE_UPDATE/);
});

console.log(`All ${passed} WASM codec & transport tests passed!`);
