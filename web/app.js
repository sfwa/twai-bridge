/* SFWA TWAI-Bridge Web GUI application controller. */

import {
  BusUtilizationTracker,
  CAN_EXT_8B_BITS,
  formatUtilPair,
  formatUtilPct,
  maxCanFramesPerSec,
} from './bus_util.js';
import {
  CaptureStore,
  DEFAULT_MAX_FRAMES,
  ReplayController,
  exportCaptureJson,
  exportCaptureNdjson,
  filterCapturedFrames,
  parseCaptureVector,
  parseNodeFilter,
} from './capture.js';
import {
  SearchCombobox,
  formatNodeIdRanges,
} from './combobox.js';
import {
  clearConfigStorage,
  loadConfigFromStorage,
  normalizeConfig,
  parseConfigJson,
  saveConfigToStorage,
  serializeConfig,
} from './config_store.js';
import { PlotterManager } from './plotter.js';
import {
  DroneCanProtocolManager,
  HEALTH_LABELS,
  MODE_LABELS,
  bytesToUtf8,
  formatUptime,
} from './protocol.js';
import {
  BridgeTransport,
  DEFAULT_BRIDGE_IP,
  TARGET_DEMO,
  TARGET_SERIAL_PICK,
  buildConnectionTargetOptions,
  defaultBridgeHost,
  describeSerialPortInfo,
  isHostedHttpsOrigin,
  parseConnectionTarget,
  recordRecentTarget,
} from './transport.js';
import {
  DroneCanWasm,
  TRANSFER_MESSAGE,
  TRANSFER_REQUEST,
  TRANSFER_RESPONSE,
  bytesToAscii,
  bytesToHex,
  decodeCanId,
  decodeTailByte,
} from './wasm_bridge.js';

const $ = (id) => document.getElementById(id);

const MAX_MONITOR_FRAMES = 2500;
const MAX_MONITOR_TRANSFERS = 1500;
const RENDER_WINDOW = 250;

const FLT_DIR_OPTIONS = [
  { value: 'all', label: 'All' },
  { value: 'rx', label: 'RX' },
  { value: 'tx', label: 'TX' },
];

const FLT_KIND_OPTIONS = [
  { value: 'all', label: 'All' },
  { value: 'message', label: 'Messages' },
  { value: 'request', label: 'Svc Requests' },
  { value: 'response', label: 'Svc Responses' },
  { value: 'anonymous', label: 'Anonymous' },
];

const BRIDGE_MODE_OPTIONS = [
  { value: 'allocator', label: 'Node ID Allocator (Server)' },
  { value: 'static', label: 'Static Node ID' },
  { value: 'dynamic', label: 'Dynamic Allocation Client' },
];

const BRIDGE_BITRATE_OPTIONS_BASE = [
  { value: '1000000', label: '1000000 (1 Mbps)' },
  { value: '500000', label: '500000 (500 kbps)' },
  { value: '250000', label: '250000 (250 kbps)' },
  { value: '125000', label: '125000 (125 kbps)' },
];

const BRIDGE_BITRATE_OPTIONS_AUTO = [
  { value: '0', label: 'Auto (autobaud)' },
  ...BRIDGE_BITRATE_OPTIONS_BASE,
];

const LOG_LEVEL_OPTIONS = [
  { value: '0', label: 'All levels' },
  { value: '1', label: 'INFO+' },
  { value: '2', label: 'WARNING+' },
  { value: '3', label: 'ERROR only' },
];

const INJ_FORMAT_OPTIONS = [
  { value: 'classic', label: 'Classic CAN (TAO on)' },
  { value: 'fd', label: 'CAN FD (TAO off)' },
];

const EXP_NODE_MATCH_OPTIONS = [
  { value: 'either', label: 'Source or Destination' },
  { value: 'src', label: 'Source Only' },
  { value: 'dst', label: 'Destination Only' },
];

const EXP_TRAFFIC_OPTIONS = [
  { value: 'all', label: 'All Traffic' },
  { value: 'message', label: 'Broadcast Messages' },
  { value: 'request', label: 'Service Requests' },
  { value: 'response', label: 'Service Responses' },
  { value: 'anonymous', label: 'Anonymous Messages' },
];

const REP_TARGET_OPTIONS = [
  { value: 'local', label: 'Local Sniffer Playback (Offline Safe)' },
  { value: 'tx', label: 'Inject onto Bridge Bus (TX)' },
];

const REP_SPEED_OPTIONS = [
  { value: '0.25', label: '0.25×' },
  { value: '0.5', label: '0.5×' },
  { value: '1', label: '1.0× (Real-time)' },
  { value: '2', label: '2.0×' },
  { value: '5', label: '5.0×' },
  { value: '0', label: 'Burst (Max speed)' },
];

const BOOL_PARAM_OPTIONS = [
  { value: 'true', label: 'true' },
  { value: 'false', label: 'false' },
];

function formatDataTypeSelection(selectedSet, allOpts = []) {
  if (!selectedSet || selectedSet.size === 0) return '';
  if (allOpts.length > 0 && selectedSet.size >= allOpts.length) return 'all';
  if (selectedSet.size === 1) return Array.from(selectedSet)[0];
  return `${selectedSet.size} types`;
}

function esc(s) {
  return String(s ?? '')
    .replace(/&/g, '&amp;')
    .replace(/</g, '&lt;')
    .replace(/>/g, '&gt;')
    .replace(/"/g, '&quot;');
}

function fmtBytes(n) {
  if (n < 1024) return `${n} B`;
  if (n < 1048576) return `${(n / 1024).toFixed(1)} KiB`;
  if (n < 1073741824) return `${(n / 1048576).toFixed(2)} MiB`;
  return `${(n / 1073741824).toFixed(2)} GiB`;
}

function fmtTimeFromUs(us) {
  const ms = Number(us / 1000n);
  const d = new Date(ms > 1e12 ? ms : Date.now());
  const hh = String(d.getHours()).padStart(2, '0');
  const mm = String(d.getMinutes()).padStart(2, '0');
  const ss = String(d.getSeconds()).padStart(2, '0');
  const rem = String(Number(us % 1000000n)).padStart(6, '0');
  return `${hh}:${mm}:${ss}.${rem}`;
}

function dtidBadgeStyle(dtid) {
  const hue = (dtid * 47) % 360;
  return `background:hsla(${hue},68%,50%,0.16);color:hsl(${hue},75%,45%);border:1px solid hsla(${hue},68%,50%,0.28)`;
}

function toast(msg, kind = 'info') {
  const bar = $('toast-bar');
  if (!bar) return;
  const el = document.createElement('div');
  el.className = `toast ${kind === 'err' ? 'err' : kind === 'ok' ? 'ok' : ''}`;
  el.textContent = msg;
  bar.appendChild(el);
  setTimeout(() => el.remove(), 4200);
}

function decodeBase64(b64) {
  const bin = atob(b64);
  const out = new Uint8Array(bin.length);
  for (let i = 0; i < bin.length; i++) out[i] = bin.charCodeAt(i);
  return out;
}

async function loadWasmAndConstants() {
  if (typeof window !== 'undefined' && window.__TWAI_WASM_B64__) {
    const wasmBytes = decodeBase64(window.__TWAI_WASM_B64__);
    const constants = window.__TWAI_CONSTANTS__ || {};
    return { wasmBytes, constants, source: 'inlined' };
  }
  const tryFetch = async (paths, asJson) => {
    for (const p of paths) {
      try {
        const resp = await fetch(p);
        if (resp.ok) return asJson ? await resp.json() : new Uint8Array(await resp.arrayBuffer());
      } catch {
        // Try next candidate path.
      }
    }
    throw new Error(`Failed to fetch ${paths.join(' or ')}`);
  };
  const wasmBytes = await tryFetch(['./twai_bridge.wasm', '../build/twai_bridge.wasm'], false);
  const constants = await tryFetch(['./dsdl_constants.json', '../build/dsdl_constants.json'], true).catch(() => ({}));
  return { wasmBytes, constants, source: 'fetch' };
}

function getFieldByPath(obj, pathStr) {
  if (!obj || !pathStr) return undefined;
  const parts = String(pathStr).split('.').filter(Boolean);
  let cur = obj;
  for (const p of parts) {
    if (cur === null || cur === undefined) return undefined;
    cur = Array.isArray(cur) ? cur[Number(p)] : cur[p];
  }
  if (typeof cur === 'boolean') return cur ? 1 : 0;
  return typeof cur === 'number' && Number.isFinite(cur) ? cur : undefined;
}

function summarizeValue(val) {
  if (!val || typeof val !== 'object') return String(val ?? '');
  const parts = [];
  for (const [k, v] of Object.entries(val)) {
    if (parts.length >= 4) break;
    if (Array.isArray(v)) {
      if (v.length && v.every((x) => typeof x === 'number' && x >= 32 && x <= 126)) {
        parts.push(`${k}=${JSON.stringify(String.fromCharCode(...v).slice(0, 24))}`);
      } else {
        parts.push(`${k}=[${v.length}]`);
      }
    } else if (v && typeof v === 'object') {
      parts.push(`${k}={…}`);
    } else if (typeof v === 'number' && !Number.isInteger(v)) {
      parts.push(`${k}=${Number(v.toPrecision(4))}`);
    } else {
      parts.push(`${k}=${v}`);
    }
  }
  return parts.join(' ');
}

function parseNodeMultiSet(raw) {
  const s = parseNodeFilter(raw);
  if (!s) return new Set();
  return new Set(Array.from(s, (n) => String(n)));
}

/* ---- Main Application ---- */

async function boot() {
  const { wasmBytes, constants } = await loadWasmAndConstants();
  const wasm = await DroneCanWasm.fromBytes(wasmBytes, constants);

  const buildMeta = (typeof window !== 'undefined' && window.__TWAI_BUILD__) || {
    version: 'v0.1.0',
    dsdl_commit: 'a63c1cb6dc49d3950797f4eb61661f8f9677c0c2',
    dsdl_short: 'a63c1cb',
  };
  const footVer = $('foot-version');
  if (footVer) {
    footVer.textContent = buildMeta.version;
    footVer.href = `https://github.com/sfwa/twai-bridge/releases/tag/${encodeURIComponent(buildMeta.version)}`;
  }
  const footDsdl = $('foot-dsdl');
  if (footDsdl) {
    footDsdl.textContent = `DSDL ${buildMeta.dsdl_short || buildMeta.dsdl_commit.slice(0, 7)}`;
    footDsdl.href = `https://github.com/sfwa/DroneCAN-DSDL/commit/${encodeURIComponent(buildMeta.dsdl_commit)}`;
  }
  const footTypes = $('foot-types');
  if (footTypes) {
    footTypes.textContent = `${wasm.schema.types.length} DSDL types`;
  }

  const state = {
    localNodeId: 126,
    connMode: 'disconnected',
    recentTargets: [],
    grantedSerialPorts: [],
    bridgeStatus: null,
    activeTab: 'monitor',
    monPaused: false,
    monPointerDown: false,
    monView: 'frames', // 'frames' | 'transfers'
    dissectorTab: 'decoded', // 'decoded' | 'encoded'
    selectedRow: null, // { kind: 'frame'|'transfer', item }
    selectedNodeId: null,
    renderedParamsNodeId: null,
    autoScrolling: false,
    rxCount: 0,
    txCount: 0,
    transferCount: 0,
    frames: [],
    transfers: [],
    fpsWindow: [],
    fpsHistory: new Array(60).fill(0),
    dirtyMonitor: false,
    dirtyNodes: false,
    dirtyParams: false,
    dirtyBridge: false,
    dirtyLogs: false,
    dirtyCapture: false,
    dirtyPlot: false,
    bridgeDirtyFields: new Set(),
    pendingBridgeApply: false,
    bridgeClock: {
      anchored: false,
      anchorBridgeUs: 0n,
      anchorPerfMs: 0,
      anchorHostUs: 0n,
    },
    stagedFw: null, // { name, bytes }
    injTypeName: 'uavcan.protocol.NodeStatus',
    injPart: 'message',
    injMode: 'form', // 'form' | 'json'
    injValue: wasm.buildDefaultValue('uavcan.protocol.NodeStatus', 'message'),
    injJobs: new Map(), // id -> { id, label, rateHz, src, dst, sent, timer }
    injNextJobId: 1,
    injDynamicCombos: [],
    paramCombos: new Map(), // param name -> SearchCombobox
    plotPaused: false,
  };

  const utf8Encoder = new TextEncoder();
  const utf8ByteLen = (s) => utf8Encoder.encode(String(s || '')).length;

  let suppressConfigSave = false;
  let configSaveTimer = null;
  let scheduleConfigSave = () => {};

  function resetBridgeClock() {
    state.bridgeClock.anchored = false;
    state.bridgeClock.anchorBridgeUs = 0n;
    state.bridgeClock.anchorPerfMs = 0;
    state.bridgeClock.anchorHostUs = 0n;
  }

  function anchorBridgeClock(rawTsUs) {
    const ts = typeof rawTsUs === 'bigint' ? rawTsUs : BigInt(Math.max(0, Math.floor(Number(rawTsUs) || 0)));
    if (ts <= 0n) return;
    if (!state.bridgeClock.anchored) {
      state.bridgeClock.anchored = true;
      state.bridgeClock.anchorBridgeUs = ts;
      state.bridgeClock.anchorPerfMs = performance.now();
      state.bridgeClock.anchorHostUs = BigInt(Date.now()) * 1000n;
    } else {
      // Re-anchor smoothly if bridge rebooted (large backward timestamp jump).
      const est = getBridgeClockUs();
      if (ts + 5000000n < est) {
        state.bridgeClock.anchorBridgeUs = ts;
        state.bridgeClock.anchorPerfMs = performance.now();
        state.bridgeClock.anchorHostUs = BigInt(Date.now()) * 1000n;
      }
    }
  }

  function getBridgeClockUs() {
    if (!state.bridgeClock.anchored) {
      return BigInt(Date.now()) * 1000n;
    }
    const elapsedUs = BigInt(Math.max(0, Math.round((performance.now() - state.bridgeClock.anchorPerfMs) * 1000)));
    return state.bridgeClock.anchorBridgeUs + elapsedUs;
  }

  function toHostDisplayUs(rawBridgeTsUs) {
    const ts = typeof rawBridgeTsUs === 'bigint' ? rawBridgeTsUs : BigInt(Math.max(0, Math.floor(Number(rawBridgeTsUs) || 0)));
    if (ts > 1000000000000000n) return ts; // Already Unix epoch microseconds (e.g. Demo Bus / dev_bridge)
    if (!state.bridgeClock.anchored) return BigInt(Date.now()) * 1000n;
    const delta = ts - state.bridgeClock.anchorBridgeUs;
    const mapped = state.bridgeClock.anchorHostUs + delta;
    return mapped >= 0n ? mapped : BigInt(Date.now()) * 1000n;
  }

  function bridgeSupportsCanFd() {
    if (state.connMode === 'demo' || state.connMode === 'offline') return true;
    return Boolean(state.bridgeStatus?.can_fd);
  }

  function getInjectorFormatOptions() {
    return bridgeSupportsCanFd()
      ? INJ_FORMAT_OPTIONS
      : INJ_FORMAT_OPTIONS.filter((o) => o.value === 'classic');
  }

  function stopAllInjectorJobs() {
    if (state.injJobs.size === 0) return;
    for (const j of state.injJobs.values()) clearInterval(j.timer);
    state.injJobs.clear();
    renderPeriodicJobs();
  }

  const savedConfig = loadConfigFromStorage();
  const capture = new CaptureStore({
    maxFrames: savedConfig?.ui?.capture?.maxFrames ?? DEFAULT_MAX_FRAMES,
  });
  const restored = await capture.restore(wasm);
  if (restored > 0) {
    toast(`Restored ${restored} captured frames from IndexedDB`, 'ok');
  }

  const busUtil = new BusUtilizationTracker();

  let transport;
  let proto;
  let connTargetCombo = null;

  const sendTransfer = ({
    type,
    transferKind,
    srcNodeId,
    dstNodeId,
    priority,
    transferId,
    canfd,
    payload,
  }) => {
    // CORE-6: never count or echo frames while disconnected.
    if (!transport || transport.mode === 'disconnected' || transport.mode === 'connecting') {
      return [];
    }
    // C5: refuse CAN FD injections onto classic-only bridges.
    if (canfd && !bridgeSupportsCanFd()) {
      throw new Error('Connected bridge only supports Classic CAN (CAN FD disabled)');
    }
    const nowUs = getBridgeClockUs();
    const txFrames = wasm.segmentTransfer({
      type,
      transferKind,
      srcNodeId,
      dstNodeId,
      priority,
      transferId,
      canfd,
      payload,
      nowUs,
    });

    const emitOne = (f) => {
      if (!transport.sendFrame(f)) return false;
      ingestFrame({
        timestampUs: f.timestampUs,
        canId: f.canId,
        extended: f.extended,
        canfd: f.canfd,
        dir: 'tx',
        iface: 0,
        data: f.data,
        udp: f.udp,
      }, { fromTx: true });
      return true;
    };

    // H9: pace large multi-frame bursts (e.g. 38-frame 256 B file.Read replies)
    // across bitrate-aware batches so the ESP32-C3 CAN TX ring never overflows.
    const isHardwareLink = transport.mode === 'connected' || transport.mode === 'serial';
    if (isHardwareLink && txFrames.length > 8) {
      const batchSize = 8;
      const bitrate = Math.max(125000, getActiveCanBitrate() || 1000000);
      const batchDelayMs = Math.max(4, Math.ceil((batchSize * 135 * 1000) / bitrate));
      const modeSnapshot = transport.mode;
      const hostSnapshot = transport.host;
      let idx = 0;
      const pumpBatch = () => {
        if (transport.mode !== modeSnapshot || transport.host !== hostSnapshot) return;
        const end = Math.min(txFrames.length, idx + batchSize);
        for (; idx < end; idx++) {
          emitOne(txFrames[idx]);
        }
        if (idx < txFrames.length) {
          setTimeout(pumpBatch, batchDelayMs);
        }
      };
      pumpBatch();
      return txFrames;
    }

    for (const f of txFrames) {
      emitOne(f);
    }
    return txFrames;
  };

  proto = new DroneCanProtocolManager(wasm, {
    sendTransfer,
    getLocalNodeId: () => state.localNodeId,
    onUpdate: (what) => {
      if (what === 'firmware') renderFirmwarePanel();
      if (what === 'nodes' || what === 'reset') {
        state.dirtyNodes = true;
      }
      if (what === 'params' || what === 'reset') {
        state.dirtyNodes = true;
        state.dirtyParams = true;
      }
      if (what === 'allocations' || what === 'reset') {
        state.dirtyBridge = true;
      }
      if (what === 'logs' || what === 'reset') {
        state.dirtyLogs = true;
      }
    },
  });

  transport = new BridgeTransport(wasm, {
    onFrame: (frame) => ingestFrame(frame, { fromTx: false }),
    onStatus: (status) => {
      state.bridgeStatus = status;
      syncBridgeStatusUI(status);
      if (state.pendingBridgeApply) {
        state.pendingBridgeApply = false;
        const br = Number(status.can_bitrate);
        toast(`Applied bridge config (${status.node_mode}, ${br === 0 ? 'auto baud' : br + ' bit/s'})`, 'ok');
      }
    },
    onControlError: (errMsg) => {
      state.pendingBridgeApply = false;
      toast(`Bridge rejected config: ${errMsg}`, 'err');
    },
    onStateChange: (info) => updateConnectionUI(info),
    onError: (msg) => toast(msg, 'err'),
  });

  const replay = new ReplayController({
    onEmitFrame: (frame, target) => {
      const nowUs = target === 'tx' ? getBridgeClockUs() : BigInt(Date.now()) * 1000n;
      const udp = frame.udp && frame.udp.length
        ? frame.udp
        : wasm.udpPack({ canId: frame.canId, extended: frame.extended, canfd: frame.canfd, data: frame.data });
      if (target === 'tx') {
        if (frame.canfd && !bridgeSupportsCanFd()) {
          toast('Skipped CAN FD replay frame on classic-only bridge', 'err');
          return;
        }
        if (!transport.sendFrame({ ...frame, timestampUs: nowUs })) {
          return;
        }
      }
      ingestFrame({
        ...frame,
        timestampUs: nowUs,
        dir: target === 'tx' ? 'tx' : frame.dir,
        udp,
      }, { fromTx: target === 'tx', fromReplay: true });
    },
    onStateChange: (rs) => renderReplayState(rs),
  });

  /* ---- Option Providers for Searchable Node & Data Type Comboboxes ---- */

  const allTypesWithId = wasm.schema.types
    .filter((t) => t.dtid !== null)
    .sort((a, b) => a.name.localeCompare(b.name));

  const dataTypeOptionsAll = allTypesWithId.map((t) => ({
    value: t.name,
    label: t.name,
    badge: `${t.kind === 'service' ? 'SVC' : 'MSG'} ${t.dtid}`,
    searchText: `${t.dtid} ${t.name} ${t.kind}`,
  }));

  const dataTypeOptionsMessages = allTypesWithId
    .filter((t) => t.kind === 'message')
    .map((t) => ({
      value: t.name,
      label: t.name,
      badge: `MSG ${t.dtid}`,
      searchText: `${t.dtid} ${t.name}`,
    }));

  function getNodeOptions({ includeWildcard = false, includeLocal = false, includeAnonymous = false } = {}) {
    const opts = [];
    const seen = new Set();
    if (includeWildcard) {
      opts.push({ value: '*', label: '*', sublabel: 'All nodes', searchText: '* all any' });
      seen.add('*');
    }
    const sortedNodes = Array.from(proto.nodes.values()).sort((a, b) => a.nodeId - b.nodeId);
    for (const n of sortedNodes) {
      const val = String(n.nodeId);
      seen.add(val);
      const badge = n.online ? (HEALTH_LABELS[n.status?.health ?? 0] || 'ONLINE') : 'OFFLINE';
      opts.push({
        value: val,
        label: `#${n.nodeId}`,
        sublabel: n.name || '(discovering…)',
        badge,
        searchText: `${n.nodeId} #${n.nodeId} ${n.name || ''}`,
      });
    }
    // Include any node IDs known from allocations table not yet in proto.nodes.
    for (const [nid] of Array.from(proto.allocations.entries()).sort((a, b) => a[0] - b[0])) {
      const val = String(nid);
      if (seen.has(val)) continue;
      seen.add(val);
      opts.push({
        value: val,
        label: `#${nid}`,
        sublabel: 'allocated node',
        badge: 'ALLOC',
        searchText: `${nid} #${nid} allocated`,
      });
    }
    if (includeLocal) {
      const lval = String(state.localNodeId);
      if (!seen.has(lval)) {
        seen.add(lval);
        opts.push({
          value: lval,
          label: `#${state.localNodeId}`,
          sublabel: 'Local GUI node',
          badge: 'LOCAL',
          searchText: `${state.localNodeId} #${state.localNodeId} local gui`,
        });
      }
    }
    if (includeAnonymous && !seen.has('0')) {
      opts.push({ value: '0', label: '#0', sublabel: 'Anonymous', badge: 'ANON', searchText: '0 #0 anonymous' });
    }
    return opts;
  }

  /* ---- Instantiate All Unified Dropdowns & Searchable Comboboxes ---- */

  const fltDirCombo = new SearchCombobox($('flt-dir-combo'), {
    selectOnly: true,
    ariaLabel: 'Filter by direction',
    initialValue: 'all',
    getOptions: () => FLT_DIR_OPTIONS,
    onChange: () => {
      renderMonitor();
      scheduleConfigSave();
    },
  });

  const fltKindCombo = new SearchCombobox($('flt-kind-combo'), {
    selectOnly: true,
    ariaLabel: 'Filter by transfer kind',
    initialValue: 'all',
    getOptions: () => FLT_KIND_OPTIONS,
    onChange: () => {
      renderMonitor();
      scheduleConfigSave();
    },
  });

  const fltNodeCombo = new SearchCombobox($('flt-node-combo'), {
    mode: 'multi',
    placeholder: 'All nodes…',
    ariaLabel: 'Filter by node ID or name',
    getOptions: () => getNodeOptions(),
    parseMultiValue: parseNodeMultiSet,
    formatMultiValue: formatNodeIdRanges,
    onChange: () => {
      renderMonitor();
      scheduleConfigSave();
    },
  });

  const fltTypeCombo = new SearchCombobox($('flt-type-combo'), {
    mode: 'multi',
    placeholder: 'All types or search…',
    ariaLabel: 'Filter by data type ID or name',
    getOptions: () => dataTypeOptionsAll,
    formatMultiValue: formatDataTypeSelection,
    onChange: () => {
      renderMonitor();
      scheduleConfigSave();
    },
  });

  let cfgBitrateCombo;
  const syncBitrateOptionsForRole = () => {
    if (!cfgBitrateCombo) return;
    if (cfgNodeModeCombo.getValue() === 'allocator' && cfgBitrateCombo.getValue() === '0') {
      cfgBitrateCombo.setValue('1000000', { silent: true });
    }
    cfgBitrateCombo.refresh();
  };

  const cfgNodeModeCombo = new SearchCombobox($('cfg-node-mode-combo'), {
    selectOnly: true,
    ariaLabel: 'Bridge DroneCAN role',
    initialValue: 'static',
    getOptions: () => BRIDGE_MODE_OPTIONS,
    onChange: () => {
      state.bridgeDirtyFields.add('node_mode');
      syncBitrateOptionsForRole();
      scheduleConfigSave();
    },
  });

  cfgBitrateCombo = new SearchCombobox($('cfg-bitrate-combo'), {
    selectOnly: true,
    ariaLabel: 'TWAI bitrate',
    initialValue: '1000000',
    getOptions: () => (cfgNodeModeCombo.getValue() === 'allocator'
      ? BRIDGE_BITRATE_OPTIONS_BASE
      : BRIDGE_BITRATE_OPTIONS_AUTO),
    onChange: () => {
      state.bridgeDirtyFields.add('can_bitrate');
      scheduleConfigSave();
    },
  });

  const logNodeCombo = new SearchCombobox($('log-node-combo'), {
    mode: 'multi',
    placeholder: 'All nodes…',
    ariaLabel: 'Filter logs by node ID or name',
    getOptions: () => getNodeOptions(),
    parseMultiValue: parseNodeMultiSet,
    formatMultiValue: formatNodeIdRanges,
    onChange: () => {
      renderLogs();
      scheduleConfigSave();
    },
  });

  const logLevelCombo = new SearchCombobox($('log-level-combo'), {
    selectOnly: true,
    ariaLabel: 'Minimum log level',
    initialValue: '0',
    getOptions: () => LOG_LEVEL_OPTIONS,
    onChange: () => {
      renderLogs();
      scheduleConfigSave();
    },
  });

  const fwTargetCombo = new SearchCombobox($('fw-target-combo'), {
    mode: 'single',
    placeholder: 'Select target node ID (1–127)…',
    ariaLabel: 'Firmware update target node ID',
    initialValue: '',
    getOptions: () => getNodeOptions(),
    onChange: () => scheduleConfigSave(),
  });

  const injTypeCombo = new SearchCombobox($('inj-type-combo'), {
    mode: 'single',
    strict: true,
    placeholder: 'Search data type by ID or name…',
    ariaLabel: 'Injector data type',
    initialValue: state.injTypeName,
    getOptions: () => dataTypeOptionsAll,
    onChange: (val) => {
      if (val && wasm.resolveType(val)) {
        selectInjectorType(val);
        scheduleConfigSave();
      }
    },
  });

  const getInjPartOptions = () => {
    const t = wasm.resolveType(state.injTypeName);
    if (!t || t.kind === 'message') {
      return [{ value: 'message', label: 'Broadcast Message' }];
    }
    return [
      { value: 'request', label: 'Service Request' },
      { value: 'response', label: 'Service Response' },
    ];
  };

  const injPartCombo = new SearchCombobox($('inj-part-combo'), {
    selectOnly: true,
    ariaLabel: 'Injector transfer kind',
    initialValue: state.injPart,
    getOptions: getInjPartOptions,
    onChange: (val) => {
      state.injPart = val;
      injDstCombo.setDisabled(state.injPart === 'message');
      state.injValue = wasm.buildDefaultValue(state.injTypeName, state.injPart);
      renderInjectorFields();
      updateInjectorPreview();
      scheduleConfigSave();
    },
  });

  const injSrcCombo = new SearchCombobox($('inj-src-combo'), {
    mode: 'single',
    placeholder: '0–127 or search…',
    ariaLabel: 'Injector source node ID',
    initialValue: '126',
    getOptions: () => getNodeOptions({ includeLocal: true, includeAnonymous: true }),
    onChange: () => {
      updateInjectorPreview();
      scheduleConfigSave();
    },
  });

  const injDstCombo = new SearchCombobox($('inj-dst-combo'), {
    mode: 'single',
    placeholder: '1–127 or search…',
    ariaLabel: 'Injector destination node ID',
    initialValue: '42',
    getOptions: () => getNodeOptions(),
    onChange: () => {
      updateInjectorPreview();
      scheduleConfigSave();
    },
  });

  const injFormatCombo = new SearchCombobox($('inj-format-combo'), {
    selectOnly: true,
    ariaLabel: 'Injector frame format',
    initialValue: 'classic',
    getOptions: () => getInjectorFormatOptions(),
    onChange: () => {
      updateInjectorPreview();
      scheduleConfigSave();
    },
  });

  const expNodeMinCombo = new SearchCombobox($('exp-node-min-combo'), {
    mode: 'single',
    placeholder: '0',
    ariaLabel: 'Minimum node ID',
    getOptions: () => getNodeOptions(),
    onChange: () => {
      renderCapturePanel();
      scheduleConfigSave();
    },
  });

  const expNodeMaxCombo = new SearchCombobox($('exp-node-max-combo'), {
    mode: 'single',
    placeholder: '127',
    ariaLabel: 'Maximum node ID',
    getOptions: () => getNodeOptions(),
    onChange: () => {
      renderCapturePanel();
      scheduleConfigSave();
    },
  });

  const expNodeListCombo = new SearchCombobox($('exp-node-list-combo'), {
    mode: 'multi',
    placeholder: 'Search or pick nodes (Shift+click range)…',
    ariaLabel: 'Specific nodes or ranges',
    getOptions: () => getNodeOptions(),
    parseMultiValue: parseNodeMultiSet,
    formatMultiValue: formatNodeIdRanges,
    onChange: () => {
      renderCapturePanel();
      scheduleConfigSave();
    },
  });

  const expNodeMatchCombo = new SearchCombobox($('exp-node-match-combo'), {
    selectOnly: true,
    ariaLabel: 'Export node match mode',
    initialValue: 'either',
    getOptions: () => EXP_NODE_MATCH_OPTIONS,
    onChange: () => {
      renderCapturePanel();
      scheduleConfigSave();
    },
  });

  const expTrafficCombo = new SearchCombobox($('exp-traffic-combo'), {
    selectOnly: true,
    ariaLabel: 'Export traffic type filter',
    initialValue: 'all',
    getOptions: () => EXP_TRAFFIC_OPTIONS,
    onChange: () => {
      renderCapturePanel();
      scheduleConfigSave();
    },
  });

  const expDtidCombo = new SearchCombobox($('exp-dtid-combo'), {
    mode: 'multi',
    placeholder: 'All types or search (Shift+click range)…',
    ariaLabel: 'Filter export by data type ID or name',
    getOptions: () => dataTypeOptionsAll,
    formatMultiValue: formatDataTypeSelection,
    onChange: () => {
      renderCapturePanel();
      scheduleConfigSave();
    },
  });

  const repTargetCombo = new SearchCombobox($('rep-target-combo'), {
    selectOnly: true,
    ariaLabel: 'Replay destination',
    initialValue: 'local',
    getOptions: () => REP_TARGET_OPTIONS,
    onChange: (val) => {
      replay.target = val;
      scheduleConfigSave();
    },
  });

  const repSpeedCombo = new SearchCombobox($('rep-speed-combo'), {
    selectOnly: true,
    ariaLabel: 'Replay playback speed',
    initialValue: '1',
    getOptions: () => REP_SPEED_OPTIONS,
    onChange: (val) => {
      replay.speed = Number(val);
      scheduleConfigSave();
    },
  });

  const plotter = new PlotterManager({
    container: $('plot-charts-container'),
    wasm,
    getNodeOptions,
    getMessageTypeOptions: () => dataTypeOptionsMessages,
    parseNodeMultiSet,
    onCountChange: (count) => {
      $('cnt-plot').textContent = String(count);
    },
    onConfigChange: () => scheduleConfigSave(),
    toast,
  });

  const nodeCombos = [
    fltNodeCombo, logNodeCombo, fwTargetCombo, injSrcCombo, injDstCombo,
    expNodeMinCombo, expNodeMaxCombo, expNodeListCombo,
  ];

  function getActiveCanBitrate() {
    const st = state.bridgeStatus;
    if (st) {
      if (Number(st.can_bitrate_active) > 0) return Number(st.can_bitrate_active);
      if (Number(st.can_bitrate) === 0) return 0; // autobaud scanning
      if (Number(st.can_bitrate) > 0) return Number(st.can_bitrate);
    }
    const cfgBr = Number(cfgBitrateCombo.getValue());
    return cfgBr > 0 ? cfgBr : 1000000;
  }

  function renderBusUtilization() {
    const bitrate = getActiveCanBitrate();
    const maxFps = maxCanFramesPerSec(bitrate);
    const summary = busUtil.getSummary();
    const wrap = $('meta-util-wrap');
    if (wrap) {
      if (bitrate > 0) {
        wrap.title =
          `Average / peak 1-second CAN bus utilization over last 1 / 2 / 5 min ` +
          `(actual frames/s ÷ max ${Math.round(maxFps)} fps @ ${Math.round(bitrate / 1000)} kbps, ` +
          `${CAN_EXT_8B_BITS} bits/frame). Observed: ${summary.totalSamples}s.`;
      } else {
        wrap.title = 'Bus utilization unavailable while TWAI autobaud is scanning for active bitrate';
      }
    }
    const entries = [
      ['meta-util-1m', '1 min', summary.m1],
      ['meta-util-2m', '2 min', summary.m2],
      ['meta-util-5m', '5 min', summary.m5],
    ];
    for (const [elId, label, w] of entries) {
      const el = $(elId);
      if (!el) continue;
      el.textContent = formatUtilPair(w);
      el.classList.toggle('util-warn', w.peakPct !== null && w.peakPct >= 60 && w.peakPct < 85);
      el.classList.toggle('util-fail', w.peakPct !== null && w.peakPct >= 85);
      if (w.sampleCount > 0) {
        el.title =
          `Last ${label} (${w.sampleCount}s observed): ` +
          `avg ${formatUtilPct(w.avgPct)} (${w.avgFps.toFixed(1)} fps), ` +
          `peak ${formatUtilPct(w.peakPct)} (${w.peakFps} fps)`;
      } else {
        el.title = bitrate > 0
          ? `Last ${label}: waiting for first completed 1-second sample`
          : `Last ${label}: waiting for active TWAI bitrate`;
      }
    }
  }

  function ingestFrame(frame, { fromTx = false, fromReplay = false } = {}) {
    const nowMs = Date.now();
    const isLocalOfflineReplay = fromReplay && !fromTx;

    // H3: Anchor bridge monotonic clock on first live RX frame so WASM
    // reassembly ticks and captures stay in one consistent time base.
    if (!fromTx && !fromReplay && frame.timestampUs) {
      anchorBridgeClock(frame.timestampUs);
    }
    const codecTsUs = (fromReplay && !fromTx)
      ? (frame.timestampUs || BigInt(nowMs) * 1000n)
      : (frame.timestampUs || getBridgeClockUs());
    const displayTsUs = isLocalOfflineReplay
      ? (frame.timestampUs || BigInt(nowMs) * 1000n)
      : toHostDisplayUs(codecTsUs);

    if (fromTx) state.txCount++;
    else state.rxCount++;
    state.fpsWindow.push(nowMs);
    if (!isLocalOfflineReplay) {
      busUtil.recordFrame(nowMs, getActiveCanBitrate());
    }

    const idInfo = decodeCanId(frame.canId);
    const typeDef = wasm.lookupByTransfer(idInfo.transferKind, idInfo.dtid);
    const tail = frame.data.length ? decodeTailByte(frame.data[frame.data.length - 1]) : null;
    const frameItem = {
      seq: state.rxCount + state.txCount,
      timestampUs: displayTsUs,
      dir: frame.dir,
      iface: frame.iface || 0,
      canId: frame.canId,
      extended: frame.extended !== false,
      canfd: Boolean(frame.canfd),
      data: frame.data,
      udp: frame.udp && frame.udp.length ? frame.udp : wasm.udpPack(frame),
      idInfo,
      typeName: typeDef ? typeDef.name : `DTID ${idInfo.dtid}`,
      tail,
      transfer: null,
      decoded: null,
    };

    if (!fromReplay) {
      capture.append(frameItem);
      state.dirtyCapture = true;
    }

    const { transfers } = wasm.rxFrame({ ...frame, timestampUs: codecTsUs });
    const chosen = transfers.length ? transfers[transfers.length - 1] : null;

    if (chosen) {
      chosen.timestampUs = displayTsUs;
      const dec = wasm.decodeTransfer(chosen);
      frameItem.transfer = chosen;
      frameItem.decoded = dec;

      const xferRecord = {
        seq: ++state.transferCount,
        dir: frame.dir,
        transfer: chosen,
        typeName: dec.type ? dec.type.name : `DTID ${chosen.dtid}`,
        decoded: dec,
        frame: frameItem,
      };
      if (!state.monPaused) {
        state.transfers.push(xferRecord);
        if (state.transfers.length > MAX_MONITOR_TRANSFERS) {
          state.transfers.splice(0, state.transfers.length - MAX_MONITOR_TRANSFERS);
        }
      }

      if (dec.ok) {
        proto.onDecodedTransfer(chosen, dec, nowMs, { localReplay: isLocalOfflineReplay });
        if (fromTx) {
          transport.notifyDemoTransfer(chosen, dec);
        }
        if (plotter.recordTransfer(chosen, dec)) {
          state.dirtyPlot = true;
        }
      }
    }

    if (!state.monPaused) {
      state.frames.push(frameItem);
      if (state.frames.length > MAX_MONITOR_FRAMES) {
        state.frames.splice(0, state.frames.length - MAX_MONITOR_FRAMES);
      }
      state.dirtyMonitor = true;
    }
  }

  /* ---- UI Helpers ---- */

  function updateConnectionUI({ mode, host, label }) {
    const prevMode = state.connMode;
    state.connMode = mode;
    const isLive = mode === 'connected' || mode === 'serial' || mode === 'demo';
    const wasLive = prevMode === 'connected' || prevMode === 'serial' || prevMode === 'demo';

    // C3 & APP-13: always stop periodic injector jobs and reset session state
    // whenever disconnecting or changing transport mode.
    if (prevMode !== mode) {
      stopAllInjectorJobs();
      if (!isLive || (wasLive && prevMode !== mode)) {
        proto.reset();
        wasm.resetTransport();
        resetBridgeClock();
        state.selectedNodeId = null;
        state.renderedParamsNodeId = null;
        state.bridgeStatus = null;
        state.bridgeDirtyFields.clear();
        state.pendingBridgeApply = false;
        state.dirtyNodes = true;
        state.dirtyParams = true;
        state.dirtyBridge = true;
        state.dirtyLogs = true;
      }
      if (injFormatCombo) {
        if (!bridgeSupportsCanFd() && injFormatCombo.getValue() === 'fd') {
          injFormatCombo.setValue('classic', { silent: true });
        }
        injFormatCombo.refresh();
        updateInjectorPreview();
      }
    }

    if (isLive && prevMode !== mode) {
      busUtil.reset({ active: true });
      renderBusUtilization();
    } else if (!isLive) {
      busUtil.setActive(false);
    }

    if (mode === 'connected' && host) {
      state.recentTargets = recordRecentTarget(state.recentTargets, {
        value: host,
        label: host,
        kind: 'ws',
      });
      if (connTargetCombo) {
        connTargetCombo.setValue(host, { silent: true });
        connTargetCombo.refresh();
      }
      scheduleConfigSave();
    } else if (mode === 'serial' && host) {
      state.recentTargets = recordRecentTarget(state.recentTargets, {
        value: host,
        label: label || host,
        kind: 'serial',
      });
      refreshGrantedSerialPorts();
      if (connTargetCombo) {
        connTargetCombo.setValue(host, { silent: true });
        connTargetCombo.refresh();
      }
      scheduleConfigSave();
    } else if (mode === 'demo' && connTargetCombo) {
      connTargetCombo.setValue(TARGET_DEMO, { silent: true });
    }

    const btn = $('btn-connect');
    if (btn) {
      if (mode === 'connecting') {
        btn.textContent = 'Connecting…';
        btn.className = 'btn btn-sm btn-connecting';
        btn.title = 'Connecting — click to cancel';
      } else if (isLive) {
        btn.textContent = 'Disconnect';
        btn.className = 'btn btn-sm btn-disconnect';
        btn.title = `Connected (${label || host || mode}) — click to disconnect`;
      } else {
        btn.textContent = 'Connect';
        btn.className = 'btn btn-primary btn-sm';
        btn.title = 'Connect to selected bridge IP/port, USB serial device, or Demo Bus';
      }
    }
    if (connTargetCombo) {
      connTargetCombo.setDisabled(mode === 'connecting' || isLive);
    }
  }

  function syncBridgeStatusUI(st) {
    if (!st) return;
    // Prevent GUI local node ID from colliding with the connected bridge's own
    // DroneCAN node ID (which otherwise skips GetNodeInfo and leaves the bridge
    // stuck at "(discovering…)" in Online Nodes).
    const bridgeNid = Number(st.node_id);
    if (Number.isInteger(bridgeNid) && bridgeNid >= 1 && bridgeNid <= 127 &&
        state.localNodeId > 0 && state.localNodeId === bridgeNid) {
      const nextGuiId = bridgeNid === 126 ? 125 : 126;
      state.localNodeId = nextGuiId;
      if ($('gui-node-id')) $('gui-node-id').value = String(nextGuiId);
      wasm.setNodeId(nextGuiId);
      scheduleConfigSave();
      toast(`GUI node ID adjusted to #${nextGuiId} to avoid colliding with bridge #${bridgeNid}`, 'info');
      const existingBridge = proto.nodes.get(bridgeNid);
      if (existingBridge && !existingBridge.name) {
        proto.requestNodeInfo(bridgeNid);
      }
    }
    if (st.udp_mcast) $('meta-udp').textContent = st.udp_mcast;
    $('meta-mode').textContent = `${st.node_mode || 'allocator'} (#${st.node_id ?? '?'})`;
    if (st.hardware) $('bridge-hw-pill').textContent = st.hardware;
    if (st.ip && $('bridge-ap-ip')) $('bridge-ap-ip').textContent = `${st.ip}:80`;
    if (st.dhcp_range && $('bridge-dhcp-pool')) $('bridge-dhcp-pool').textContent = st.dhcp_range;
    if ($('bridge-active-baud')) {
      const act = st.can_bitrate_active ?? st.can_bitrate;
      if (Number(st.can_bitrate) === 0) {
        $('bridge-active-baud').textContent = act ? `auto (${act} bit/s)` : 'auto (scanning…)';
      } else if (act) {
        $('bridge-active-baud').textContent = `${act} bit/s`;
      }
    }
    // H7: Always populate the Bridge form from the connected device's live
    // status (skipping only fields actively being edited by the user).
    const setIfClean = (key, el, val) => {
      if (!el || state.bridgeDirtyFields.has(key) || document.activeElement === el) return;
      el.value = String(val);
    };
    if (st.node_mode && !state.bridgeDirtyFields.has('node_mode')) {
      cfgNodeModeCombo.setValue(st.node_mode, { silent: true });
    }
    if (st.static_node_id !== undefined) setIfClean('static_node_id', $('cfg-static-id'), st.static_node_id);
    if (st.preferred_node_id !== undefined) setIfClean('preferred_node_id', $('cfg-pref-id'), st.preferred_node_id);
    if (st.allocator_min_id !== undefined) setIfClean('allocator_min_id', $('cfg-alloc-min'), st.allocator_min_id);
    if (st.allocator_max_id !== undefined) setIfClean('allocator_max_id', $('cfg-alloc-max'), st.allocator_max_id);
    if (st.can_bitrate !== undefined && !state.bridgeDirtyFields.has('can_bitrate')) {
      cfgBitrateCombo.setValue(String(st.can_bitrate), { silent: true });
      syncBitrateOptionsForRole();
    }
    if (typeof st.wifi_ssid === 'string') setIfClean('wifi_ssid', $('cfg-wifi-ssid'), st.wifi_ssid);
    const pwEl = $('cfg-wifi-pass');
    if (pwEl && !state.bridgeDirtyFields.has('wifi_password') && document.activeElement !== pwEl) {
      if (st.wifi_password_visible && typeof st.wifi_password === 'string') {
        pwEl.value = st.wifi_password;
        pwEl.placeholder = 'Revealed over USB Serial (8–63 B)';
      } else {
        pwEl.value = '';
        pwEl.placeholder = st.wifi_password_set === false
          ? 'Open AP (type 8–63 B to enable WPA2)'
          : 'Password set (hidden over Wi-Fi; connect via USB to view)';
      }
    }
    // C5: update injector frame format options based on connected bridge `can_fd`.
    if (injFormatCombo) {
      if (!bridgeSupportsCanFd() && injFormatCombo.getValue() === 'fd') {
        injFormatCombo.setValue('classic', { silent: true });
      }
      injFormatCombo.refresh();
      updateInjectorPreview();
    }
    if (Array.isArray(st.allocations)) {
      for (const a of st.allocations) {
        if (a.node_id && a.unique_id) proto.allocations.set(Number(a.node_id), String(a.unique_id));
      }
      state.dirtyBridge = true;
    }
    renderBusUtilization();
  }

  /* ---- Tab 1: Bus Monitor & Dissector ---- */

  function getMonitorFilters() {
    return {
      dir: fltDirCombo.getValue() || 'all',
      kind: fltKindCombo.getValue() || 'all',
      nodeSet: parseNodeFilter(fltNodeCombo.getValue()),
      dtidSet: fltTypeCombo.getSelectedSet(),
      dtidAll: fltTypeCombo.isAllSelected(),
      query: fltTypeCombo.getValue().trim().toLowerCase(),
    };
  }

  function matchesMonitorFilter(item, flt, isTransfer) {
    if (flt.dir !== 'all' && item.dir !== flt.dir) return false;
    const kind = isTransfer ? item.transfer.transferKind : item.idInfo.transferKind;
    const isAnon = isTransfer ? item.transfer.source === 0 : item.idInfo.isAnonymous;
    const src = isTransfer ? item.transfer.source : item.idInfo.srcNodeId;
    const dst = isTransfer ? item.transfer.destination : item.idInfo.dstNodeId;
    const dtid = isTransfer ? item.transfer.dtid : item.idInfo.dtid;

    if (flt.kind === 'message' && (kind !== TRANSFER_MESSAGE || isAnon)) return false;
    if (flt.kind === 'request' && kind !== TRANSFER_REQUEST) return false;
    if (flt.kind === 'response' && kind !== TRANSFER_RESPONSE) return false;
    if (flt.kind === 'anonymous' && !isAnon) return false;

    if (flt.nodeSet && !flt.nodeSet.has(src) && !(dst && flt.nodeSet.has(dst))) return false;
    if (flt.dtidSet && flt.dtidSet.size > 0 && !flt.dtidAll) {
      if (!flt.dtidSet.has(item.typeName)) return false;
    } else if (flt.query && flt.query !== 'all' && flt.query !== '*' && !flt.dtidAll) {
      const hay = `${dtid} ${item.typeName.toLowerCase()} ${src} ${dst}`;
      if (!hay.includes(flt.query)) return false;
    }
    return true;
  }

  function scrollMonitorToBottom() {
    const wrap = $('mon-table-wrap');
    if (!wrap) return;
    state.autoScrolling = true;
    wrap.scrollTop = wrap.scrollHeight;
    requestAnimationFrame(() => {
      state.autoScrolling = false;
    });
  }

  function renderMonitor() {
    if (state.monPointerDown) return;
    const flt = getMonitorFilters();
    const thead = $('mon-thead');
    const tbody = $('mon-tbody');
    const wrap = $('mon-table-wrap');

    // Clear selected packet from dissector if it no longer matches the current filter or view.
    if (state.selectedRow) {
      const wantKind = state.monView === 'frames' ? 'frame' : 'transfer';
      const isXfer = state.selectedRow.kind === 'transfer';
      const stillMatches = state.selectedRow.kind === wantKind &&
        matchesMonitorFilter(state.selectedRow.item, flt, isXfer);
      if (!stillMatches) {
        state.selectedRow = null;
        renderDissector();
      }
    }

    if (state.monView === 'frames') {
      thead.innerHTML = '<tr><th>Dir</th><th>Time</th><th>CAN ID</th><th>Fmt</th><th>Data Hex</th><th>ASCII</th><th>Src</th><th>Dst</th><th>Data Type</th></tr>';
      const filtered = state.frames.filter((f) => matchesMonitorFilter(f, flt, false));
      const slice = filtered.slice(-RENDER_WINDOW);
      $('cnt-monitor').textContent = String(state.frames.length);

      const rows = slice.map((f) => {
        const sel = state.selectedRow && state.selectedRow.kind === 'frame' && state.selectedRow.item === f ? ' selected' : '';
        const dirPill = f.dir === 'tx' ? '<span class="pill pill-accent">TX</span>' : '<span class="pill pill-info">RX</span>';
        const kindTag = f.idInfo.transferKind === TRANSFER_REQUEST ? ' [Req]'
          : (f.idInfo.transferKind === TRANSFER_RESPONSE ? ' [Resp]' : '');
        const dstStr = f.idInfo.isService ? String(f.idInfo.dstNodeId) : '—';
        return `<tr class="${sel}" data-seq="${f.seq}">` +
          `<td>${dirPill}</td>` +
          `<td class="mono">${fmtTimeFromUs(f.timestampUs)}</td>` +
          `<td class="mono">${f.canId.toString(16).toUpperCase().padStart(8, '0')}</td>` +
          `<td><span class="pill ${f.canfd ? 'pill-accent' : 'pill-skip'}">${f.canfd ? 'FD' : 'CAN'}</span></td>` +
          `<td class="hex-cell">${bytesToHex(f.data, ' ')}</td>` +
          `<td class="mono muted">${esc(bytesToAscii(f.data))}</td>` +
          `<td class="mono">${f.idInfo.srcNodeId}</td>` +
          `<td class="mono">${dstStr}</td>` +
          `<td><span class="dt-badge" style="${dtidBadgeStyle(f.idInfo.dtid)}">${esc(f.typeName)}${kindTag}</span></td>` +
          '</tr>';
      }).join('');
      tbody.innerHTML = rows || '<tr><td colspan="9" class="muted" style="text-align:center;padding:20px">No CAN frames yet. Select a bridge IP, USB Serial device, or Demo Bus above and click <strong>Connect</strong>.</td></tr>';
    } else {
      thead.innerHTML = '<tr><th>Dir</th><th>Time</th><th>Kind</th><th>Pri</th><th>Src→Dst</th><th>TID</th><th>Len</th><th>Data Type</th><th>Decoded Summary</th></tr>';
      const filtered = state.transfers.filter((x) => matchesMonitorFilter(x, flt, true));
      const slice = filtered.slice(-RENDER_WINDOW);
      $('cnt-monitor').textContent = String(state.transfers.length);

      const rows = slice.map((x) => {
        const sel = state.selectedRow && state.selectedRow.kind === 'transfer' && state.selectedRow.item === x ? ' selected' : '';
        const dirPill = x.dir === 'tx' ? '<span class="pill pill-accent">TX</span>' : '<span class="pill pill-info">RX</span>';
        const kLbl = x.transfer.transferKind === TRANSFER_MESSAGE ? 'MSG' : (x.transfer.transferKind === TRANSFER_REQUEST ? 'REQ' : 'RESP');
        const dstStr = x.transfer.transferKind === TRANSFER_MESSAGE ? 'All' : String(x.transfer.destination);
        const summary = x.decoded.ok ? summarizeValue(x.decoded.value) : `(${x.decoded.error})`;
        return `<tr class="${sel}" data-xseq="${x.seq}">` +
          `<td>${dirPill}</td>` +
          `<td class="mono">${fmtTimeFromUs(x.transfer.timestampUs)}</td>` +
          `<td class="mono">${kLbl}</td>` +
          `<td class="mono">${x.transfer.priority}</td>` +
          `<td class="mono">${x.transfer.source}→${dstStr}</td>` +
          `<td class="mono">${x.transfer.transferId}</td>` +
          `<td class="mono">${x.transfer.payload.length} B</td>` +
          `<td><span class="dt-badge" style="${dtidBadgeStyle(x.transfer.dtid)}">${esc(x.typeName)}</span></td>` +
          `<td class="mono muted" style="max-width:340px;overflow:hidden;text-overflow:ellipsis">${esc(summary)}</td>` +
          '</tr>';
      }).join('');
      tbody.innerHTML = rows || '<tr><td colspan="9" class="muted" style="text-align:center;padding:20px">No reassembled transfers yet.</td></tr>';
    }

    if ($('chk-autoscroll').checked && !state.monPaused) {
      scrollMonitorToBottom();
    }
  }

  function renderDissector() {
    const metaEl = $('dissector-meta');
    const bodyEl = $('dissector-body');
    const flt = getMonitorFilters();
    if (
      !state.selectedRow ||
      !matchesMonitorFilter(state.selectedRow.item, flt, state.selectedRow.kind === 'transfer')
    ) {
      metaEl.textContent = 'Select any CAN frame or DroneCAN transfer to inspect its encoded wire bytes and decoded DSDL fields.';
      bodyEl.innerHTML = '';
      return;
    }
    const isFrame = state.selectedRow.kind === 'frame';
    const item = state.selectedRow.item;
    const frame = isFrame ? item : item.frame;
    const transfer = isFrame ? item.transfer : item.transfer;

    const idInfo = frame.idInfo;
    const kindName = idInfo.transferKind === TRANSFER_MESSAGE ? 'Message'
      : (idInfo.transferKind === TRANSFER_REQUEST ? 'Service Request' : 'Service Response');
    metaEl.innerHTML =
      `<strong>${esc(item.typeName)}</strong> · ${kindName} · DTID <code>${idInfo.dtid}</code> · ` +
      `Src <code>${idInfo.srcNodeId}</code>` + (idInfo.isService ? ` → Dst <code>${idInfo.dstNodeId}</code>` : '') +
      ` · Pri <code>${idInfo.priority}</code>`;

    if (state.dissectorTab === 'encoded') {
      const udp = frame.udp || wasm.udpPack(frame);
      const udpDv = new DataView(udp.buffer, udp.byteOffset, udp.byteLength);
      const magic = udp.length >= 2 ? '0x' + udpDv.getUint16(0, true).toString(16).toUpperCase().padStart(4, '0') : '—';
      const crc = udp.length >= 4 ? '0x' + udpDv.getUint16(2, true).toString(16).toUpperCase().padStart(4, '0') : '—';
      const flags = udp.length >= 6 ? '0x' + udpDv.getUint16(4, true).toString(16).toUpperCase().padStart(4, '0') : '—';
      const tail = frame.tail;
      const tailStr = tail
        ? `0x${frame.data[frame.data.length - 1].toString(16).toUpperCase().padStart(2, '0')} (SOT=${tail.sot ? 1 : 0} EOT=${tail.eot ? 1 : 0} TOG=${tail.toggle ? 1 : 0} TID=${tail.tid})`
        : '—';
      bodyEl.innerHTML =
        `<ul class="kv-list mb-8">` +
        `<li><span class="k">CAN ID (29-bit)</span><span class="v">0x${frame.canId.toString(16).toUpperCase().padStart(8, '0')} (${frame.canfd ? 'CAN FD' : 'Classic CAN'})</span></li>` +
        `<li><span class="k">Tail Byte</span><span class="v">${tailStr}</span></li>` +
        `<li><span class="k">UDP Header (Ch. 4.2)</span><span class="v">MAGIC=${magic} CRC16=${crc} FLAGS=${flags}</span></li>` +
        `<li><span class="k">Frame Payload (${frame.data.length} B)</span><span class="v">${bytesToHex(frame.data, ' ')}</span></li>` +
        (transfer ? `<li><span class="k">Reassembled Payload (${transfer.payload.length} B)</span><span class="v">${bytesToHex(transfer.payload, ' ').slice(0, 120)}${transfer.payload.length > 40 ? '…' : ''}</span></li>` : '') +
        `</ul>` +
        `<div class="muted" style="font-size:11.5px;margin-bottom:4px">DroneCAN UDP Wire Datagram (${udp.length} B):</div>` +
        `<pre class="code-box">${bytesToHex(udp, ' ')}\nASCII: ${esc(bytesToAscii(udp))}</pre>` +
        (transfer ? `<div class="muted mt-8" style="font-size:11.5px;margin-bottom:4px">Transfer Payload Hex (${transfer.payload.length} B):</div><pre class="code-box">${bytesToHex(transfer.payload, ' ')}</pre>` : '');
      return;
    }

    if (!transfer) {
      bodyEl.innerHTML = `<pre class="code-box">Multi-frame transfer fragment (${frame.tail ? `SOT=${frame.tail.sot ? 1 : 0} EOT=${frame.tail.eot ? 1 : 0} TOG=${frame.tail.toggle ? 1 : 0} TID=${frame.tail.tid}` : ''}).\nSelect the final frame (EOT=1) or switch to Transfers view to inspect the decoded payload.</pre>`;
      return;
    }

    const activeDec = wasm.decodeTransfer(transfer);
    if (!activeDec.ok) {
      bodyEl.innerHTML = `<div class="pill pill-fail mb-8">Decode Error: ${esc(activeDec.error)}</div>` +
        `<pre class="code-box">Payload (${transfer.payload.length} B): ${bytesToHex(transfer.payload, ' ')}</pre>`;
    } else {
      const yaml = wasm.formatYaml(activeDec.type, activeDec.part, activeDec.value);
      bodyEl.innerHTML = `<pre class="code-box">${esc(yaml)}</pre>` +
        `<div class="muted mt-8" style="font-size:11.5px">Decoded ${activeDec.bytesUsed} / ${transfer.payload.length} B (${activeDec.bits} bits) · Sig <code>0x${activeDec.type.signature.toString(16).toUpperCase().padStart(16, '0')}</code> · TAO=${transfer.canfd ? 'off (FD)' : 'on (classic)'}</div>`;
    }
  }

  /* ---- Tab 2: Nodes & Hidden-Until-Selected Inspector ---- */

  function renderNodeParams(node) {
    for (const c of state.paramCombos.values()) c.destroy();
    state.paramCombos.clear();
    state.renderedParamsNodeId = node ? node.nodeId : null;
    if (!node) {
      $('params-tbody').innerHTML = '';
      return;
    }
    const truncRow = node.paramsTruncated
      ? '<tr><td colspan="8" class="muted" style="text-align:center;padding:8px">Parameter fetch stopped at index 511 (node may have additional parameters).</td></tr>'
      : '';
    $('params-tbody').innerHTML = (node.params.map((p) => {
      const inputHtml = p.type === 'boolean'
        ? `<div style="width:92px" data-param-bool-slot="${esc(p.name)}" data-param-bool-val="${p.value ? 'true' : 'false'}"></div>`
        : `<input type="${p.type === 'string' ? 'text' : 'text'}" class="mono" style="width:120px" data-param-in="${esc(p.name)}" value="${esc(p.value)}">`;
      return `<tr>` +
        `<td class="mono">${p.index}</td>` +
        `<td class="mono"><strong>${esc(p.name)}</strong></td>` +
        `<td class="mono muted">${esc(p.type)}</td>` +
        `<td>${inputHtml}</td>` +
        `<td class="mono muted">${esc(p.defaultValue ?? '—')}</td>` +
        `<td class="mono muted">${esc(p.minValue ?? '—')}</td>` +
        `<td class="mono muted">${esc(p.maxValue ?? '—')}</td>` +
        `<td><button class="btn btn-sm" data-param-send="${esc(p.name)}" data-param-type="${esc(p.type)}">Send</button></td>` +
        '</tr>';
    }).join('') + truncRow) || `<tr><td colspan="8" class="muted" style="text-align:center;padding:12px">${node.paramsLoading ? 'Fetching parameters…' : 'Click Fetch All to query parameters.'}</td></tr>`;

    $('params-tbody').querySelectorAll('[data-param-bool-slot]').forEach((slot) => {
      const pName = slot.dataset.paramBoolSlot;
      const pVal = slot.dataset.paramBoolVal === 'true' ? 'true' : 'false';
      const combo = new SearchCombobox(slot, {
        selectOnly: true,
        ariaLabel: `Parameter ${pName}`,
        initialValue: pVal,
        getOptions: () => BOOL_PARAM_OPTIONS,
      });
      state.paramCombos.set(pName, combo);
    });
  }

  function renderNodes({ forceParams = false } = {}) {
    const entries = Array.from(proto.nodes.values()).sort((a, b) => a.nodeId - b.nodeId);
    $('cnt-nodes').textContent = String(entries.filter((n) => n.online).length);

    $('nodes-tbody').innerHTML = entries.map((n) => {
      const sel = state.selectedNodeId === n.nodeId ? ' selected' : '';
      const modeIdx = n.online ? (n.status?.mode ?? 7) : 7;
      const modeLbl = MODE_LABELS[modeIdx] || `MODE_${modeIdx}`;
      const modeCls = modeIdx === 0 ? 'pill-pass' : (modeIdx === 3 ? 'pill-accent' : (modeIdx === 7 ? 'pill-skip' : 'pill-warn'));
      const healthIdx = n.status?.health ?? 0;
      const healthLbl = HEALTH_LABELS[healthIdx] || String(healthIdx);
      const healthCls = healthIdx === 0 ? 'pill-pass' : (healthIdx === 1 ? 'pill-warn' : 'pill-fail');
      const vssc = n.status?.vendor_specific_status_code ?? 0;
      return `<tr class="${sel}" data-nid="${n.nodeId}">` +
        `<td class="mono"><strong>${n.nodeId}</strong></td>` +
        `<td class="mono">${esc(n.name || '(discovering…)')}</td>` +
        `<td><span class="pill ${modeCls}">${modeLbl}</span></td>` +
        `<td><span class="pill ${healthCls}">${healthLbl}</span></td>` +
        `<td class="mono">${n.status ? formatUptime(n.status.uptime_sec) : '—'}</td>` +
        `<td class="mono">${vssc} (0x${vssc.toString(16).toUpperCase().padStart(4, '0')})</td>` +
        `<td><button class="btn btn-sm" data-act="fw" data-nid="${n.nodeId}">FW</button> <button class="btn btn-sm btn-danger" data-act="rst" data-nid="${n.nodeId}">Restart</button></td>` +
        '</tr>';
    }).join('') || '<tr><td colspan="7" class="muted" style="text-align:center;padding:18px">No nodes heard yet.</td></tr>';

    const node = state.selectedNodeId !== null ? proto.nodes.get(state.selectedNodeId) : null;
    const inspCard = $('node-inspector-card');

    if (!node) {
      inspCard.style.display = 'none';
      if (state.renderedParamsNodeId !== null) renderNodeParams(null);
    } else {
      inspCard.style.display = 'block';
      $('insp-title').textContent = `Node #${node.nodeId}${node.name ? ' · ' + node.name : ''}`;
      const sw = node.info?.software_version;
      const hw = node.info?.hardware_version;
      const vssc = node.status?.vendor_specific_status_code ?? 0;
      $('insp-info').innerHTML =
        `<ul class="kv-list">` +
        `<li><span class="k">Node Name</span><span class="v">${esc(node.name || '(pending GetNodeInfo)')}</span></li>` +
        `<li><span class="k">Mode / Health / Uptime</span><span class="v">${MODE_LABELS[node.status?.mode ?? 0]} · ${HEALTH_LABELS[node.status?.health ?? 0]} · ${formatUptime(node.status?.uptime_sec ?? 0)}</span></li>` +
        `<li><span class="k">Vendor-Specific Status Code</span><span class="v">${vssc} · 0x${vssc.toString(16).toUpperCase().padStart(4, '0')}</span></li>` +
        `<li><span class="k">Software Version / Commit</span><span class="v">${sw ? `${sw.major}.${sw.minor} · 0x${Number(sw.vcs_commit).toString(16).padStart(8, '0')}` : '—'}</span></li>` +
        `<li><span class="k">Image CRC-64</span><span class="v">${sw ? '0x' + BigInt(sw.image_crc || 0).toString(16).padStart(16, '0') : '—'}</span></li>` +
        `<li><span class="k">Hardware Version</span><span class="v">${hw ? `${hw.major}.${hw.minor}` : '—'}</span></li>` +
        `<li><span class="k">Hardware Unique ID</span><span class="v">${esc(node.uniqueIdHex || '—')}</span></li>` +
        `</ul>`;

      // APP-12: Only rebuild parameter rows when the selected node changes or
      // parameters actually reload — never clobber in-progress edits on 1 Hz NodeStatus!
      if (forceParams || state.renderedParamsNodeId !== node.nodeId) {
        renderNodeParams(node);
      }
    }

    for (const c of nodeCombos) c.refresh();
    plotter.refreshNodeCombos();
  }

  /* ---- Tab 3: Bridge ---- */

  function renderBridge() {
    const allocRows = Array.from(proto.allocations.entries()).sort((a, b) => a[0] - b[0]);
    $('alloc-tbody').innerHTML = allocRows.map(([nid, uid]) =>
      `<tr><td class="mono"><strong>${nid}</strong></td><td class="mono">${esc(uid.match(/.{1,2}/g)?.join(' ') || uid)}</td></tr>`
    ).join('') || '<tr><td colspan="2" class="muted" style="text-align:center;padding:14px">No UID bindings observed yet.</td></tr>';
  }

  /* ---- Tab 4: Log Messages ---- */

  function renderLogs() {
    $('cnt-logs').textContent = String(proto.logs.length);
    const minLvl = Number(logLevelCombo.getValue()) || 0;
    const nodeSet = parseNodeFilter(logNodeCombo.getValue());
    const q = $('log-text-filter').value.trim().toLowerCase();
    const logs = proto.logs.filter((l) => {
      if (l.level < minLvl) return false;
      if (nodeSet && !nodeSet.has(l.nodeId)) return false;
      if (q && !`${l.source} ${l.text}`.toLowerCase().includes(q)) return false;
      return true;
    }).slice(-200).reverse();

    $('logs-tbody').innerHTML = logs.map((l) => {
      const cls = l.level >= 3 ? 'pill-fail' : (l.level === 2 ? 'pill-warn' : (l.level === 1 ? 'pill-info' : 'pill-skip'));
      const t = new Date(l.tsMs).toLocaleTimeString('en-GB', { hour12: false });
      return `<tr><td class="mono">${t}</td><td class="mono">${l.nodeId}</td><td><span class="pill ${cls}">${l.levelName}</span></td><td class="mono">${esc(l.source)}</td><td style="white-space:normal">${esc(l.text)}</td></tr>`;
    }).join('') || '<tr><td colspan="5" class="muted" style="text-align:center;padding:16px">No LogMessage traffic received.</td></tr>';
  }

  /* ---- Tab 5: Firmware Update ---- */

  function renderFirmwarePanel() {
    const fw = proto.fw;
    const pill = $('fw-state-pill');
    const map = { idle: 'pill-skip', requesting: 'pill-warn', updating: 'pill-accent', done: 'pill-pass', failed: 'pill-fail' };
    pill.textContent = fw.state;
    pill.className = `pill ${map[fw.state] || 'pill-info'}`;

    const total = fw.bytes ? fw.bytes.length : (state.stagedFw ? state.stagedFw.bytes.length : 0);
    const pct = total > 0 ? Math.min(100, (fw.readOffset * 100) / total) : 0;
    $('fw-progress-fill').style.width = `${pct.toFixed(1)}%`;
    $('fw-pct-text').textContent = `${pct.toFixed(1)}%`;
    $('fw-status-text').textContent = fw.message || 'Ready';
    $('fw-srv-nid').textContent = String(state.localNodeId);
    $('fw-hits').textContent = `${fw.getInfoHits} / ${fw.chunksServed}`;
    $('fw-bytes').textContent = `${fmtBytes(fw.readOffset)} / ${fmtBytes(total)}`;
    $('fw-log').textContent = fw.log.length ? fw.log.join('\n') : 'Select a target node and firmware binary to begin.';
    $('btn-fw-start').disabled = fw.active || !state.stagedFw;
    $('btn-fw-abort').disabled = !fw.active;
  }

  function stageFirmwareFile(name, bytes) {
    state.stagedFw = { name, bytes: bytes instanceof Uint8Array ? bytes : new Uint8Array(bytes) };
    const crc = wasm.crc16(state.stagedFw.bytes.subarray(0, Math.min(state.stagedFw.bytes.length, 4096)));
    $('fw-file-meta').textContent = `${name} · ${fmtBytes(state.stagedFw.bytes.length)} (${state.stagedFw.bytes.length} B) · CRC16-head 0x${crc.toString(16).toUpperCase().padStart(4, '0')}`;
    renderFirmwarePanel();
  }

  /* ---- Tab 6: Traffic Injector ---- */

  const INJECTOR_PRESETS = [
    { label: 'NodeStatus', type: 'uavcan.protocol.NodeStatus', part: 'message', val: { uptime_sec: 100, health: 0, mode: 0, sub_mode: 0, vendor_specific_status_code: 0 } },
    { label: 'ESC Raw', type: 'uavcan.equipment.esc.RawCommand', part: 'message', val: { cmd: [2000, 2000, 2000, 2000] } },
    { label: 'Actuator', type: 'uavcan.equipment.actuator.ArrayCommand', part: 'message', val: { commands: [{ actuator_id: 0, command_type: 0, command_value: 0.25 }] } },
    { label: 'Lights', type: 'uavcan.equipment.indication.LightsCommand', part: 'message', val: { commands: [{ light_id: 0, color: { red: 31, green: 32, blue: 0 } }] } },
    { label: 'KeyValue', type: 'uavcan.protocol.debug.KeyValue', part: 'message', val: { value: 3.14159, key: Array.from(new TextEncoder().encode('test_signal')) } },
    { label: 'RestartNode', type: 'uavcan.protocol.RestartNode', part: 'request', val: { magic_number: '0xACCE551B1E' } },
  ];

  function initInjectorPresets() {
    $('inj-presets').innerHTML = INJECTOR_PRESETS.map((p, i) =>
      `<button class="btn btn-sm" data-preset="${i}">${esc(p.label)}</button>`
    ).join('');
    $('inj-presets').addEventListener('click', (ev) => {
      const btn = ev.target.closest('button[data-preset]');
      if (!btn) return;
      const p = INJECTOR_PRESETS[Number(btn.dataset.preset)];
      selectInjectorType(p.type, p.part, structuredClone(p.val));
      scheduleConfigSave();
    });
  }

  function selectInjectorType(typeName, partOverride = null, valOverride = null) {
    const t = wasm.resolveType(typeName);
    if (!t) return;
    state.injTypeName = t.name;
    if (injTypeCombo.getValue() !== t.name) {
      injTypeCombo.setValue(t.name, { silent: true });
    }

    if (t.kind === 'message') {
      state.injPart = 'message';
    } else {
      state.injPart = partOverride === 'response' ? 'response' : 'request';
    }
    injPartCombo.setValue(state.injPart, { silent: true });
    injPartCombo.refresh();
    injDstCombo.setDisabled(state.injPart === 'message');
    state.injValue = valOverride !== null ? valOverride : wasm.buildDefaultValue(t, state.injPart);
    renderInjectorFields();
    updateInjectorPreview();
  }

  function getValueAtPath(root, path) {
    let cur = root;
    for (const seg of path) cur = cur[seg];
    return cur;
  }

  function setValueAtPath(root, path, val) {
    let cur = root;
    for (let i = 0; i < path.length - 1; i++) cur = cur[path[i]];
    cur[path[path.length - 1]] = val;
  }

  function renderInjectorFields() {
    for (const c of state.injDynamicCombos) c.destroy();
    state.injDynamicCombos = [];
    $('inj-json-editor').value = JSON.stringify(state.injValue, null, 2);
    const container = $('inj-form-container');
    container.innerHTML = '';
    const typeDef = wasm.resolveType(state.injTypeName);
    if (!typeDef) return;

    const buildScalarControl = (tDef, partKey, field, path, curVal) => {
      if (field.code === 'bool') {
        const cb = document.createElement('input');
        cb.type = 'checkbox';
        cb.checked = Boolean(curVal);
        cb.addEventListener('change', () => {
          setValueAtPath(state.injValue, path, cb.checked);
          syncJsonAndPreview();
          scheduleConfigSave();
        });
        return cb;
      }
      const ctable = tDef.constants?.[partKey];
      const prefix = field.name ? field.name.toUpperCase() + '_' : '';
      const enumEntries = ctable && prefix
        ? Object.entries(ctable).filter(([k]) => k.startsWith(prefix))
        : [];
      if (enumEntries.length > 0 && field.code !== 'float') {
        const enumOpts = enumEntries.map(([k, v]) => ({
          value: String(v),
          label: `${v} · ${k}`,
          searchText: `${v} ${k}`,
        }));
        const slot = document.createElement('div');
        const combo = new SearchCombobox(slot, {
          mode: 'single',
          strict: false,
          displayLabel: true,
          placeholder: 'Select enum or enter integer…',
          ariaLabel: `${field.name} enum value`,
          initialValue: String(curVal ?? 0),
          getOptions: () => enumOpts,
          onChange: (raw) => {
            const trimmed = String(raw ?? '').trim();
            let parsed;
            if (/^-?\d+$/.test(trimmed)) parsed = Number(trimmed);
            else if (field.bits > 53 || /^0x[0-9a-f]+$/i.test(trimmed)) parsed = trimmed;
            else parsed = Number(trimmed) || 0;
            setValueAtPath(state.injValue, path, parsed);
            syncJsonAndPreview();
            scheduleConfigSave();
          },
        });
        state.injDynamicCombos.push(combo);
        return slot;
      }

      const inp = document.createElement('input');
      inp.type = field.bits > 53 ? 'text' : 'number';
      inp.className = 'mono';
      if (field.code === 'float') inp.step = 'any';
      inp.value = curVal === undefined || curVal === null ? '0' : String(curVal);
      inp.addEventListener('input', () => {
        const raw = inp.value.trim();
        let parsed;
        if (field.code === 'float') parsed = Number(raw);
        else if (field.bits > 53 || raw.startsWith('0x') || raw.startsWith('0X')) parsed = raw;
        else parsed = Number(raw);
        setValueAtPath(state.injValue, path, parsed);
        syncJsonAndPreview();
        scheduleConfigSave();
      });
      return inp;
    };

    const renderPart = (parentEl, tDef, partName, path) => {
      const isResp = partName === 'response';
      const fields = isResp ? tDef.respFields : tDef.reqFields;
      const isUnion = isResp ? tDef.respUnion : tDef.reqUnion;
      const partKey = tDef.kind === 'message' ? 'message' : (isResp ? 'response' : 'request');
      const obj = getValueAtPath(state.injValue, path);

      if (isUnion) {
        const activeName = fields.find((f) => f.name && Object.prototype.hasOwnProperty.call(obj, f.name))?.name || fields[0]?.name;
        const row = document.createElement('div');
        row.className = 'dsdl-row';
        row.innerHTML = `<div class="dsdl-row-label"><strong>union tag</strong><span class="dsdl-row-type">select active member</span></div>`;
        const slot = document.createElement('div');
        const unionOpts = fields.filter((f) => f.name).map((f) => ({ value: f.name, label: f.name }));
        const unionCombo = new SearchCombobox(slot, {
          selectOnly: true,
          ariaLabel: 'Union active member',
          initialValue: activeName || '',
          getOptions: () => unionOpts,
          onChange: (chosenName) => {
            const chosen = fields.find((f) => f.name === chosenName);
            if (!chosen) return;
            const fresh = {};
            fresh[chosen.name] = chosen.arrayMode === 'dynamic' ? []
              : (chosen.code === 'struct' ? wasm.buildDefaultValue(chosen.nestedType, 'message') : 0);
            if (path.length === 0) state.injValue = fresh;
            else setValueAtPath(state.injValue, path, fresh);
            renderInjectorFields();
            updateInjectorPreview();
            scheduleConfigSave();
          },
        });
        state.injDynamicCombos.push(unionCombo);
        row.appendChild(slot);
        parentEl.appendChild(row);
        const f = fields.find((x) => x.name === activeName);
        if (f) renderField(parentEl, tDef, partKey, f, [...path, f.name]);
        return;
      }

      for (const f of fields) {
        if (f.code === 'void') continue;
        renderField(parentEl, tDef, partKey, f, [...path, f.name]);
      }
    };

    const renderField = (parentEl, tDef, partKey, f, path) => {
      const curVal = getValueAtPath(state.injValue, path);
      const typeLabel = f.code === 'struct'
        ? wasm.schema.types[f.nestedType].name
        : `${f.code}${f.code === 'bool' ? '' : f.bits}`;
      const arrLabel = f.arrayMode === 'dynamic' ? `[<=${f.maxSize}]` : (f.arrayMode === 'static' ? `[${f.maxSize}]` : '');

      if (f.arrayMode !== 'none' && f.code === 'uint' && f.bits === 8) {
        const row = document.createElement('div');
        row.className = 'dsdl-row';
        row.innerHTML = `<div class="dsdl-row-label"><strong>${esc(f.name)}</strong><span class="dsdl-row-type">${esc(typeLabel + arrLabel)} (text or 0x.. hex)</span></div>`;
        const inp = document.createElement('input');
        inp.type = 'text';
        inp.className = 'mono';
        const arr = Array.isArray(curVal) ? curVal : [];
        const printable = arr.length > 0 && arr.every((b) => b >= 32 && b <= 126);
        inp.value = printable ? bytesToUtf8(arr) : (arr.length ? '0x' + bytesToHex(arr) : '');
        inp.placeholder = f.arrayMode === 'static' ? `${f.maxSize} bytes (0x.. hex or text)` : 'ASCII text or 0x.. hex';
        inp.addEventListener('input', () => {
          const s = inp.value;
          let bytes;
          if (/^0x[0-9a-fA-F\s]*$/i.test(s.trim())) {
            const clean = s.trim().slice(2).replace(/\s+/g, '');
            bytes = [];
            for (let i = 0; i + 1 < clean.length; i += 2) bytes.push(parseInt(clean.slice(i, i + 2), 16));
          } else {
            bytes = Array.from(new TextEncoder().encode(s));
          }
          if (f.arrayMode === 'static') {
            while (bytes.length < f.maxSize) bytes.push(0);
            bytes = bytes.slice(0, f.maxSize);
          }
          setValueAtPath(state.injValue, path, bytes);
          syncJsonAndPreview();
        });
        row.appendChild(inp);
        parentEl.appendChild(row);
        return;
      }

      if (f.arrayMode !== 'none') {
        const box = document.createElement('div');
        box.innerHTML = `<div class="dsdl-row-label"><strong>${esc(f.name)}</strong><span class="dsdl-row-type">${esc(typeLabel + arrLabel)}</span></div>`;
        const nested = document.createElement('div');
        nested.className = 'dsdl-nested';
        const arr = Array.isArray(curVal) ? curVal : [];
        arr.forEach((el, idx) => {
          const itemWrap = document.createElement('div');
          itemWrap.className = 'dsdl-array-item';
          const tag = document.createElement('span');
          tag.className = 'mono muted';
          tag.style.minWidth = '28px';
          tag.textContent = `[${idx}]`;
          itemWrap.appendChild(tag);

          if (f.code === 'struct') {
            const subBox = document.createElement('div');
            subBox.className = 'dsdl-nested';
            subBox.style.flex = '1';
            renderPart(subBox, wasm.schema.types[f.nestedType], 'message', [...path, idx]);
            itemWrap.appendChild(subBox);
          } else {
            const ctrl = buildScalarControl(tDef, partKey, f, [...path, idx], el);
            ctrl.style.flex = '1';
            itemWrap.appendChild(ctrl);
          }
          if (f.arrayMode === 'dynamic') {
            const rm = document.createElement('button');
            rm.className = 'btn btn-sm btn-danger';
            rm.textContent = '×';
            rm.addEventListener('click', () => {
              arr.splice(idx, 1);
              renderInjectorFields();
              updateInjectorPreview();
            });
            itemWrap.appendChild(rm);
          }
          nested.appendChild(itemWrap);
        });
        if (f.arrayMode === 'dynamic' && arr.length < f.maxSize) {
          const addBtn = document.createElement('button');
          addBtn.className = 'btn btn-sm';
          addBtn.style.alignSelf = 'flex-start';
          addBtn.textContent = `+ Add ${f.name} item (${arr.length}/${f.maxSize})`;
          addBtn.addEventListener('click', () => {
            arr.push(f.code === 'struct' ? wasm.buildDefaultValue(f.nestedType, 'message') : 0);
            renderInjectorFields();
            updateInjectorPreview();
          });
          nested.appendChild(addBtn);
        }
        box.appendChild(nested);
        parentEl.appendChild(box);
        return;
      }

      if (f.code === 'struct') {
        const box = document.createElement('div');
        box.innerHTML = `<div class="dsdl-row-label"><strong>${esc(f.name)}</strong><span class="dsdl-row-type">${esc(typeLabel)}</span></div>`;
        const nested = document.createElement('div');
        nested.className = 'dsdl-nested';
        renderPart(nested, wasm.schema.types[f.nestedType], 'message', path);
        box.appendChild(nested);
        parentEl.appendChild(box);
        return;
      }

      const row = document.createElement('div');
      row.className = 'dsdl-row';
      row.innerHTML = `<div class="dsdl-row-label"><strong>${esc(f.name)}</strong><span class="dsdl-row-type">${esc(typeLabel)}</span></div>`;
      row.appendChild(buildScalarControl(tDef, partKey, f, path, curVal));
      parentEl.appendChild(row);
    };

    renderPart(container, typeDef, state.injPart, []);
  }

  function syncJsonAndPreview() {
    $('inj-json-editor').value = JSON.stringify(state.injValue, null, 2);
    updateInjectorPreview();
  }

  function parseStrictIntInRange(raw, min, max, label) {
    const s = String(raw ?? '').trim().replace(/^#/, '');
    if (!/^-?\d+$/.test(s)) {
      return { ok: false, error: `${label} must be an integer in ${min}..${max}` };
    }
    const n = Number(s);
    if (!Number.isInteger(n) || n < min || n > max) {
      return { ok: false, error: `${label} (${n}) out of range ${min}..${max}` };
    }
    return { ok: true, value: n };
  }

  function buildInjectorPacketPlan() {
    const typeDef = wasm.resolveType(state.injTypeName);
    if (!typeDef) {
      return { enc: { ok: false, error: 'Unknown DSDL data type' } };
    }
    if (typeDef.dtid === null || typeDef.dtid === undefined) {
      return { enc: { ok: false, error: `${typeDef.name} has no default data type ID` } };
    }
    const canfd = injFormatCombo.getValue() === 'fd';
    if (canfd && !bridgeSupportsCanFd()) {
      return { enc: { ok: false, error: 'Connected bridge only supports Classic CAN (switch format to Classic CAN)' } };
    }
    const transferKind = state.injPart === 'message' ? TRANSFER_MESSAGE
      : (state.injPart === 'request' ? TRANSFER_REQUEST : TRANSFER_RESPONSE);

    // APP-11: strict range checks (no silent & 0x7F / & 0x1F wrap).
    const srcParsed = parseStrictIntInRange(injSrcCombo.getValue(), 0, 127, 'Source Node ID');
    if (!srcParsed.ok) return { enc: { ok: false, error: srcParsed.error } };
    const dstParsed = transferKind === TRANSFER_MESSAGE
      ? { ok: true, value: 0 }
      : parseStrictIntInRange(injDstCombo.getValue(), 1, 127, 'Destination Node ID');
    if (!dstParsed.ok) return { enc: { ok: false, error: dstParsed.error } };
    if (transferKind !== TRANSFER_MESSAGE && srcParsed.value === 0) {
      return { enc: { ok: false, error: 'Service transfers require a non-zero Source Node ID (1..127)' } };
    }
    const priParsed = parseStrictIntInRange($('inj-priority').value, 0, 31, 'Priority');
    if (!priParsed.ok) return { enc: { ok: false, error: priParsed.error } };
    const tidParsed = parseStrictIntInRange($('inj-tid').value, -1, 31, 'Transfer ID');
    if (!tidParsed.ok) return { enc: { ok: false, error: tidParsed.error } };

    const enc = wasm.encodePayload(typeDef, state.injPart, state.injValue, !canfd);
    return {
      typeDef,
      canfd,
      srcNodeId: srcParsed.value,
      dstNodeId: dstParsed.value,
      priority: priParsed.value,
      tidIn: tidParsed.value,
      transferKind,
      enc,
    };
  }

  function updateInjectorPreview() {
    const plan = buildInjectorPacketPlan();
    if (!plan.enc.ok) {
      $('inj-preview-badge').textContent = 'ERROR';
      $('inj-wire-preview').textContent = `Encode failed: ${plan.enc.error}`;
      return;
    }
    $('inj-preview-badge').textContent = `${plan.enc.payload.length} B · ${plan.enc.bits} b`;
    const tid = plan.tidIn >= 0 ? plan.tidIn : 0;
    try {
      const frames = wasm.segmentTransfer({
        type: plan.typeDef,
        transferKind: plan.transferKind,
        srcNodeId: plan.srcNodeId,
        dstNodeId: plan.dstNodeId,
        priority: plan.priority,
        transferId: tid,
        canfd: plan.canfd,
        payload: plan.enc.payload,
        nowUs: 0n,
      });
      const lines = [
        `Type:    ${plan.typeDef.name} (DTID ${plan.typeDef.dtid}, Sig 0x${plan.typeDef.signature.toString(16).toUpperCase().padStart(16, '0')})`,
        `Format:  ${plan.canfd ? 'CAN FD (TAO off)' : 'Classic CAN (TAO on)'}`,
        `Payload: ${plan.enc.payload.length} B (${plan.enc.bits} bits) -> ${bytesToHex(plan.enc.payload, ' ')}`,
        `Frames:  ${frames.length}`,
        '',
      ];
      frames.forEach((f, idx) => {
        lines.push(`#${idx} CAN 0x${f.canId.toString(16).toUpperCase().padStart(8, '0')} [${f.data.length}] ${bytesToHex(f.data, ' ')}`);
        lines.push(`   UDP 0x2934 (${f.udp.length} B): ${bytesToHex(f.udp, ' ')}`);
      });
      $('inj-wire-preview').textContent = lines.join('\n');
    } catch (err) {
      $('inj-wire-preview').textContent = `Segmentation error: ${err.message}`;
    }
  }

  function transmitInjectorOnce(overridePlan = null) {
    if (!transport || transport.mode === 'disconnected' || transport.mode === 'connecting') {
      toast('Connect to a bridge or Demo Bus before transmitting', 'err');
      return false;
    }
    const plan = overridePlan || buildInjectorPacketPlan();
    if (!plan.enc.ok) {
      toast(`Cannot transmit: ${plan.enc.error}`, 'err');
      return false;
    }
    const tid = plan.tidIn >= 0 ? plan.tidIn : proto.nextTid(`inj:${plan.transferKind}:${plan.typeDef.dtid}:${plan.srcNodeId}:${plan.dstNodeId}`);
    try {
      const sent = sendTransfer({
        type: plan.typeDef,
        transferKind: plan.transferKind,
        srcNodeId: plan.srcNodeId,
        dstNodeId: plan.dstNodeId,
        priority: plan.priority,
        transferId: tid,
        canfd: plan.canfd,
        payload: plan.enc.payload,
      });
      return sent.length > 0;
    } catch (err) {
      toast(`TX failed: ${err.message}`, 'err');
      return false;
    }
  }

  function renderPeriodicJobs() {
    const jobs = Array.from(state.injJobs.values());
    $('cnt-jobs').textContent = String(jobs.length);
    $('inj-jobs-tbody').innerHTML = jobs.map((j) =>
      `<tr><td class="mono">${esc(j.label)}</td><td class="mono">${j.rateHz} Hz</td><td class="mono">${j.src}→${j.dst}</td><td class="mono" data-job-sent="${j.id}">${j.sent}</td><td><button class="btn btn-sm btn-danger" data-stop-job="${j.id}">Stop</button></td></tr>`
    ).join('') || '<tr><td colspan="5" class="muted" style="text-align:center;padding:12px">No active periodic jobs.</td></tr>';
  }

  /* ---- Tab 7: Capture, Export & Replay ---- */

  function getExportFilters() {
    return {
      startSec: $('exp-start').value,
      endSec: $('exp-end').value,
      nodeMin: expNodeMinCombo.getValue().trim(),
      nodeMax: expNodeMaxCombo.getValue().trim(),
      nodeList: expNodeListCombo.getValue().trim(),
      nodeMatch: expNodeMatchCombo.getValue() || 'either',
      trafficType: expTrafficCombo.getValue() || 'all',
      dtidSet: expDtidCombo.getSelectedSet(),
      dtidAll: expDtidCombo.isAllSelected(),
      dtidQuery: expDtidCombo.getValue().trim(),
    };
  }

  function renderCapturePanel() {
    const st = capture.getStats();
    $('cnt-cap').textContent = String(st.frameCount);
    $('meta-cap').textContent = `${st.frameCount} / ${st.maxFrames}`;
    $('cap-stat-frames').textContent = `${st.frameCount} / ${st.maxFrames}`;
    if ($('cap-max-frames') && document.activeElement !== $('cap-max-frames')) {
      $('cap-max-frames').value = String(st.maxFrames);
    }
    $('cap-stat-dur').textContent = `${st.durationSec.toFixed(2)} s`;
    const bytesEl = $('cap-stat-bytes');
    bytesEl.textContent = fmtBytes(st.persistedBytes);
    bytesEl.title = st.quotaBytes > 0
      ? `Stored in IndexedDB (${st.persistedFrames} frames; browser origin quota ~${fmtBytes(st.quotaBytes)})`
      : `Stored in IndexedDB (${st.persistedFrames} frames)`;
    $('cap-rec-pill').textContent = capture.recording ? 'recording' : 'paused';
    $('cap-rec-pill').className = `pill ${capture.recording ? 'pill-pass' : 'pill-warn'}`;
    $('btn-cap-toggle').textContent = capture.recording ? 'Pause Recording' : 'Resume Recording';

    const matched = filterCapturedFrames(capture.frames, getExportFilters(), wasm);
    $('exp-match-count').textContent = String(matched.length);
  }

  function loadReplayVector(frames, meta, label) {
    replay.load(frames, meta);
    $('rep-file-meta').textContent = `${label} · ${frames.length} frames loaded`;
    const tsOf = (f) => (f.relUs !== undefined ? f.relUs : f.timestampUs);
    const durSec = frames.length >= 2 ? Number(tsOf(frames[frames.length - 1]) - tsOf(frames[0])) / 1e6 : 0;
    $('rep-dur-text').textContent = `${durSec.toFixed(2)} s`;
    $('rep-meta-fmt').textContent = meta?.format || 'twai-bridge-capture-v1';

    const nodes = new Set();
    const types = new Set();
    for (const f of frames) {
      const id = decodeCanId(f.canId);
      nodes.add(id.srcNodeId);
      const td = wasm.lookupByTransfer(id.transferKind, id.dtid);
      types.add(td ? td.name : `DTID ${id.dtid}`);
    }
    $('rep-meta-nodes').textContent = Array.from(nodes).sort((a, b) => a - b).join(', ') || '—';
    $('rep-meta-types').textContent = `${types.size} types (${Array.from(types).slice(0, 3).join(', ')}${types.size > 3 ? '…' : ''})`;
  }

  function renderReplayState(rs) {
    const pill = $('rep-state-pill');
    if (rs.total === 0) {
      pill.textContent = 'empty';
      pill.className = 'pill pill-skip';
    } else if (rs.playing) {
      pill.textContent = 'playing';
      pill.className = 'pill pill-pass';
    } else {
      pill.textContent = rs.index > 0 ? 'paused' : 'ready';
      pill.className = 'pill pill-info';
    }
    $('rep-pos-text').textContent = `${rs.index} / ${rs.total}`;
    const scrub = $('rep-scrub');
    scrub.max = String(rs.total);
    scrub.value = String(rs.index);
    $('btn-rep-play').disabled = rs.total === 0 || rs.playing;
    $('btn-rep-pause').disabled = !rs.playing;
    $('btn-rep-step').disabled = rs.total === 0 || rs.playing;
    $('btn-rep-stop').disabled = rs.total === 0 || (!rs.playing && rs.index === 0);
  }

  function downloadText(filename, content, mime) {
    const blob = new Blob([content], { type: mime });
    const url = URL.createObjectURL(blob);
    const a = document.createElement('a');
    a.href = url;
    a.download = filename;
    document.body.appendChild(a);
    a.click();
    a.remove();
    setTimeout(() => URL.revokeObjectURL(url), 1000);
  }

  /* ---- UI & Bridge Configuration Persistence (localStorage + JSON) ---- */

  function collectCurrentConfig() {
    return {
      connection: {
        bridgeHost: connTargetCombo ? connTargetCombo.getValue().trim() : defaultBridgeHost(),
        localNodeId: state.localNodeId,
        recentTargets: state.recentTargets.slice(0, 8),
      },
      bridge: {
        node_mode: cfgNodeModeCombo.getValue() || 'allocator',
        static_node_id: Number($('cfg-static-id').value) || 127,
        preferred_node_id: Number($('cfg-pref-id').value) || 0,
        allocator_min_id: Number($('cfg-alloc-min').value) || 1,
        allocator_max_id: Number($('cfg-alloc-max').value) || 125,
        can_bitrate: Number(cfgBitrateCombo.getValue()),
        wifi_ssid: $('cfg-wifi-ssid') ? $('cfg-wifi-ssid').value.trim() : '',
        wifi_password: $('cfg-wifi-pass') ? $('cfg-wifi-pass').value : '',
      },
      ui: {
        activeTab: state.activeTab,
        monitor: {
          view: state.monView,
          dissectorTab: state.dissectorTab,
          dir: fltDirCombo.getValue() || 'all',
          kind: fltKindCombo.getValue() || 'all',
          nodes: fltNodeCombo.getValue(),
          types: fltTypeCombo.getSelectedValues(),
          typeQuery: fltTypeCombo.getValue(),
          autoScroll: $('chk-autoscroll').checked,
        },
        logs: {
          nodes: logNodeCombo.getValue(),
          level: logLevelCombo.getValue() || '0',
          text: $('log-text-filter').value,
        },
        firmware: {
          targetNode: fwTargetCombo.getValue(),
        },
        injector: {
          typeName: state.injTypeName,
          part: state.injPart,
          mode: state.injMode,
          priority: Number($('inj-priority').value) || 0,
          srcNode: injSrcCombo.getValue(),
          dstNode: injDstCombo.getValue(),
          format: injFormatCombo.getValue() || 'classic',
          tid: Number($('inj-tid').value),
          rateHz: Number($('inj-rate-hz').value) || 5,
          value: state.injValue,
        },
        capture: {
          maxFrames: capture.maxFrames,
          autoPersist: $('chk-cap-auto').checked,
          exportFilters: {
            startSec: $('exp-start').value,
            endSec: $('exp-end').value,
            nodeMin: expNodeMinCombo.getValue(),
            nodeMax: expNodeMaxCombo.getValue(),
            nodeList: expNodeListCombo.getValue(),
            nodeMatch: expNodeMatchCombo.getValue() || 'either',
            trafficType: expTrafficCombo.getValue() || 'all',
            dtids: expDtidCombo.getSelectedValues(),
            dtidQuery: expDtidCombo.getValue(),
          },
          replay: {
            target: repTargetCombo.getValue() || 'local',
            speed: repSpeedCombo.getValue() || '1',
            loop: $('rep-loop').checked,
          },
        },
        plotter: plotter.exportConfig(),
      },
    };
  }

  function updateConfigStorageStatus(info) {
    const el = $('cfg-storage-status');
    if (!el) return;
    if (!info) {
      el.textContent = 'Automatically saved to localStorage';
      return;
    }
    const t = new Date(info.savedAt).toLocaleTimeString('en-GB', { hour12: false });
    el.textContent = `Saved to localStorage (${fmtBytes(info.bytes)}) at ${t}`;
  }

  function persistConfigNow() {
    if (suppressConfigSave) return null;
    const res = saveConfigToStorage(collectCurrentConfig());
    if (res) updateConfigStorageStatus(res);
    return res;
  }

  scheduleConfigSave = () => {
    if (suppressConfigSave) return;
    if (configSaveTimer) clearTimeout(configSaveTimer);
    configSaveTimer = setTimeout(() => {
      configSaveTimer = null;
      persistConfigNow();
    }, 200);
  };

  function setActiveTab(tabName) {
    const btn = document.querySelector(`.tab-btn[data-tab="${tabName}"]`);
    if (!btn) return;
    state.activeTab = tabName;
    document.querySelectorAll('.tab-btn').forEach((b) => b.classList.toggle('active', b === btn));
    document.querySelectorAll('.tab-panel').forEach((p) => p.classList.toggle('active', p.id === `tab-${state.activeTab}`));
    if (state.activeTab === 'nodes') renderNodes();
    if (state.activeTab === 'bridge') renderBridge();
    if (state.activeTab === 'logs') renderLogs();
    if (state.activeTab === 'capture') renderCapturePanel();
    if (state.activeTab === 'plotter') {
      plotter.syncLayout();
      plotter.drawAll();
    }
    if (state.activeTab === 'firmware') renderFirmwarePanel();
  }

  function setDissectorTab(t) {
    state.dissectorTab = t === 'encoded' ? 'encoded' : 'decoded';
    $('disp-decoded').classList.toggle('active', state.dissectorTab === 'decoded');
    $('disp-encoded').classList.toggle('active', state.dissectorTab === 'encoded');
    renderDissector();
  }

  function setInjectorMode(mode) {
    state.injMode = mode === 'json' ? 'json' : 'form';
    $('inj-mode-form').classList.toggle('active', state.injMode === 'form');
    $('inj-mode-json').classList.toggle('active', state.injMode === 'json');
    $('inj-form-container').style.display = state.injMode === 'form' ? 'flex' : 'none';
    $('inj-json-editor').style.display = state.injMode === 'json' ? 'block' : 'none';
    if (state.injMode === 'form') renderInjectorFields();
    else $('inj-json-editor').value = JSON.stringify(state.injValue, null, 2);
  }

  function applyConfig(rawCfg, { pushBridge = false } = {}) {
    const cfg = normalizeConfig(rawCfg);
    suppressConfigSave = true;
    try {
      // Connection
      state.recentTargets = Array.isArray(cfg.connection.recentTargets)
        ? cfg.connection.recentTargets.slice(0, 8)
        : [];
      if (connTargetCombo) {
        if (cfg.connection.bridgeHost) {
          connTargetCombo.setValue(cfg.connection.bridgeHost, { silent: true });
        }
        connTargetCombo.refresh();
      }
      state.localNodeId = cfg.connection.localNodeId;
      $('gui-node-id').value = String(state.localNodeId);
      wasm.setNodeId(state.localNodeId);

      // Bridge form: only apply from config file when NOT connected to a live
      // bridge (live bridges always populate the Bridge tab from real status).
      if (transport.mode === 'disconnected' || transport.mode === 'offline') {
        cfgNodeModeCombo.setValue(cfg.bridge.node_mode, { silent: true });
        $('cfg-static-id').value = String(cfg.bridge.static_node_id);
        $('cfg-pref-id').value = String(cfg.bridge.preferred_node_id);
        $('cfg-alloc-min').value = String(cfg.bridge.allocator_min_id);
        $('cfg-alloc-max').value = String(cfg.bridge.allocator_max_id);
        cfgBitrateCombo.setValue(String(cfg.bridge.can_bitrate), { silent: true });
        syncBitrateOptionsForRole();
        if ($('cfg-wifi-ssid')) $('cfg-wifi-ssid').value = cfg.bridge.wifi_ssid || '';
        if ($('cfg-wifi-pass')) $('cfg-wifi-pass').value = cfg.bridge.wifi_password || '';
        $('meta-mode').textContent = `${cfg.bridge.node_mode} (#${cfg.bridge.static_node_id})`;
      }

      // Monitor
      const mon = cfg.ui.monitor;
      state.monView = mon.view;
      $('view-frames').classList.toggle('active', state.monView === 'frames');
      $('view-transfers').classList.toggle('active', state.monView === 'transfers');
      fltDirCombo.setValue(mon.dir, { silent: true });
      fltKindCombo.setValue(mon.kind, { silent: true });
      fltNodeCombo.setValue(mon.nodes, { silent: true });
      if (mon.types.length > 0) {
        fltTypeCombo.setSelectedValues(mon.types, { silent: true });
      } else {
        fltTypeCombo.setValue(mon.typeQuery || '', { silent: true });
      }
      $('chk-autoscroll').checked = mon.autoScroll;
      setDissectorTab(mon.dissectorTab);

      // Logs
      logNodeCombo.setValue(cfg.ui.logs.nodes, { silent: true });
      logLevelCombo.setValue(cfg.ui.logs.level, { silent: true });
      $('log-text-filter').value = cfg.ui.logs.text;

      // Firmware
      fwTargetCombo.setValue(cfg.ui.firmware.targetNode || '', { silent: true });

      // Injector (APP-10: guard restored injector value so corrupt localStorage
      // can never brick page startup)
      const inj = cfg.ui.injector;
      $('inj-priority').value = String(inj.priority);
      injSrcCombo.setValue(inj.srcNode, { silent: true });
      injDstCombo.setValue(inj.dstNode, { silent: true });
      injFormatCombo.setValue(bridgeSupportsCanFd() ? inj.format : 'classic', { silent: true });
      $('inj-tid').value = String(inj.tid);
      $('inj-rate-hz').value = String(inj.rateHz);
      try {
        if (wasm.resolveType(inj.typeName)) {
          selectInjectorType(inj.typeName, inj.part, inj.value !== null ? structuredClone(inj.value) : null);
        } else {
          selectInjectorType('uavcan.protocol.NodeStatus', 'message');
        }
      } catch {
        selectInjectorType('uavcan.protocol.NodeStatus', 'message');
      }
      setInjectorMode(inj.mode);

      // Capture & Replay
      const cap = cfg.ui.capture;
      capture.setMaxFrames(cap.maxFrames);
      if ($('cap-max-frames')) $('cap-max-frames').value = String(capture.maxFrames);
      $('chk-cap-auto').checked = cap.autoPersist;
      capture.autoPersist = cap.autoPersist;
      const ef = cap.exportFilters;
      $('exp-start').value = ef.startSec;
      $('exp-end').value = ef.endSec;
      expNodeMinCombo.setValue(ef.nodeMin, { silent: true });
      expNodeMaxCombo.setValue(ef.nodeMax, { silent: true });
      expNodeListCombo.setValue(ef.nodeList, { silent: true });
      expNodeMatchCombo.setValue(ef.nodeMatch, { silent: true });
      expTrafficCombo.setValue(ef.trafficType, { silent: true });
      if (ef.dtids.length > 0) {
        expDtidCombo.setSelectedValues(ef.dtids, { silent: true });
      } else {
        expDtidCombo.setValue(ef.dtidQuery || '', { silent: true });
      }
      repTargetCombo.setValue(cap.replay.target, { silent: true });
      replay.target = cap.replay.target;
      repSpeedCombo.setValue(cap.replay.speed, { silent: true });
      replay.speed = Number(cap.replay.speed);
      $('rep-loop').checked = cap.replay.loop;
      replay.loop = cap.replay.loop;

      // Plotter
      plotter.importConfig(cfg.ui.plotter);

      // Active tab
      setActiveTab(cfg.ui.activeTab);
    } finally {
      suppressConfigSave = false;
    }

    renderMonitor();
    renderDissector();
    renderBridge();
    renderLogs();
    renderFirmwarePanel();
    renderCapturePanel();

    if (pushBridge && transport.mode !== 'disconnected') {
      // H6: Push ONLY explicitly present bridge keys (never synthesized defaults
      // or empty wifi_password that would disable WPA2), after explicit confirm.
      const meta = rawCfg?._importMeta || cfg._importMeta;
      if (meta?.hasBridge && Array.isArray(meta.bridgePresentKeys) && meta.bridgePresentKeys.length > 0) {
        const patch = { type: 'set_config' };
        const summaryLines = [];
        for (const k of meta.bridgePresentKeys) {
          if (k === 'wifi_password' && !cfg.bridge.wifi_password) continue;
          patch[k] = cfg.bridge[k];
          summaryLines.push(`  ${k}: ${k === 'wifi_password' ? '********' : JSON.stringify(cfg.bridge[k])}`);
        }
        if (summaryLines.length > 0 && (typeof window === 'undefined' || typeof window.confirm !== 'function' ||
            window.confirm(`Apply imported bridge hardware settings to the connected device?\n\n${summaryLines.join('\n')}`))) {
          state.pendingBridgeApply = true;
          state.bridgeDirtyFields.clear();
          transport.sendControl(patch);
        }
      }
    }
  }

  function downloadCurrentConfigJson() {
    const json = serializeConfig(collectCurrentConfig());
    const stamp = new Date().toISOString().replace(/[:.]/g, '-').slice(0, 19);
    downloadText(`twai-bridge-config-${stamp}.json`, json, 'application/json');
    toast('Downloaded UI & bridge configuration (.json)', 'ok');
  }

  async function importConfigFromFile(file) {
    try {
      const text = await file.text();
      const parsed = parseConfigJson(text);
      applyConfig(parsed, { pushBridge: true });
      persistConfigNow();
      toast(`Loaded UI configuration from ${file.name}`, 'ok');
    } catch (err) {
      toast(`Invalid config file: ${err.message}`, 'err');
    }
  }

  function drawFpsSparkline() {
    const canvas = $('fps-spark');
    if (!canvas) return;
    const ctx = canvas.getContext('2d');
    const W = canvas.width;
    const H = canvas.height;
    ctx.clearRect(0, 0, W, H);
    const maxV = Math.max(10, ...state.fpsHistory);
    ctx.strokeStyle = '#FF8000';
    ctx.lineWidth = 2;
    ctx.beginPath();
    state.fpsHistory.forEach((v, i) => {
      const x = (i / (state.fpsHistory.length - 1)) * W;
      const y = H - 3 - (v / maxV) * (H - 6);
      if (i === 0) ctx.moveTo(x, y);
      else ctx.lineTo(x, y);
    });
    ctx.stroke();
  }

  /* ---- Wire Event Listeners ---- */

  async function refreshGrantedSerialPorts() {
    if (typeof navigator === 'undefined' || !('serial' in navigator) || typeof navigator.serial.getPorts !== 'function') {
      return;
    }
    try {
      const ports = await navigator.serial.getPorts();
      const counts = new Map();
      const list = [];
      for (const p of ports) {
        const info = typeof p.getInfo === 'function' ? p.getInfo() : {};
        const base = describeSerialPortInfo(info, 0);
        const seenCount = counts.get(base.key) || 0;
        counts.set(base.key, seenCount + 1);
        const desc = describeSerialPortInfo(info, seenCount);
        list.push({ ...desc, port: p });
      }
      state.grantedSerialPorts = list;
      if (connTargetCombo) connTargetCombo.refresh();
    } catch {
      // Ignore WebSerial enumeration failures.
    }
  }

  function connectSelectedTarget() {
    const raw = connTargetCombo ? connTargetCombo.getValue() : defaultBridgeHost();
    const target = parseConnectionTarget(raw);
    scheduleConfigSave();
    if (target.kind === 'demo') {
      if (connTargetCombo) connTargetCombo.setValue(TARGET_DEMO, { silent: true });
      transport.startDemo();
      toast('Demo DroneCAN bus running in WASM (nodes #18, #42, #51)', 'ok');
      return;
    }
    if (target.kind === 'serial') {
      const match = target.portKey
        ? state.grantedSerialPorts.find((p) => p.key === target.portKey)
        : null;
      const recentRec = target.portKey
        ? state.recentTargets.find((r) => r.value === target.portKey)
        : null;
      const preferredDesc = match
        ? { key: match.key, label: match.label }
        : (recentRec ? { key: recentRec.value, label: recentRec.label } : null);
      transport.connectWebSerial(match ? match.port : null, preferredDesc);
      return;
    }
    if (connTargetCombo) connTargetCombo.setValue(target.host, { silent: true });
    transport.connectWebSocket(target.host);
  }

  connTargetCombo = new SearchCombobox($('conn-target-combo'), {
    mode: 'single',
    strict: false,
    displayLabel: true,
    selectOnFocus: true,
    placeholder: '10.65.82.1, serial, or Demo Bus',
    ariaLabel: 'Bridge connection target (IP/port, USB serial, or Demo Bus)',
    initialValue: defaultBridgeHost(),
    getOptions: () => buildConnectionTargetOptions({
      defaultHost: DEFAULT_BRIDGE_IP,
      pageHost: window.location.protocol === 'http:' ? window.location.host : '',
      grantedSerialPorts: state.grantedSerialPorts,
      recentTargets: state.recentTargets,
    }),
    onOpen: () => { refreshGrantedSerialPorts(); },
    onChange: () => scheduleConfigSave(),
    onSubmit: () => {
      if (transport.mode === 'disconnected' || transport.mode === 'offline') {
        connectSelectedTarget();
      }
    },
  });

  if (typeof navigator !== 'undefined' && 'serial' in navigator && typeof navigator.serial.addEventListener === 'function') {
    navigator.serial.addEventListener('connect', () => refreshGrantedSerialPorts());
    navigator.serial.addEventListener('disconnect', () => refreshGrantedSerialPorts());
  }
  refreshGrantedSerialPorts();

  $('btn-connect').addEventListener('click', () => {
    if (
      transport.mode === 'connected' ||
      transport.mode === 'serial' ||
      transport.mode === 'demo' ||
      transport.mode === 'connecting'
    ) {
      transport.disconnect();
    } else {
      connectSelectedTarget();
    }
  });

  $('gui-node-id').addEventListener('change', () => {
    const v = Math.max(0, Math.min(127, parseInt($('gui-node-id').value, 10) || 0));
    state.localNodeId = v;
    $('gui-node-id').value = String(v);
    wasm.setNodeId(v);
    renderFirmwarePanel();
    scheduleConfigSave();
  });

  // Config Export / Import / Reset
  const cfgFileInput = $('cfg-file-input');
  $('btn-cfg-export').addEventListener('click', downloadCurrentConfigJson);
  $('btn-cfg-export-bridge').addEventListener('click', downloadCurrentConfigJson);
  $('btn-cfg-import').addEventListener('click', () => cfgFileInput.click());
  $('btn-cfg-import-bridge').addEventListener('click', () => cfgFileInput.click());
  cfgFileInput.addEventListener('change', async () => {
    const f = cfgFileInput.files?.[0];
    cfgFileInput.value = '';
    if (f) await importConfigFromFile(f);
  });
  $('btn-cfg-reset').addEventListener('click', () => {
    preserveSavedBridgeForm = false;
    clearConfigStorage();
    applyConfig(normalizeConfig({ connection: { bridgeHost: defaultBridgeHost() } }));
    persistConfigNow();
    toast('Reset UI & bridge configuration to defaults', 'ok');
  });

  if (window.matchMedia) {
    window.matchMedia('(prefers-color-scheme: dark)').addEventListener('change', () => plotter.drawAll());
  }
  window.addEventListener('resize', () => {
    if (state.activeTab === 'plotter') {
      plotter.syncLayout();
      plotter.drawAll();
    }
  });

  // Tabs
  document.querySelectorAll('.tab-btn').forEach((btn) => {
    btn.addEventListener('click', () => {
      setActiveTab(btn.dataset.tab);
      scheduleConfigSave();
    });
  });

  // Bus Monitor controls
  $('btn-mon-pause').addEventListener('click', () => {
    state.monPaused = !state.monPaused;
    $('btn-mon-pause').textContent = state.monPaused ? 'Resume' : 'Pause';
  });
  $('btn-mon-clear').addEventListener('click', () => {
    state.frames = [];
    state.transfers = [];
    state.selectedRow = null;
    renderMonitor();
    renderDissector();
  });
  $('view-frames').addEventListener('click', () => {
    state.monView = 'frames';
    $('view-frames').classList.add('active');
    $('view-transfers').classList.remove('active');
    renderMonitor();
    scheduleConfigSave();
  });
  $('view-transfers').addEventListener('click', () => {
    state.monView = 'transfers';
    $('view-transfers').classList.add('active');
    $('view-frames').classList.remove('active');
    renderMonitor();
    scheduleConfigSave();
  });

  $('chk-autoscroll').addEventListener('change', () => {
    if ($('chk-autoscroll').checked) {
      scrollMonitorToBottom();
    }
    scheduleConfigSave();
  });

  $('mon-table-wrap').addEventListener('scroll', () => {
    if (state.autoScrolling || !$('chk-autoscroll').checked) return;
    const wrap = $('mon-table-wrap');
    const distFromBottom = wrap.scrollHeight - wrap.scrollTop - wrap.clientHeight;
    if (distFromBottom > 12) {
      $('chk-autoscroll').checked = false;
    }
  });

  const selectMonitorRowFromEvent = (ev) => {
    const tr = ev.target.closest('tr');
    if (!tr) return;
    if (tr.dataset.seq) {
      const seq = Number(tr.dataset.seq);
      const item = state.frames.find((f) => f.seq === seq);
      if (item) {
        $('chk-autoscroll').checked = false;
        state.selectedRow = { kind: 'frame', item };
        renderMonitor();
        renderDissector();
      }
    } else if (tr.dataset.xseq) {
      const seq = Number(tr.dataset.xseq);
      const item = state.transfers.find((x) => x.seq === seq);
      if (item) {
        $('chk-autoscroll').checked = false;
        state.selectedRow = { kind: 'transfer', item };
        renderMonitor();
        renderDissector();
      }
    }
  };

  // Pause live table DOM replacement while pointer is held down inside the
  // monitor table and select immediately on pointerdown so clicks never get
  // swallowed by 150 ms table redraws under live traffic.
  $('mon-table-wrap').addEventListener('pointerdown', (ev) => {
    if (ev.button !== 0) return;
    state.monPointerDown = true;
  });
  window.addEventListener('pointerup', () => {
    if (!state.monPointerDown) return;
    state.monPointerDown = false;
    if (state.dirtyMonitor && state.activeTab === 'monitor') {
      state.dirtyMonitor = false;
      renderMonitor();
    }
  });
  window.addEventListener('pointercancel', () => {
    state.monPointerDown = false;
  });
  $('mon-tbody').addEventListener('pointerdown', (ev) => {
    if (ev.button !== 0) return;
    const prevDown = state.monPointerDown;
    state.monPointerDown = false;
    selectMonitorRowFromEvent(ev);
    state.monPointerDown = prevDown;
  });
  $('mon-tbody').addEventListener('click', (ev) => {
    selectMonitorRowFromEvent(ev);
  });

  $('disp-decoded').addEventListener('click', () => { setDissectorTab('decoded'); scheduleConfigSave(); });
  $('disp-encoded').addEventListener('click', () => { setDissectorTab('encoded'); scheduleConfigSave(); });

  // Nodes controls
  $('nodes-tbody').addEventListener('click', async (ev) => {
    const actBtn = ev.target.closest('button[data-act]');
    if (actBtn) {
      ev.stopPropagation();
      const nid = Number(actBtn.dataset.nid);
      if (actBtn.dataset.act === 'fw') {
        fwTargetCombo.setValue(String(nid));
        document.querySelector('.tab-btn[data-tab="firmware"]').click();
      } else if (actBtn.dataset.act === 'rst') {
        const ok = await proto.restartNode(nid);
        toast(ok ? `Node #${nid} accepted RestartNode` : `Node #${nid} did not confirm RestartNode`, ok ? 'ok' : 'err');
      }
      return;
    }
    const tr = ev.target.closest('tr[data-nid]');
    if (!tr) return;
    const nid = Number(tr.dataset.nid);
    state.selectedNodeId = state.selectedNodeId === nid ? null : nid;
    renderNodes({ forceParams: true });
  });

  $('btn-insp-refresh').addEventListener('click', async () => {
    if (state.selectedNodeId === null) return;
    const r = await proto.requestNodeInfo(state.selectedNodeId);
    toast(r ? `Updated GetNodeInfo for #${state.selectedNodeId}` : `GetNodeInfo timeout for #${state.selectedNodeId}`, r ? 'ok' : 'err');
  });
  $('btn-insp-fw').addEventListener('click', () => {
    if (state.selectedNodeId === null) return;
    fwTargetCombo.setValue(String(state.selectedNodeId));
    document.querySelector('.tab-btn[data-tab="firmware"]').click();
  });
  $('btn-insp-restart').addEventListener('click', async () => {
    if (state.selectedNodeId === null) return;
    const ok = await proto.restartNode(state.selectedNodeId);
    toast(ok ? `Node #${state.selectedNodeId} restarting` : `RestartNode failed for #${state.selectedNodeId}`, ok ? 'ok' : 'err');
  });
  $('btn-param-fetch').addEventListener('click', async () => {
    if (state.selectedNodeId === null) return;
    const list = await proto.fetchAllParams(state.selectedNodeId);
    toast(list ? `Fetched ${list.length} parameters from #${state.selectedNodeId}` : 'Parameter fetch timed out', list ? 'ok' : 'err');
  });
  $('btn-param-save').addEventListener('click', async () => {
    if (state.selectedNodeId === null) return;
    const ok = await proto.executeParamOpcode(state.selectedNodeId, 0);
    toast(ok ? `Saved parameters on #${state.selectedNodeId}` : 'Save failed', ok ? 'ok' : 'err');
  });
  $('btn-param-erase').addEventListener('click', async () => {
    if (state.selectedNodeId === null) return;
    const ok = await proto.executeParamOpcode(state.selectedNodeId, 1);
    toast(ok ? `Erased parameters on #${state.selectedNodeId}` : 'Erase failed', ok ? 'ok' : 'err');
    if (ok) proto.fetchAllParams(state.selectedNodeId);
  });
  $('params-tbody').addEventListener('click', async (ev) => {
    const btn = ev.target.closest('button[data-param-send]');
    if (!btn || state.selectedNodeId === null) return;
    const name = btn.dataset.paramSend;
    const type = btn.dataset.paramType;
    let val;
    if (type === 'boolean' && state.paramCombos.has(name)) {
      val = state.paramCombos.get(name).getValue();
    } else {
      const inp = $('params-tbody').querySelector(`[data-param-in="${CSS.escape(name)}"]`);
      if (!inp) return;
      val = inp.value;
    }
    try {
      const res = await proto.setParam(state.selectedNodeId, name, type, val);
      toast(res ? `Set ${name} = ${res.value}` : `Failed to set ${name}`, res ? 'ok' : 'err');
    } catch (err) {
      toast(err.message, 'err');
    }
  });

  // Bridge controls
  const BRIDGE_FIELD_ID_MAP = [
    ['cfg-static-id', 'static_node_id'],
    ['cfg-pref-id', 'preferred_node_id'],
    ['cfg-alloc-min', 'allocator_min_id'],
    ['cfg-alloc-max', 'allocator_max_id'],
    ['cfg-wifi-ssid', 'wifi_ssid'],
    ['cfg-wifi-pass', 'wifi_password'],
  ];
  BRIDGE_FIELD_ID_MAP.forEach(([id, fieldKey]) => {
    const el = $(id);
    if (el) {
      el.addEventListener('input', () => { state.bridgeDirtyFields.add(fieldKey); });
      el.addEventListener('change', () => { state.bridgeDirtyFields.add(fieldKey); scheduleConfigSave(); });
    }
  });
  const passToggle = $('btn-wifi-pass-toggle');
  if (passToggle) {
    passToggle.addEventListener('click', () => {
      const inp = $('cfg-wifi-pass');
      const nextType = inp.type === 'password' ? 'text' : 'password';
      inp.type = nextType;
      passToggle.textContent = nextType === 'text' ? 'Hide' : 'Show';
    });
  }
  $('btn-apply-cfg').addEventListener('click', () => {
    const mode = cfgNodeModeCombo.getValue() || 'static';
    let bitrate = Number(cfgBitrateCombo.getValue());
    if (!Number.isFinite(bitrate) || (mode === 'allocator' && bitrate === 0)) {
      bitrate = 1000000;
      cfgBitrateCombo.setValue('1000000', { silent: true });
    }
    const staticParsed = parseStrictIntInRange($('cfg-static-id').value, 1, 127, 'Static / Allocator Node ID');
    if (!staticParsed.ok) { toast(staticParsed.error, 'err'); return; }
    const prefParsed = parseStrictIntInRange($('cfg-pref-id').value, 0, 125, 'Dynamic Preferred ID');
    if (!prefParsed.ok) { toast(prefParsed.error, 'err'); return; }
    const minParsed = parseStrictIntInRange($('cfg-alloc-min').value, 1, 125, 'Allocator Pool Min');
    if (!minParsed.ok) { toast(minParsed.error, 'err'); return; }
    const maxParsed = parseStrictIntInRange($('cfg-alloc-max').value, 1, 125, 'Allocator Pool Max');
    if (!maxParsed.ok) { toast(maxParsed.error, 'err'); return; }
    if (minParsed.value > maxParsed.value) {
      toast('Allocator Pool Min cannot exceed Max', 'err');
      return;
    }

    const wifiSsid = $('cfg-wifi-ssid') ? $('cfg-wifi-ssid').value.trim() : '';
    if (utf8ByteLen(wifiSsid) > 32) {
      toast('Wi-Fi AP SSID must be at most 32 UTF-8 bytes', 'err');
      return;
    }
    const wifiPass = $('cfg-wifi-pass') ? $('cfg-wifi-pass').value : '';
    const pwBytes = utf8ByteLen(wifiPass);
    const pwEdited = state.bridgeDirtyFields.has('wifi_password');
    if (pwEdited && pwBytes > 0 && (pwBytes < 8 || pwBytes > 63)) {
      toast('Wi-Fi AP password must be 8–63 UTF-8 bytes', 'err');
      return;
    }

    // H7 / APP-14: Send only modified fields when connected so we never
    // overwrite unrelated settings or clear a hidden WPA2 password.
    const cfg = { type: 'set_config' };
    const allFields = {
      node_mode: mode,
      static_node_id: staticParsed.value,
      preferred_node_id: prefParsed.value,
      allocator_min_id: minParsed.value,
      allocator_max_id: maxParsed.value,
      can_bitrate: bitrate,
      wifi_ssid: wifiSsid,
    };
    const keysToSend = state.bridgeDirtyFields.size > 0
      ? Array.from(state.bridgeDirtyFields)
      : Object.keys(allFields);
    for (const k of keysToSend) {
      if (k === 'wifi_password') {
        if (pwBytes >= 8) {
          cfg.wifi_password = wifiPass;
        } else if (pwBytes === 0 && pwEdited) {
          if (typeof window !== 'undefined' && typeof window.confirm === 'function' &&
              !window.confirm('Clear the WPA2 password and switch the Wi-Fi AP to OPEN (unencrypted)?')) {
            return;
          }
          cfg.wifi_password = '';
          cfg.wifi_open = true;
        }
      } else if (Object.prototype.hasOwnProperty.call(allFields, k)) {
        cfg[k] = allFields[k];
      }
    }

    persistConfigNow();
    if (transport.mode === 'disconnected' || transport.mode === 'connecting') {
      toast('Saved config locally (connect via Wi-Fi or USB Serial to apply to hardware)', 'info');
      return;
    }
    state.pendingBridgeApply = true;
    state.bridgeDirtyFields.clear();
    const sent = transport.sendControl(cfg);
    if (!sent) {
      state.pendingBridgeApply = false;
      toast('Failed to transmit config patch to bridge', 'err');
    }
  });

  // Log Messages controls
  $('log-text-filter').addEventListener('input', () => {
    renderLogs();
    scheduleConfigSave();
  });
  $('btn-log-clear').addEventListener('click', () => {
    proto.logs = [];
    renderLogs();
  });

  // Firmware Update controls
  const fwDrop = $('fw-dropzone');
  const fwInput = $('fw-file-input');
  fwDrop.addEventListener('click', () => fwInput.click());
  fwDrop.addEventListener('dragover', (e) => { e.preventDefault(); fwDrop.classList.add('drag'); });
  fwDrop.addEventListener('dragleave', () => fwDrop.classList.remove('drag'));
  fwDrop.addEventListener('drop', async (e) => {
    e.preventDefault();
    fwDrop.classList.remove('drag');
    const file = e.dataTransfer?.files?.[0];
    if (file) stageFirmwareFile(file.name, new Uint8Array(await file.arrayBuffer()));
  });
  fwInput.addEventListener('change', async () => {
    const file = fwInput.files?.[0];
    if (file) stageFirmwareFile(file.name, new Uint8Array(await file.arrayBuffer()));
  });
  const resolveFirmwareTargetNodeId = (rawVal) => {
    const s = String(rawVal ?? '').trim();
    if (!s) return { ok: false, error: 'Select a target Node ID (1–127) before starting a firmware update' };
    // Exact integer or "#42"
    const numMatch = s.match(/^#?(\d+)$/);
    if (numMatch) {
      const nid = Number(numMatch[1]);
      if (!Number.isInteger(nid) || nid < 1 || nid > 127) {
        return { ok: false, error: `Target Node ID ${nid} is out of valid DroneCAN range (1–127)` };
      }
      if (nid === state.localNodeId) {
        return { ok: false, error: `Target Node ID ${nid} matches the GUI local node ID` };
      }
      return { ok: true, nodeId: nid };
    }
    // Exact match by discovered node name (no fallback to 42!)
    const matches = Array.from(proto.nodes.values()).filter(
      (n) => n.name && n.name.toLowerCase() === s.toLowerCase()
    );
    if (matches.length === 1) {
      if (matches[0].nodeId === state.localNodeId) {
        return { ok: false, error: `Target node "${s}" (#${matches[0].nodeId}) matches the GUI local node ID` };
      }
      return { ok: true, nodeId: matches[0].nodeId };
    }
    return { ok: false, error: `Unknown or invalid firmware target "${s}" — pick a node ID from 1 to 127` };
  };

  $('btn-fw-start').addEventListener('click', () => {
    if (!state.stagedFw) return;
    if (transport.mode === 'disconnected' || transport.mode === 'connecting') {
      toast('Connect to a bridge before starting a firmware update', 'err');
      return;
    }
    // C4: strict target validation with zero fallback to node 42 + explicit confirmation.
    const resolved = resolveFirmwareTargetNodeId(fwTargetCombo.getValue());
    if (!resolved.ok) {
      toast(resolved.error, 'err');
      return;
    }
    const target = resolved.nodeId;
    const nodeEntry = proto.nodes.get(target);
    const nodeDesc = nodeEntry
      ? `#${target} (${nodeEntry.name || 'unnamed node'})`
      : `#${target} (WARNING: not currently seen on bus)`;
    if (typeof window !== 'undefined' && typeof window.confirm === 'function') {
      const ok = window.confirm(
        `Flash firmware "${state.stagedFw.name}" (${state.stagedFw.bytes.length} B) to node ${nodeDesc}?`
      );
      if (!ok) return;
    }
    proto.startFirmwareUpdate(target, state.stagedFw.name, state.stagedFw.bytes).catch((e) => toast(e.message, 'err'));
  });
  $('btn-fw-abort').addEventListener('click', () => proto.abortFirmwareUpdate('Aborted by user'));

  // Injector controls
  initInjectorPresets();
  selectInjectorType(state.injTypeName, state.injPart, state.injValue);

  ['inj-priority', 'inj-tid', 'inj-rate-hz'].forEach((id) => {
    $(id).addEventListener('change', () => { updateInjectorPreview(); scheduleConfigSave(); });
    $(id).addEventListener('input', () => { updateInjectorPreview(); scheduleConfigSave(); });
  });
  $('inj-mode-form').addEventListener('click', () => {
    setInjectorMode('form');
    scheduleConfigSave();
  });
  $('inj-mode-json').addEventListener('click', () => {
    setInjectorMode('json');
    scheduleConfigSave();
  });
  $('inj-json-editor').addEventListener('input', () => {
    try {
      state.injValue = JSON.parse($('inj-json-editor').value);
      updateInjectorPreview();
      scheduleConfigSave();
    } catch (err) {
      $('inj-preview-badge').textContent = 'JSON ERR';
      $('inj-wire-preview').textContent = err.message;
    }
  });
  $('btn-inj-reset-fields').addEventListener('click', () => {
    state.injValue = wasm.buildDefaultValue(state.injTypeName, state.injPart);
    renderInjectorFields();
    updateInjectorPreview();
    scheduleConfigSave();
  });
  $('btn-inj-send').addEventListener('click', () => {
    if (transmitInjectorOnce()) {
      toast(`Injected ${state.injTypeName}`, 'ok');
    }
  });
  $('btn-inj-add-periodic').addEventListener('click', () => {
    if (transport.mode === 'disconnected' || transport.mode === 'connecting') {
      toast('Connect to a bridge or Demo Bus before starting a periodic job', 'err');
      return;
    }
    const plan = buildInjectorPacketPlan();
    if (!plan.enc.ok) {
      toast(`Cannot start periodic job: ${plan.enc.error}`, 'err');
      return;
    }
    const rateHz = Math.max(0.2, Math.min(50, Number($('inj-rate-hz').value) || 1));
    const snapshot = {
      typeName: plan.typeDef.name,
      part: state.injPart,
      value: structuredClone(state.injValue),
      canfd: plan.canfd,
      srcNodeId: plan.srcNodeId,
      dstNodeId: plan.dstNodeId,
      priority: plan.priority,
    };
    const jobId = state.injNextJobId++;
    const job = {
      id: jobId,
      label: snapshot.typeName.split('.').slice(-2).join('.'),
      rateHz,
      src: snapshot.srcNodeId,
      dst: snapshot.part === 'message' ? 'All' : snapshot.dstNodeId,
      sent: 0,
      timer: null,
    };
    const fire = () => {
      // C3: Stop automatically if disconnected or bridge no longer supports FD.
      if (transport.mode === 'disconnected' || transport.mode === 'connecting' ||
          (snapshot.canfd && !bridgeSupportsCanFd())) {
        clearInterval(job.timer);
        state.injJobs.delete(jobId);
        renderPeriodicJobs();
        return;
      }
      const typeDef = wasm.resolveType(snapshot.typeName);
      const enc = wasm.encodePayload(typeDef, snapshot.part, snapshot.value, !snapshot.canfd);
      if (enc.ok) {
        const transferKind = snapshot.part === 'message' ? TRANSFER_MESSAGE
          : (snapshot.part === 'request' ? TRANSFER_REQUEST : TRANSFER_RESPONSE);
        const ok = transmitInjectorOnce({
          typeDef,
          canfd: snapshot.canfd,
          srcNodeId: snapshot.srcNodeId,
          dstNodeId: snapshot.dstNodeId,
          priority: snapshot.priority,
          tidIn: -1,
          transferKind,
          enc,
        });
        if (ok) {
          job.sent++;
          // APP-15: Mutate only the counter cell in place so Stop stays clickable at 50 Hz!
          const cell = $('inj-jobs-tbody')?.querySelector(`[data-job-sent="${jobId}"]`);
          if (cell) cell.textContent = String(job.sent);
        }
      }
    };
    job.timer = setInterval(fire, Math.round(1000 / rateHz));
    state.injJobs.set(jobId, job);
    renderPeriodicJobs();
    fire();
  });
  $('inj-jobs-tbody').addEventListener('click', (ev) => {
    const btn = ev.target.closest('button[data-stop-job]');
    if (!btn) return;
    const id = Number(btn.dataset.stopJob);
    const job = state.injJobs.get(id);
    if (job) {
      clearInterval(job.timer);
      state.injJobs.delete(id);
      renderPeriodicJobs();
    }
  });
  $('btn-inj-stop-all').addEventListener('click', () => {
    stopAllInjectorJobs();
  });

  // Capture & Replay controls
  const applyCaptureMaxFrames = () => {
    const inp = $('cap-max-frames');
    if (!inp) return;
    const beforeCount = capture.count;
    const applied = capture.setMaxFrames(inp.value);
    inp.value = String(applied);
    renderCapturePanel();
    scheduleConfigSave();
    if (capture.autoPersist) {
      capture.persist().then(() => {
        if (state.activeTab === 'capture') renderCapturePanel();
      });
    }
    const trimmed = beforeCount - capture.count;
    if (trimmed > 0) {
      toast(`Capture buffer resized to ${applied} frames (trimmed ${trimmed} oldest)`, 'info');
    }
  };
  if ($('cap-max-frames')) {
    $('cap-max-frames').addEventListener('change', applyCaptureMaxFrames);
    $('cap-max-frames').addEventListener('keydown', (ev) => {
      if (ev.key === 'Enter') applyCaptureMaxFrames();
    });
  }
  $('btn-cap-toggle').addEventListener('click', () => {
    capture.recording = !capture.recording;
    renderCapturePanel();
  });
  $('btn-cap-save-now').addEventListener('click', async () => {
    const b = await capture.persist({ force: true });
    const st = capture.getStats();
    renderCapturePanel();
    toast(`Persisted ${st.persistedFrames} frames (${fmtBytes(b)}) to IndexedDB`, 'ok');
  });
  $('btn-cap-clear').addEventListener('click', async () => {
    await capture.clear();
    renderCapturePanel();
    toast('Cleared IndexedDB capture buffer', 'ok');
  });
  $('chk-cap-auto').addEventListener('change', () => {
    capture.autoPersist = $('chk-cap-auto').checked;
    scheduleConfigSave();
  });
  ['exp-start', 'exp-end'].forEach((id) => {
    $(id).addEventListener('input', () => { renderCapturePanel(); scheduleConfigSave(); });
    $(id).addEventListener('change', () => { renderCapturePanel(); scheduleConfigSave(); });
  });
  $('btn-exp-ndjson').addEventListener('click', () => {
    const filters = getExportFilters();
    const matched = filterCapturedFrames(capture.frames, filters, wasm);
    if (!matched.length) return toast('No frames match the selected export filters', 'err');
    const text = exportCaptureNdjson(matched, { codec: 'sfwa', filters });
    downloadText(`twai-capture-${Date.now()}.ndjson`, text, 'application/x-ndjson');
    toast(`Exported ${matched.length} frames (.ndjson)`, 'ok');
  });
  $('btn-exp-json').addEventListener('click', () => {
    const filters = getExportFilters();
    const matched = filterCapturedFrames(capture.frames, filters, wasm);
    if (!matched.length) return toast('No frames match the selected export filters', 'err');
    const text = exportCaptureJson(matched, { codec: 'sfwa', filters });
    downloadText(`twai-capture-${Date.now()}.json`, text, 'application/json');
    toast(`Exported ${matched.length} frames (.json)`, 'ok');
  });

  const repDrop = $('rep-dropzone');
  const repInput = $('rep-file-input');
  const handleReplayFile = async (file) => {
    try {
      const text = await file.text();
      const parsed = parseCaptureVector(text, wasm);
      loadReplayVector(parsed.frames, parsed.meta, file.name);
      toast(`Loaded ${parsed.frames.length} replay frames from ${file.name}`, 'ok');
    } catch (err) {
      toast(`Invalid capture vector: ${err.message}`, 'err');
    }
  };
  repDrop.addEventListener('click', () => repInput.click());
  repDrop.addEventListener('dragover', (e) => { e.preventDefault(); repDrop.classList.add('drag'); });
  repDrop.addEventListener('dragleave', () => repDrop.classList.remove('drag'));
  repDrop.addEventListener('drop', (e) => {
    e.preventDefault();
    repDrop.classList.remove('drag');
    const f = e.dataTransfer?.files?.[0];
    if (f) handleReplayFile(f);
  });
  repInput.addEventListener('change', () => {
    const f = repInput.files?.[0];
    if (f) handleReplayFile(f);
  });
  $('btn-rep-from-cap').addEventListener('click', () => {
    const matched = filterCapturedFrames(capture.frames, getExportFilters(), wasm);
    if (!matched.length) return toast('No captured frames match current filter', 'err');
    loadReplayVector(matched, { format: 'twai-bridge-capture-v1', source: 'IndexedDB' }, 'Captured buffer');
    toast(`Loaded ${matched.length} frames into Replay deck`, 'ok');
  });
  $('rep-loop').addEventListener('change', () => {
    replay.loop = $('rep-loop').checked;
    scheduleConfigSave();
  });
  $('rep-scrub').addEventListener('input', () => replay.seek(Number($('rep-scrub').value)));
  $('btn-rep-play').addEventListener('click', () => replay.play());
  $('btn-rep-pause').addEventListener('click', () => replay.pause());
  $('btn-rep-step').addEventListener('click', () => replay.step());
  $('btn-rep-stop').addEventListener('click', () => replay.stop());

  // Plotter controls
  $('btn-plot-add-chart').addEventListener('click', () => {
    const chart = plotter.addChart();
    if (state.activeTab === 'plotter') {
      plotter.syncChartLayout(chart);
    }
  });
  $('btn-plot-pause').addEventListener('click', () => {
    state.plotPaused = !state.plotPaused;
    plotter.setPaused(state.plotPaused);
    $('btn-plot-pause').textContent = state.plotPaused ? 'Resume' : 'Pause';
  });
  $('btn-plot-clear').addEventListener('click', () => {
    plotter.clearAllData();
  });

  /* ---- Periodic UI Refresh, WASM Tick & LocalStorage Flush ---- */

  setInterval(() => {
    const now = Date.now();
    // H3: Tick WASM reassembler in the bridge's exact clock domain.
    wasm.tick(getBridgeClockUs());
    proto.tick(now);
    busUtil.tick(now, getActiveCanBitrate());

    while (state.fpsWindow.length && (now - state.fpsWindow[0]) > 1000) {
      state.fpsWindow.shift();
    }
    const fps = state.fpsWindow.length;
    $('meta-rxtx').textContent = `${state.rxCount} / ${state.txCount}`;
    $('meta-xfers').textContent = String(state.transferCount);
    $('meta-fps').textContent = `${fps.toFixed(1)} FPS`;
    $('meta-cap').textContent = `${capture.count} / ${capture.maxFrames}`;
    $('cnt-cap').textContent = String(capture.count);
    $('cnt-logs').textContent = String(proto.logs.length);
    $('cnt-nodes').textContent = String(Array.from(proto.nodes.values()).filter((n) => n.online).length);
    renderBusUtilization();

    if (state.dirtyMonitor && state.activeTab === 'monitor' && !state.monPointerDown) {
      state.dirtyMonitor = false;
      renderMonitor();
    }
    if ((state.dirtyNodes || state.dirtyParams) && state.activeTab === 'nodes') {
      const fp = state.dirtyParams;
      state.dirtyNodes = false;
      state.dirtyParams = false;
      renderNodes({ forceParams: fp });
    }
    if (state.dirtyBridge && state.activeTab === 'bridge') {
      state.dirtyBridge = false;
      renderBridge();
    }
    if (state.dirtyLogs && state.activeTab === 'logs') {
      state.dirtyLogs = false;
      renderLogs();
    }
    if (state.dirtyCapture && state.activeTab === 'capture') {
      state.dirtyCapture = false;
      renderCapturePanel();
    }
    if (state.dirtyPlot && state.activeTab === 'plotter') {
      state.dirtyPlot = false;
      plotter.drawAll();
    }
  }, 150);

  setInterval(() => {
    const now = Date.now();
    const recent = state.fpsWindow.filter((t) => (now - t) <= 1000).length;
    state.fpsHistory.push(recent);
    if (state.fpsHistory.length > 60) state.fpsHistory.shift();
    drawFpsSparkline();
    capture.persist().then(() => {
      if (state.activeTab === 'capture') renderCapturePanel();
    });
  }, 1000);

  document.addEventListener('visibilitychange', () => {
    if (document.visibilityState === 'hidden') {
      capture.persist();
      persistConfigNow();
    }
  });
  const handlePageUnload = () => {
    capture.persist();
    persistConfigNow();
    if (transport && transport.mode !== 'disconnected') {
      transport.disconnect();
    }
  };
  window.addEventListener('pagehide', handlePageUnload);
  window.addEventListener('beforeunload', handlePageUnload);

  // Restore saved UI configuration from localStorage (or initialize & persist defaults).
  // Bridge hardware settings are always fetched live from the connected device (H7).
  wasm.setNodeId(state.localNodeId);
  if (savedConfig) {
    applyConfig(savedConfig);
    updateConfigStorageStatus({ bytes: JSON.stringify(savedConfig).length, savedAt: savedConfig.savedAt });
  } else {
    plotter.addChart(null, { silent: true });
    renderMonitor();
    renderNodes({ forceParams: true });
    renderBridge();
    renderLogs();
    renderFirmwarePanel();
    renderCapturePanel();
    persistConfigNow();
  }
  renderBusUtilization();
  drawFpsSparkline();

  const params = new URLSearchParams(window.location.search);
  if (params.get('demo') === '1') {
    connTargetCombo.setValue(TARGET_DEMO, { silent: true });
    transport.startDemo();
  } else if (window.location.protocol === 'http:' && !isHostedHttpsOrigin()) {
    const initialTarget = parseConnectionTarget(connTargetCombo.getValue() || defaultBridgeHost());
    if (initialTarget.kind === 'ws') {
      transport.connectWebSocket(initialTarget.host);
    }
  }

  window.__TWAI_APP__ = {
    wasm, state, proto, capture, busUtil, replay, transport, plotter,
    collectCurrentConfig, applyConfig, persistConfigNow,
    combos: {
      connTargetCombo,
      fltDirCombo, fltKindCombo, fltNodeCombo, fltTypeCombo,
      cfgNodeModeCombo, cfgBitrateCombo,
      logNodeCombo, logLevelCombo, fwTargetCombo,
      injTypeCombo, injPartCombo, injSrcCombo, injDstCombo, injFormatCombo,
      expNodeMinCombo, expNodeMaxCombo, expNodeListCombo, expNodeMatchCombo, expTrafficCombo, expDtidCombo,
      repTargetCombo, repSpeedCombo,
    },
  };
}

boot().catch((err) => {
  console.error(err);
  toast(`Initialization failed: ${err.message}`, 'err');
});
