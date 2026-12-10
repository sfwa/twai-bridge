/* SFWA TWAI-Bridge Web GUI application controller. */

import {
  CaptureStore,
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
  listNumericFieldPaths,
} from './combobox.js';
import {
  DroneCanProtocolManager,
  HEALTH_LABELS,
  MODE_LABELS,
  bytesToUtf8,
  formatUptime,
} from './protocol.js';
import { BridgeTransport, defaultBridgeHost } from './transport.js';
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
const PLOT_COLORS = ['#FF8000', '#0969da', '#2ea043', '#d29922', '#cf222e', '#8250df'];
const PLOT_DASH_PATTERNS = [
  [],
  [8, 4],
  [3, 3],
  [10, 4, 2, 4],
  [10, 3, 2, 3, 2, 3],
  [4, 6],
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
  return `${(n / 1048576).toFixed(2)} MiB`;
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
    localNodeId: 127,
    bridgeStatus: null,
    activeTab: 'monitor',
    monPaused: false,
    monView: 'frames', // 'frames' | 'transfers'
    dissectorTab: 'decoded', // 'decoded' | 'encoded'
    selectedRow: null, // { kind: 'frame'|'transfer', item }
    selectedNodeId: null,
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
    dirtyBridge: false,
    dirtyLogs: false,
    dirtyCapture: false,
    dirtyPlot: false,
    stagedFw: null, // { name, bytes }
    injTypeName: 'uavcan.protocol.NodeStatus',
    injPart: 'message',
    injMode: 'form', // 'form' | 'json'
    injValue: wasm.buildDefaultValue('uavcan.protocol.NodeStatus', 'message'),
    injJobs: new Map(), // id -> { id, label, rateHz, src, dst, sent, timer }
    injNextJobId: 1,
    plotPaused: false,
    plotTraces: [], // { id, node, typeName, fieldPath, color, points: [{t, v}] }
    plotNextId: 1,
  };

  const capture = new CaptureStore();
  const restored = capture.restore(wasm);
  if (restored > 0) {
    toast(`Restored ${restored} captured frames from localStorage`, 'ok');
  }

  let transport;
  let proto;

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
    const nowUs = BigInt(Date.now()) * 1000n;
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
    for (const f of txFrames) {
      transport.sendFrame(f);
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
    }
    return txFrames;
  };

  proto = new DroneCanProtocolManager(wasm, {
    sendTransfer,
    getLocalNodeId: () => state.localNodeId,
    onUpdate: (what) => {
      if (what === 'firmware') renderFirmwarePanel();
      if (what === 'nodes' || what === 'params' || what === 'reset') {
        state.dirtyNodes = true;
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
    },
    onStateChange: (info) => updateConnectionUI(info),
    onError: (msg) => toast(msg, 'err'),
  });

  const replay = new ReplayController({
    onEmitFrame: (frame, target) => {
      const nowUs = BigInt(Date.now()) * 1000n;
      const udp = frame.udp && frame.udp.length
        ? frame.udp
        : wasm.udpPack({ canId: frame.canId, extended: frame.extended, canfd: frame.canfd, data: frame.data });
      if (target === 'tx') {
        transport.sendFrame({ ...frame, timestampUs: nowUs });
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

  /* ---- Instantiate All Searchable Comboboxes ---- */

  const fltNodeCombo = new SearchCombobox($('flt-node-combo'), {
    mode: 'multi',
    placeholder: 'All nodes…',
    ariaLabel: 'Filter by node ID or name',
    getOptions: () => getNodeOptions(),
    parseMultiValue: parseNodeMultiSet,
    formatMultiValue: formatNodeIdRanges,
    onChange: () => renderMonitor(),
  });

  const fltTypeCombo = new SearchCombobox($('flt-type-combo'), {
    mode: 'multi',
    placeholder: 'All types or search…',
    ariaLabel: 'Filter by data type ID or name',
    getOptions: () => dataTypeOptionsAll,
    formatMultiValue: formatDataTypeSelection,
    onChange: () => renderMonitor(),
  });

  const logNodeCombo = new SearchCombobox($('log-node-combo'), {
    mode: 'multi',
    placeholder: 'All nodes…',
    ariaLabel: 'Filter logs by node ID or name',
    getOptions: () => getNodeOptions(),
    parseMultiValue: parseNodeMultiSet,
    formatMultiValue: formatNodeIdRanges,
    onChange: () => renderLogs(),
  });

  const fwTargetCombo = new SearchCombobox($('fw-target-combo'), {
    mode: 'single',
    placeholder: 'Search node by ID or name…',
    ariaLabel: 'Firmware update target node ID',
    initialValue: '42',
    getOptions: () => getNodeOptions(),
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
      }
    },
  });

  const injSrcCombo = new SearchCombobox($('inj-src-combo'), {
    mode: 'single',
    placeholder: '0–127 or search…',
    ariaLabel: 'Injector source node ID',
    initialValue: '127',
    getOptions: () => getNodeOptions({ includeLocal: true, includeAnonymous: true }),
    onChange: () => updateInjectorPreview(),
  });

  const injDstCombo = new SearchCombobox($('inj-dst-combo'), {
    mode: 'single',
    placeholder: '1–127 or search…',
    ariaLabel: 'Injector destination node ID',
    initialValue: '42',
    getOptions: () => getNodeOptions(),
    onChange: () => updateInjectorPreview(),
  });

  const expNodeMinCombo = new SearchCombobox($('exp-node-min-combo'), {
    mode: 'single',
    placeholder: '0',
    ariaLabel: 'Minimum node ID',
    getOptions: () => getNodeOptions(),
    onChange: () => renderCapturePanel(),
  });

  const expNodeMaxCombo = new SearchCombobox($('exp-node-max-combo'), {
    mode: 'single',
    placeholder: '127',
    ariaLabel: 'Maximum node ID',
    getOptions: () => getNodeOptions(),
    onChange: () => renderCapturePanel(),
  });

  const expNodeListCombo = new SearchCombobox($('exp-node-list-combo'), {
    mode: 'multi',
    placeholder: 'Search or pick nodes (Shift+click range)…',
    ariaLabel: 'Specific nodes or ranges',
    getOptions: () => getNodeOptions(),
    parseMultiValue: parseNodeMultiSet,
    formatMultiValue: formatNodeIdRanges,
    onChange: () => renderCapturePanel(),
  });

  const expDtidCombo = new SearchCombobox($('exp-dtid-combo'), {
    mode: 'multi',
    placeholder: 'All types or search (Shift+click range)…',
    ariaLabel: 'Filter export by data type ID or name',
    getOptions: () => dataTypeOptionsAll,
    formatMultiValue: formatDataTypeSelection,
    onChange: () => renderCapturePanel(),
  });

  const plotNodeCombo = new SearchCombobox($('plot-node-combo'), {
    mode: 'multi',
    placeholder: 'All nodes or pick…',
    ariaLabel: 'Plotter nodes',
    getOptions: () => getNodeOptions(),
    parseMultiValue: parseNodeMultiSet,
    formatMultiValue: formatNodeIdRanges,
  });

  const defaultPlotType = wasm.resolveType('uavcan.equipment.air_data.RawAirData')
    ? 'uavcan.equipment.air_data.RawAirData'
    : (dataTypeOptionsMessages[0]?.value || '');

  const getValidPlotFieldOptions = () => {
    const tName = plotTypeCombo ? plotTypeCombo.getValue() : defaultPlotType;
    return listNumericFieldPaths(wasm, tName, 'message').map((p) => ({
      value: p.path,
      label: p.path,
      badge: p.typeLabel,
      searchText: `${p.path} ${p.typeLabel}`,
    }));
  };

  let plotFieldCombo;
  const plotTypeCombo = new SearchCombobox($('plot-type-combo'), {
    mode: 'single',
    strict: true,
    placeholder: 'Search message type by ID or name…',
    ariaLabel: 'Plotter data type',
    initialValue: defaultPlotType,
    getOptions: () => dataTypeOptionsMessages,
    onChange: () => {
      if (plotFieldCombo) {
        const opts = getValidPlotFieldOptions();
        plotFieldCombo.setValue(opts[0]?.value || '', { silent: true });
        plotFieldCombo.refresh();
      }
    },
  });

  const initialPlotFieldOpts = getValidPlotFieldOptions();
  const initialPlotField = initialPlotFieldOpts.some((o) => o.value === 'differential_pressure')
    ? 'differential_pressure'
    : (initialPlotFieldOpts[0]?.value || '');

  plotFieldCombo = new SearchCombobox($('plot-field-combo'), {
    mode: 'single',
    strict: true,
    placeholder: 'Select valid field path…',
    ariaLabel: 'Plotter field path',
    initialValue: initialPlotField,
    getOptions: getValidPlotFieldOptions,
  });

  const nodeCombos = [
    fltNodeCombo, logNodeCombo, fwTargetCombo, injSrcCombo, injDstCombo,
    expNodeMinCombo, expNodeMaxCombo, expNodeListCombo, plotNodeCombo,
  ];

  function ingestFrame(frame, { fromTx = false, fromReplay = false } = {}) {
    if (fromTx) state.txCount++;
    else state.rxCount++;
    state.fpsWindow.push(Date.now());

    const idInfo = decodeCanId(frame.canId);
    const typeDef = wasm.lookupByTransfer(idInfo.transferKind, idInfo.dtid);
    const tail = frame.data.length ? decodeTailByte(frame.data[frame.data.length - 1]) : null;
    const frameItem = {
      seq: state.rxCount + state.txCount,
      timestampUs: frame.timestampUs,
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

    const { transfers } = wasm.rxFrame(frame);
    const chosen = transfers.length ? transfers[transfers.length - 1] : null;

    if (chosen) {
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
        proto.onDecodedTransfer(chosen, dec, Date.now());
        if (fromTx) {
          transport.notifyDemoTransfer(chosen, dec);
        }
        recordPlotPoints(chosen, dec);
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

  function updateConnectionUI({ mode, host }) {
    const pill = $('conn-pill');
    const labels = {
      disconnected: ['disconnected', 'pill-skip'],
      connecting: ['connecting…', 'pill-warn'],
      connected: [`ws://${host}`, 'pill-pass'],
      demo: ['demo bus', 'pill-accent'],
      offline: ['offline', 'pill-info'],
    };
    const [text, cls] = labels[mode] || [mode, 'pill-skip'];
    pill.textContent = text;
    pill.className = `pill ${cls}`;
    $('btn-disconnect').disabled = mode === 'disconnected';
  }

  function syncBridgeStatusUI(st) {
    if (!st) return;
    if (st.udp_mcast) $('meta-udp').textContent = st.udp_mcast;
    $('meta-mode').textContent = `${st.node_mode || 'allocator'} (#${st.node_id ?? '?'})`;
    if (st.hardware) $('bridge-hw-pill').textContent = st.hardware;
    if (st.node_mode) $('cfg-node-mode').value = st.node_mode;
    if (st.static_node_id !== undefined) $('cfg-static-id').value = st.static_node_id;
    if (st.preferred_node_id !== undefined) $('cfg-pref-id').value = st.preferred_node_id;
    if (st.allocator_min_id !== undefined) $('cfg-alloc-min').value = st.allocator_min_id;
    if (st.allocator_max_id !== undefined) $('cfg-alloc-max').value = st.allocator_max_id;
    if (st.can_bitrate !== undefined) $('cfg-bitrate').value = String(st.can_bitrate);
    if (Array.isArray(st.allocations)) {
      for (const a of st.allocations) {
        if (a.node_id && a.unique_id) proto.allocations.set(Number(a.node_id), String(a.unique_id));
      }
      state.dirtyBridge = true;
    }
  }

  /* ---- Tab 1: Bus Monitor & Dissector ---- */

  function getMonitorFilters() {
    return {
      dir: $('flt-dir').value,
      kind: $('flt-kind').value,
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
      tbody.innerHTML = rows || '<tr><td colspan="9" class="muted" style="text-align:center;padding:20px">No CAN frames yet. Connect to a bridge or click <strong>Demo Bus</strong>.</td></tr>';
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

  function renderNodes() {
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

      $('params-tbody').innerHTML = node.params.map((p) => {
        const inputHtml = p.type === 'boolean'
          ? `<select class="mono" data-param-in="${esc(p.name)}"><option value="true"${p.value ? ' selected' : ''}>true</option><option value="false"${!p.value ? ' selected' : ''}>false</option></select>`
          : `<input type="${p.type === 'string' ? 'text' : 'number'}" step="any" class="mono" style="width:110px" data-param-in="${esc(p.name)}" value="${esc(p.value)}">`;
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
      }).join('') || `<tr><td colspan="8" class="muted" style="text-align:center;padding:12px">${node.paramsLoading ? 'Fetching parameters…' : 'Click Fetch All to query parameters.'}</td></tr>`;
    }

    for (const c of nodeCombos) c.refresh();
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
    const minLvl = Number($('log-level-filter').value) || 0;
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
    });
  }

  function selectInjectorType(typeName, partOverride = null, valOverride = null) {
    const t = wasm.resolveType(typeName);
    if (!t) return;
    state.injTypeName = t.name;
    if (injTypeCombo.getValue() !== t.name) {
      injTypeCombo.setValue(t.name, { silent: true });
    }

    const partSel = $('inj-part');
    if (t.kind === 'message') {
      partSel.innerHTML = '<option value="message">Broadcast Message</option>';
      state.injPart = 'message';
    } else {
      partSel.innerHTML = '<option value="request">Service Request</option><option value="response">Service Response</option>';
      state.injPart = partOverride === 'response' ? 'response' : 'request';
    }
    partSel.value = state.injPart;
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
        });
        return cb;
      }
      const ctable = tDef.constants?.[partKey];
      const prefix = field.name ? field.name.toUpperCase() + '_' : '';
      const enumEntries = ctable && prefix
        ? Object.entries(ctable).filter(([k]) => k.startsWith(prefix))
        : [];
      if (enumEntries.length > 0 && field.code !== 'float') {
        const wrap = document.createElement('div');
        wrap.style.display = 'flex';
        wrap.style.gap = '6px';
        const sel = document.createElement('select');
        sel.className = 'mono';
        sel.style.flex = '1';
        for (const [k, v] of enumEntries) {
          const opt = document.createElement('option');
          opt.value = String(v);
          opt.textContent = `${v} · ${k}`;
          sel.appendChild(opt);
        }
        const customOpt = document.createElement('option');
        customOpt.value = '__custom__';
        customOpt.textContent = 'custom…';
        sel.appendChild(customOpt);
        const inp = document.createElement('input');
        inp.type = 'text';
        inp.className = 'mono';
        inp.style.width = '90px';
        inp.value = String(curVal ?? 0);
        sel.value = enumEntries.some(([, v]) => String(v) === String(curVal)) ? String(curVal) : '__custom__';
        sel.addEventListener('change', () => {
          if (sel.value !== '__custom__') {
            inp.value = sel.value;
            setValueAtPath(state.injValue, path, Number(sel.value));
            syncJsonAndPreview();
          }
        });
        inp.addEventListener('input', () => {
          const num = /^-?\d+$/.test(inp.value.trim()) ? Number(inp.value.trim()) : inp.value.trim();
          setValueAtPath(state.injValue, path, num);
          syncJsonAndPreview();
        });
        wrap.append(sel, inp);
        return wrap;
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
        const sel = document.createElement('select');
        sel.className = 'mono';
        for (const f of fields) {
          const opt = document.createElement('option');
          opt.value = f.name;
          opt.textContent = f.name;
          if (f.name === activeName) opt.selected = true;
          sel.appendChild(opt);
        }
        sel.addEventListener('change', () => {
          const chosen = fields.find((f) => f.name === sel.value);
          const fresh = {};
          fresh[chosen.name] = chosen.arrayMode === 'dynamic' ? []
            : (chosen.code === 'struct' ? wasm.buildDefaultValue(chosen.nestedType, 'message') : 0);
          if (path.length === 0) state.injValue = fresh;
          else setValueAtPath(state.injValue, path, fresh);
          renderInjectorFields();
          updateInjectorPreview();
        });
        row.appendChild(sel);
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

  function buildInjectorPacketPlan() {
    const typeDef = wasm.resolveType(state.injTypeName);
    const canfd = $('inj-format').value === 'fd';
    const srcNodeId = (parseInt(injSrcCombo.getValue(), 10) || 0) & 0x7F;
    const dstNodeId = (parseInt(injDstCombo.getValue(), 10) || 0) & 0x7F;
    const priority = Number($('inj-priority').value) & 0x1F;
    const tidIn = Number($('inj-tid').value);
    const transferKind = state.injPart === 'message' ? TRANSFER_MESSAGE
      : (state.injPart === 'request' ? TRANSFER_REQUEST : TRANSFER_RESPONSE);
    const enc = wasm.encodePayload(typeDef, state.injPart, state.injValue, !canfd);
    return { typeDef, canfd, srcNodeId, dstNodeId, priority, tidIn, transferKind, enc };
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
    const plan = overridePlan || buildInjectorPacketPlan();
    if (!plan.enc.ok) {
      toast(`Cannot transmit: ${plan.enc.error}`, 'err');
      return false;
    }
    const tid = plan.tidIn >= 0 ? plan.tidIn : proto.nextTid(`inj:${plan.transferKind}:${plan.typeDef.dtid}:${plan.srcNodeId}:${plan.dstNodeId}`);
    try {
      sendTransfer({
        type: plan.typeDef,
        transferKind: plan.transferKind,
        srcNodeId: plan.srcNodeId,
        dstNodeId: plan.dstNodeId,
        priority: plan.priority,
        transferId: tid,
        canfd: plan.canfd,
        payload: plan.enc.payload,
      });
      return true;
    } catch (err) {
      toast(`TX failed: ${err.message}`, 'err');
      return false;
    }
  }

  function renderPeriodicJobs() {
    const jobs = Array.from(state.injJobs.values());
    $('cnt-jobs').textContent = String(jobs.length);
    $('inj-jobs-tbody').innerHTML = jobs.map((j) =>
      `<tr><td class="mono">${esc(j.label)}</td><td class="mono">${j.rateHz} Hz</td><td class="mono">${j.src}→${j.dst}</td><td class="mono">${j.sent}</td><td><button class="btn btn-sm btn-danger" data-stop-job="${j.id}">Stop</button></td></tr>`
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
      nodeMatch: $('exp-node-match').value,
      trafficType: $('exp-traffic').value,
      dtidSet: expDtidCombo.getSelectedSet(),
      dtidAll: expDtidCombo.isAllSelected(),
      dtidQuery: expDtidCombo.getValue().trim(),
    };
  }

  function renderCapturePanel() {
    const st = capture.getStats();
    $('cnt-cap').textContent = String(st.frameCount);
    $('meta-cap').textContent = `${st.frameCount} frames`;
    $('cap-stat-frames').textContent = `${st.frameCount} / ${st.maxFrames}`;
    $('cap-stat-dur').textContent = `${st.durationSec.toFixed(2)} s`;
    $('cap-stat-bytes').textContent = `${fmtBytes(st.persistedBytes)} / ${fmtBytes(st.budgetBytes)}`;
    $('cap-rec-pill').textContent = capture.recording ? 'recording' : 'paused';
    $('cap-rec-pill').className = `pill ${capture.recording ? 'pill-pass' : 'pill-warn'}`;
    $('btn-cap-toggle').textContent = capture.recording ? 'Pause Recording' : 'Resume Recording';

    const matched = filterCapturedFrames(capture.frames, getExportFilters(), wasm);
    $('exp-match-count').textContent = String(matched.length);
  }

  function loadReplayVector(frames, meta, label) {
    replay.load(frames, meta);
    $('rep-file-meta').textContent = `${label} · ${frames.length} frames loaded`;
    const durSec = frames.length >= 2 ? Number((frames[frames.length - 1].relUs ?? 0n) - (frames[0].relUs ?? 0n)) / 1e6 : 0;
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

  /* ---- Tab 8: Real-Time Plotter ---- */

  function addPlotTrace(nodeSpec, typeName, fieldPath) {
    const validPaths = listNumericFieldPaths(wasm, typeName, 'message');
    if (!validPaths.some((p) => p.path === fieldPath)) {
      toast(`"${fieldPath}" is not a valid field path for ${typeName}`, 'err');
      return false;
    }
    const rawNode = String(nodeSpec || '').trim();
    const parsedNodes = (!rawNode || rawNode === '*' || rawNode.toLowerCase() === 'all')
      ? null
      : parseNodeFilter(rawNode);
    const id = state.plotNextId++;
    const color = PLOT_COLORS[(id - 1) % PLOT_COLORS.length];
    const series = new Map();
    if (parsedNodes) {
      const sorted = Array.from(parsedNodes).sort((a, b) => a - b);
      sorted.forEach((nid, idx) => {
        series.set(nid, { nodeId: nid, dashIdx: idx, points: [], lastVal: null });
      });
    }
    state.plotTraces.push({
      id,
      nodes: parsedNodes, // null = all nodes
      nodeLabel: parsedNodes ? formatNodeIdRanges(parsedNodes) : 'all',
      typeName,
      fieldPath,
      color,
      series,
    });
    renderPlotLegend();
    state.dirtyPlot = true;
    return true;
  }

  function recordPlotPoints(transfer, decoded) {
    if (state.plotPaused || !state.plotTraces.length) return;
    const nowSec = performance.now() / 1000;
    for (const tr of state.plotTraces) {
      if (tr.typeName !== decoded.type.name) continue;
      if (tr.nodes !== null && !tr.nodes.has(transfer.source)) continue;
      const v = getFieldByPath(decoded.value, tr.fieldPath);
      if (v === undefined) continue;
      let s = tr.series.get(transfer.source);
      if (!s) {
        s = { nodeId: transfer.source, dashIdx: tr.series.size, points: [], lastVal: null };
        tr.series.set(transfer.source, s);
      }
      s.points.push({ t: nowSec, v });
      s.lastVal = v;
      if (s.points.length > 600) s.points.shift();
      state.dirtyPlot = true;
    }
  }

  function dashSwatchSvg(color, dashIdx) {
    const dash = PLOT_DASH_PATTERNS[dashIdx % PLOT_DASH_PATTERNS.length];
    const da = dash.length ? ` stroke-dasharray="${dash.join(',')}"` : '';
    return `<svg width="24" height="8" viewBox="0 0 24 8" aria-hidden="true" style="flex:0 0 auto">` +
      `<line x1="0" y1="4" x2="24" y2="4" stroke="${color}" stroke-width="2.2"${da}/></svg>`;
  }

  function renderPlotLegend() {
    $('cnt-plot').textContent = String(state.plotTraces.length);
    const items = [];
    for (const tr of state.plotTraces) {
      const shortType = tr.typeName.split('.').slice(-2).join('.');
      const seriesList = Array.from(tr.series.values()).sort((a, b) => a.nodeId - b.nodeId);
      if (!seriesList.length) {
        items.push(
          `<span class="pill" style="background:var(--surface);border:1px solid var(--border);color:var(--ink)">` +
          `${dashSwatchSvg(tr.color, 0)} ` +
          `[${esc(tr.nodeLabel)}] ${esc(shortType)}.${esc(tr.fieldPath)} ` +
          `<button class="btn btn-sm" style="height:18px;padding:0 5px;border:0;background:transparent" data-rm-trace="${tr.id}">×</button></span>`
        );
      } else {
        const nodeParts = seriesList.map((s) =>
          `<span style="display:inline-flex;align-items:center;gap:4px">${dashSwatchSvg(tr.color, s.dashIdx)}` +
          `#${s.nodeId}${s.lastVal !== null ? `=<strong>${Number(s.lastVal.toPrecision(5))}</strong>` : ''}</span>`
        ).join('<span class="muted"> · </span>');
        items.push(
          `<span class="pill" style="background:var(--surface);border:1px solid var(--border);color:var(--ink);gap:6px">` +
          `<span>${esc(shortType)}.${esc(tr.fieldPath)}:</span> ${nodeParts} ` +
          `<button class="btn btn-sm" style="height:18px;padding:0 5px;border:0;background:transparent" data-rm-trace="${tr.id}">×</button></span>`
        );
      }
    }
    $('plot-legend').innerHTML = items.join('') ||
      '<span class="muted" style="font-size:12px">Select nodes, a data type, and a valid field path, then click <strong>Add Trace</strong>.</span>';
  }

  function drawPlotCanvas() {
    const canvas = $('plot-canvas');
    if (!canvas) return;
    const ctx = canvas.getContext('2d');
    const W = canvas.width;
    const H = canvas.height;
    ctx.clearRect(0, 0, W, H);

    const style = getComputedStyle(document.documentElement);
    const borderCol = style.getPropertyValue('--border').trim() || '#2f373f';
    const mutedCol = style.getPropertyValue('--muted').trim() || '#9aa5b1';

    const pad = { l: 64, r: 18, t: 16, b: 28 };
    const pw = W - pad.l - pad.r;
    const ph = H - pad.t - pad.b;

    const allPts = [];
    for (const tr of state.plotTraces) {
      for (const s of tr.series.values()) {
        for (const p of s.points) allPts.push(p);
      }
    }
    if (allPts.length < 2) {
      ctx.fillStyle = mutedCol;
      ctx.font = '13px monospace';
      ctx.fillText('Waiting for numeric samples…', pad.l + 12, H / 2);
      return;
    }
    let tMin = Infinity;
    let tMax = -Infinity;
    let vMin = Infinity;
    let vMax = -Infinity;
    for (const p of allPts) {
      if (p.t < tMin) tMin = p.t;
      if (p.t > tMax) tMax = p.t;
      if (p.v < vMin) vMin = p.v;
      if (p.v > vMax) vMax = p.v;
    }
    if (tMax - tMin < 1) tMin = tMax - 1;
    if (vMax - vMin < 1e-6) { vMin -= 1; vMax += 1; }
    const vPad = (vMax - vMin) * 0.08;
    vMin -= vPad;
    vMax += vPad;

    ctx.strokeStyle = borderCol;
    ctx.lineWidth = 1;
    ctx.setLineDash([]);
    ctx.fillStyle = mutedCol;
    ctx.font = '11px monospace';
    for (let i = 0; i <= 4; i++) {
      const y = pad.t + (ph * i) / 4;
      const val = vMax - ((vMax - vMin) * i) / 4;
      ctx.beginPath();
      ctx.moveTo(pad.l, y);
      ctx.lineTo(W - pad.r, y);
      ctx.stroke();
      ctx.fillText(val.toPrecision(5), 6, y + 4);
    }

    for (const tr of state.plotTraces) {
      const seriesList = Array.from(tr.series.values()).sort((a, b) => a.nodeId - b.nodeId);
      for (const s of seriesList) {
        if (s.points.length < 2) continue;
        ctx.strokeStyle = tr.color;
        ctx.lineWidth = 2;
        ctx.setLineDash(PLOT_DASH_PATTERNS[s.dashIdx % PLOT_DASH_PATTERNS.length]);
        ctx.beginPath();
        s.points.forEach((p, i) => {
          const x = pad.l + ((p.t - tMin) / (tMax - tMin)) * pw;
          const y = pad.t + (1 - (p.v - vMin) / (vMax - vMin)) * ph;
          if (i === 0) ctx.moveTo(x, y);
          else ctx.lineTo(x, y);
        });
        ctx.stroke();
      }
    }
    ctx.setLineDash([]);
    renderPlotLegend();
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

  $('bridge-host').value = defaultBridgeHost();

  $('btn-connect').addEventListener('click', () => transport.connectWebSocket($('bridge-host').value));
  $('btn-demo').addEventListener('click', () => {
    transport.startDemo();
    toast('Demo DroneCAN bus running in WASM (nodes #18, #42, #51)', 'ok');
  });
  $('btn-disconnect').addEventListener('click', () => transport.disconnect());

  $('gui-node-id').addEventListener('change', () => {
    const v = Math.max(0, Math.min(127, parseInt($('gui-node-id').value, 10) || 0));
    state.localNodeId = v;
    $('gui-node-id').value = String(v);
    wasm.setNodeId(v);
    renderFirmwarePanel();
  });

  if (window.matchMedia) {
    window.matchMedia('(prefers-color-scheme: dark)').addEventListener('change', () => drawPlotCanvas());
  }

  // Tabs
  document.querySelectorAll('.tab-btn').forEach((btn) => {
    btn.addEventListener('click', () => {
      state.activeTab = btn.dataset.tab;
      document.querySelectorAll('.tab-btn').forEach((b) => b.classList.toggle('active', b === btn));
      document.querySelectorAll('.tab-panel').forEach((p) => p.classList.toggle('active', p.id === `tab-${state.activeTab}`));
      if (state.activeTab === 'nodes') renderNodes();
      if (state.activeTab === 'bridge') renderBridge();
      if (state.activeTab === 'logs') renderLogs();
      if (state.activeTab === 'capture') renderCapturePanel();
      if (state.activeTab === 'plotter') drawPlotCanvas();
      if (state.activeTab === 'firmware') renderFirmwarePanel();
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
  });
  $('view-transfers').addEventListener('click', () => {
    state.monView = 'transfers';
    $('view-transfers').classList.add('active');
    $('view-frames').classList.remove('active');
    renderMonitor();
  });
  ['flt-dir', 'flt-kind'].forEach((id) => {
    $(id).addEventListener('change', renderMonitor);
  });

  $('chk-autoscroll').addEventListener('change', () => {
    if ($('chk-autoscroll').checked) {
      scrollMonitorToBottom();
    }
  });

  $('mon-table-wrap').addEventListener('scroll', () => {
    if (state.autoScrolling || !$('chk-autoscroll').checked) return;
    const wrap = $('mon-table-wrap');
    const distFromBottom = wrap.scrollHeight - wrap.scrollTop - wrap.clientHeight;
    if (distFromBottom > 12) {
      $('chk-autoscroll').checked = false;
    }
  });

  $('mon-tbody').addEventListener('click', (ev) => {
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
  });

  const setDissectorTab = (t) => {
    state.dissectorTab = t;
    $('disp-decoded').classList.toggle('active', t === 'decoded');
    $('disp-encoded').classList.toggle('active', t === 'encoded');
    renderDissector();
  };
  $('disp-decoded').addEventListener('click', () => setDissectorTab('decoded'));
  $('disp-encoded').addEventListener('click', () => setDissectorTab('encoded'));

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
    renderNodes();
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
    const inp = $('params-tbody').querySelector(`[data-param-in="${CSS.escape(name)}"]`);
    if (!inp) return;
    const res = await proto.setParam(state.selectedNodeId, name, type, inp.value);
    toast(res ? `Set ${name} = ${res.value}` : `Failed to set ${name}`, res ? 'ok' : 'err');
  });

  // Bridge controls
  $('btn-apply-cfg').addEventListener('click', () => {
    const cfg = {
      type: 'set_config',
      node_mode: $('cfg-node-mode').value,
      static_node_id: Number($('cfg-static-id').value) || 127,
      preferred_node_id: Number($('cfg-pref-id').value) || 0,
      allocator_min_id: Number($('cfg-alloc-min').value) || 1,
      allocator_max_id: Number($('cfg-alloc-max').value) || 125,
      can_bitrate: Number($('cfg-bitrate').value) || 1000000,
    };
    const sent = transport.sendControl(cfg);
    toast(sent ? `Applied bridge config (${cfg.node_mode})` : 'Connect to bridge or Demo Bus to apply config', sent ? 'ok' : 'err');
  });

  // Log Messages controls
  $('log-level-filter').addEventListener('change', renderLogs);
  $('log-text-filter').addEventListener('input', renderLogs);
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
  $('btn-fw-start').addEventListener('click', () => {
    if (!state.stagedFw) return;
    const target = parseInt(fwTargetCombo.getValue(), 10) || 42;
    proto.startFirmwareUpdate(target, state.stagedFw.name, state.stagedFw.bytes).catch((e) => toast(e.message, 'err'));
  });
  $('btn-fw-abort').addEventListener('click', () => proto.abortFirmwareUpdate('Aborted by user'));

  // Injector controls
  initInjectorPresets();
  selectInjectorType(state.injTypeName, state.injPart, state.injValue);

  $('inj-part').addEventListener('change', () => {
    state.injPart = $('inj-part').value;
    injDstCombo.setDisabled(state.injPart === 'message');
    state.injValue = wasm.buildDefaultValue(state.injTypeName, state.injPart);
    renderInjectorFields();
    updateInjectorPreview();
  });
  ['inj-priority', 'inj-format', 'inj-tid'].forEach((id) => {
    $(id).addEventListener('change', updateInjectorPreview);
    $(id).addEventListener('input', updateInjectorPreview);
  });
  $('inj-mode-form').addEventListener('click', () => {
    state.injMode = 'form';
    $('inj-mode-form').classList.add('active');
    $('inj-mode-json').classList.remove('active');
    $('inj-form-container').style.display = 'flex';
    $('inj-json-editor').style.display = 'none';
    renderInjectorFields();
  });
  $('inj-mode-json').addEventListener('click', () => {
    state.injMode = 'json';
    $('inj-mode-json').classList.add('active');
    $('inj-mode-form').classList.remove('active');
    $('inj-form-container').style.display = 'none';
    $('inj-json-editor').style.display = 'block';
    $('inj-json-editor').value = JSON.stringify(state.injValue, null, 2);
  });
  $('inj-json-editor').addEventListener('input', () => {
    try {
      state.injValue = JSON.parse($('inj-json-editor').value);
      updateInjectorPreview();
    } catch (err) {
      $('inj-preview-badge').textContent = 'JSON ERR';
      $('inj-wire-preview').textContent = err.message;
    }
  });
  $('btn-inj-reset-fields').addEventListener('click', () => {
    state.injValue = wasm.buildDefaultValue(state.injTypeName, state.injPart);
    renderInjectorFields();
    updateInjectorPreview();
  });
  $('btn-inj-send').addEventListener('click', () => {
    if (transmitInjectorOnce()) {
      toast(`Injected ${state.injTypeName}`, 'ok');
    }
  });
  $('btn-inj-add-periodic').addEventListener('click', () => {
    const rateHz = Math.max(0.2, Math.min(50, Number($('inj-rate-hz').value) || 1));
    const snapshot = {
      typeName: state.injTypeName,
      part: state.injPart,
      value: structuredClone(state.injValue),
      canfd: $('inj-format').value === 'fd',
      srcNodeId: (parseInt(injSrcCombo.getValue(), 10) || 0) & 0x7F,
      dstNodeId: (parseInt(injDstCombo.getValue(), 10) || 0) & 0x7F,
      priority: Number($('inj-priority').value) & 0x1F,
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
      const typeDef = wasm.resolveType(snapshot.typeName);
      const enc = wasm.encodePayload(typeDef, snapshot.part, snapshot.value, !snapshot.canfd);
      if (enc.ok) {
        const transferKind = snapshot.part === 'message' ? TRANSFER_MESSAGE
          : (snapshot.part === 'request' ? TRANSFER_REQUEST : TRANSFER_RESPONSE);
        transmitInjectorOnce({
          typeDef,
          canfd: snapshot.canfd,
          srcNodeId: snapshot.srcNodeId,
          dstNodeId: snapshot.dstNodeId,
          priority: snapshot.priority,
          tidIn: -1,
          transferKind,
          enc,
        });
        job.sent++;
        if (state.activeTab === 'injector') renderPeriodicJobs();
      }
    };
    job.timer = setInterval(fire, Math.round(1000 / rateHz));
    state.injJobs.set(jobId, job);
    fire();
    renderPeriodicJobs();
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
    for (const j of state.injJobs.values()) clearInterval(j.timer);
    state.injJobs.clear();
    renderPeriodicJobs();
  });

  // Capture & Replay controls
  $('btn-cap-toggle').addEventListener('click', () => {
    capture.recording = !capture.recording;
    renderCapturePanel();
  });
  $('btn-cap-save-now').addEventListener('click', () => {
    const b = capture.persist('sfwa');
    renderCapturePanel();
    toast(`Persisted ${capture.frames.length} frames (${fmtBytes(b)}) to localStorage`, 'ok');
  });
  $('btn-cap-clear').addEventListener('click', () => {
    capture.clear();
    renderCapturePanel();
    toast('Cleared localStorage capture buffer', 'ok');
  });
  $('chk-cap-auto').addEventListener('change', () => {
    capture.autoPersist = $('chk-cap-auto').checked;
  });
  ['exp-start', 'exp-end', 'exp-node-match', 'exp-traffic'].forEach((id) => {
    $(id).addEventListener('input', renderCapturePanel);
    $(id).addEventListener('change', renderCapturePanel);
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
    loadReplayVector(matched, { format: 'twai-bridge-capture-v1', source: 'localStorage' }, 'Captured buffer');
    toast(`Loaded ${matched.length} frames into Replay deck`, 'ok');
  });
  $('rep-target').addEventListener('change', () => { replay.target = $('rep-target').value; });
  $('rep-speed').addEventListener('change', () => { replay.speed = Number($('rep-speed').value); });
  $('rep-loop').addEventListener('change', () => { replay.loop = $('rep-loop').checked; });
  $('rep-scrub').addEventListener('input', () => replay.seek(Number($('rep-scrub').value)));
  $('btn-rep-play').addEventListener('click', () => replay.play());
  $('btn-rep-pause').addEventListener('click', () => replay.pause());
  $('btn-rep-step').addEventListener('click', () => replay.step());
  $('btn-rep-stop').addEventListener('click', () => replay.stop());

  // Plotter controls
  $('btn-plot-add').addEventListener('click', () => {
    if (addPlotTrace(plotNodeCombo.getValue(), plotTypeCombo.getValue(), plotFieldCombo.getValue())) {
      drawPlotCanvas();
    }
  });
  $('btn-plot-pause').addEventListener('click', () => {
    state.plotPaused = !state.plotPaused;
    $('btn-plot-pause').textContent = state.plotPaused ? 'Resume' : 'Pause';
  });
  $('btn-plot-clear').addEventListener('click', () => {
    for (const tr of state.plotTraces) {
      for (const s of tr.series.values()) {
        s.points = [];
        s.lastVal = null;
      }
    }
    renderPlotLegend();
    drawPlotCanvas();
  });
  $('plot-legend').addEventListener('click', (ev) => {
    const btn = ev.target.closest('button[data-rm-trace]');
    if (!btn) return;
    const id = Number(btn.dataset.rmTrace);
    state.plotTraces = state.plotTraces.filter((t) => t.id !== id);
    renderPlotLegend();
    drawPlotCanvas();
  });

  /* ---- Periodic UI Refresh, WASM Tick & LocalStorage Flush ---- */

  setInterval(() => {
    const now = Date.now();
    wasm.tick(now * 1000);
    proto.tick(now);

    while (state.fpsWindow.length && (now - state.fpsWindow[0]) > 1000) {
      state.fpsWindow.shift();
    }
    const fps = state.fpsWindow.length;
    $('meta-rxtx').textContent = `${state.rxCount} / ${state.txCount}`;
    $('meta-xfers').textContent = String(state.transferCount);
    $('meta-fps').textContent = `${fps.toFixed(1)} FPS`;
    $('meta-cap').textContent = `${capture.frames.length} frames`;
    $('cnt-cap').textContent = String(capture.frames.length);
    $('cnt-logs').textContent = String(proto.logs.length);
    $('cnt-nodes').textContent = String(Array.from(proto.nodes.values()).filter((n) => n.online).length);

    if (state.dirtyMonitor && state.activeTab === 'monitor') {
      state.dirtyMonitor = false;
      renderMonitor();
    }
    if (state.dirtyNodes && state.activeTab === 'nodes') {
      state.dirtyNodes = false;
      renderNodes();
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
      drawPlotCanvas();
    }
  }, 150);

  setInterval(() => {
    const now = Date.now();
    const recent = state.fpsWindow.filter((t) => (now - t) <= 1000).length;
    state.fpsHistory.push(recent);
    if (state.fpsHistory.length > 60) state.fpsHistory.shift();
    drawFpsSparkline();
    capture.persist('sfwa');
    if (state.activeTab === 'capture') renderCapturePanel();
  }, 1000);

  window.addEventListener('beforeunload', () => {
    capture.persist('sfwa');
  });

  // Initial renders
  renderMonitor();
  renderNodes();
  renderBridge();
  renderLogs();
  renderFirmwarePanel();
  renderCapturePanel();
  renderPlotLegend();
  drawFpsSparkline();

  const params = new URLSearchParams(window.location.search);
  if (params.get('demo') === '1') {
    transport.startDemo();
  } else if (/^https?:$/.test(window.location.protocol)) {
    transport.connectWebSocket(defaultBridgeHost());
  }

  window.__TWAI_APP__ = {
    wasm, state, proto, capture, replay, transport,
    combos: {
      fltNodeCombo, fltTypeCombo, logNodeCombo, fwTargetCombo,
      injTypeCombo, injSrcCombo, injDstCombo,
      expNodeMinCombo, expNodeMaxCombo, expNodeListCombo, expDtidCombo,
      plotNodeCombo, plotTypeCombo, plotFieldCombo,
    },
  };
}

boot().catch((err) => {
  console.error(err);
  toast(`Initialization failed: ${err.message}`, 'err');
});
