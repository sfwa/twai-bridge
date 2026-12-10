/* UI & Bridge configuration persistence (localStorage + JSON export/import). */

import {
  DEFAULT_MAX_FRAMES,
  MAX_MAX_FRAMES,
  MIN_MAX_FRAMES,
} from './capture.js';

export const CONFIG_FORMAT = 'twai-bridge-config-v1';
export const CONFIG_STORAGE_KEY = 'twai_bridge_config_v1';
export const CONFIG_SCHEMA_VERSION = 2;

const VALID_TABS = new Set(['monitor', 'nodes', 'bridge', 'logs', 'firmware', 'injector', 'capture', 'plotter']);
const VALID_BRIDGE_MODES = new Set(['allocator', 'static', 'dynamic']);
const VALID_BITRATES = new Set([0, 1000000, 500000, 250000, 125000]);
export const SAFE_HEX_COLOR_RE = /^#[0-9a-fA-F]{6}$/;

const BRIDGE_KEYS = [
  'node_mode',
  'static_node_id',
  'preferred_node_id',
  'allocator_min_id',
  'allocator_max_id',
  'can_bitrate',
  'wifi_ssid',
  'wifi_password',
];

function clampInt(val, min, max, fallback) {
  const n = Number(val);
  if (!Number.isFinite(n)) return fallback;
  return Math.max(min, Math.min(max, Math.trunc(n)));
}

function normalizeScale(raw) {
  const mode = raw?.mode === 'fixed' ? 'fixed' : 'auto';
  const min = raw?.min === '' || raw?.min === null || raw?.min === undefined || !Number.isFinite(Number(raw.min))
    ? null
    : Number(raw.min);
  const max = raw?.max === '' || raw?.max === null || raw?.max === undefined || !Number.isFinite(Number(raw.max))
    ? null
    : Number(raw.max);
  return { mode, min, max };
}

export function sanitizeHexColor(raw) {
  if (typeof raw !== 'string') return null;
  const trimmed = raw.trim();
  return SAFE_HEX_COLOR_RE.test(trimmed) ? trimmed : null;
}

export function normalizeConfig(raw) {
  if (!raw || typeof raw !== 'object' || Array.isArray(raw)) {
    throw new Error('Configuration must be a JSON object');
  }
  const conn = raw.connection && typeof raw.connection === 'object' ? raw.connection : {};
  const hasBridge = Boolean(raw.bridge && typeof raw.bridge === 'object' && !Array.isArray(raw.bridge));
  const br = hasBridge ? raw.bridge : {};
  const bridgePresentKeys = hasBridge
    ? BRIDGE_KEYS.filter((k) => Object.prototype.hasOwnProperty.call(br, k) && br[k] !== undefined)
    : [];
  const ui = raw.ui && typeof raw.ui === 'object' ? raw.ui : {};
  const mon = ui.monitor && typeof ui.monitor === 'object' ? ui.monitor : {};
  const logs = ui.logs && typeof ui.logs === 'object' ? ui.logs : {};
  const fw = ui.firmware && typeof ui.firmware === 'object' ? ui.firmware : {};
  const inj = ui.injector && typeof ui.injector === 'object' ? ui.injector : {};
  const cap = ui.capture && typeof ui.capture === 'object' ? ui.capture : {};
  const exp = cap.exportFilters && typeof cap.exportFilters === 'object' ? cap.exportFilters : {};
  const rep = cap.replay && typeof cap.replay === 'object' ? cap.replay : {};
  const plot = ui.plotter && typeof ui.plotter === 'object' ? ui.plotter : {};

  const nodeMode = VALID_BRIDGE_MODES.has(br.node_mode) ? br.node_mode : 'static';
  const bitrateNum = Number(br.can_bitrate);
  let canBitrate = VALID_BITRATES.has(bitrateNum) ? bitrateNum : 1000000;
  if (nodeMode === 'allocator' && canBitrate === 0) {
    canBitrate = 1000000;
  }
  const wifiSsid = typeof br.wifi_ssid === 'string' ? br.wifi_ssid.slice(0, 32) : '';
  const wifiPassword = typeof br.wifi_password === 'string' ? br.wifi_password.slice(0, 63) : '';

  const charts = Array.isArray(plot.charts)
    ? plot.charts.map((c, idx) => ({
      title: String(c?.title || `Chart ${idx + 1}`),
      xAxis: {
        mode: c?.xAxis?.mode === 'field' ? 'field' : 'time',
        typeName: typeof c?.xAxis?.typeName === 'string' ? c.xAxis.typeName : '',
        fieldPath: typeof c?.xAxis?.fieldPath === 'string' ? c.xAxis.fieldPath : '',
      },
      xScale: normalizeScale(c?.xScale),
      yScale: normalizeScale(c?.yScale),
      draft: {
        nodeSpec: typeof c?.draft?.nodeSpec === 'string' ? c.draft.nodeSpec : '',
        typeName: typeof c?.draft?.typeName === 'string' ? c.draft.typeName : '',
        fields: Array.isArray(c?.draft?.fields) ? c.draft.fields.map(String) : [],
      },
      traces: Array.isArray(c?.traces)
        ? c.traces
          .filter((t) => t && typeof t.typeName === 'string' && typeof t.fieldPath === 'string')
          .map((t) => ({
            nodeSpec: typeof t.nodeSpec === 'string' ? t.nodeSpec : '',
            typeName: t.typeName,
            fieldPath: t.fieldPath,
            // H5: strictly accept only `#rrggbb` colors to block SVG/HTML XSS.
            color: sanitizeHexColor(t.color),
          }))
        : [],
    }))
    : [];

  const out = {
    format: CONFIG_FORMAT,
    schemaVersion: CONFIG_SCHEMA_VERSION,
    savedAt: typeof raw.savedAt === 'string' ? raw.savedAt : new Date().toISOString(),
    connection: {
      bridgeHost: typeof conn.bridgeHost === 'string' ? conn.bridgeHost.trim() : '',
      // WEBP-19: default GUI node ID to 126 to avoid colliding with bridge #127.
      localNodeId: clampInt(conn.localNodeId, 0, 127, 126),
      recentTargets: Array.isArray(conn.recentTargets)
        ? conn.recentTargets
          .filter((r) => r && typeof r.value === 'string' && r.value.trim())
          .slice(0, 8)
          .map((r) => ({
            value: r.value.trim().slice(0, 128),
            label: typeof r.label === 'string' && r.label.trim() ? r.label.trim().slice(0, 128) : r.value.trim().slice(0, 128),
            kind: r.kind === 'serial' || r.value.trim().startsWith('serial:') ? 'serial' : 'ws',
            lastUsed: Number.isFinite(Number(r.lastUsed)) ? Number(r.lastUsed) : 0,
          }))
        : [],
    },
    bridge: {
      node_mode: nodeMode,
      static_node_id: clampInt(br.static_node_id, 1, 127, 127),
      preferred_node_id: clampInt(br.preferred_node_id, 0, 125, 0),
      allocator_min_id: clampInt(br.allocator_min_id, 1, 125, 1),
      allocator_max_id: clampInt(br.allocator_max_id, 1, 125, 125),
      can_bitrate: canBitrate,
      wifi_ssid: wifiSsid,
      wifi_password: wifiPassword,
    },
    ui: {
      activeTab: VALID_TABS.has(ui.activeTab) ? ui.activeTab : 'monitor',
      monitor: {
        view: mon.view === 'transfers' ? 'transfers' : 'frames',
        dissectorTab: mon.dissectorTab === 'encoded' ? 'encoded' : 'decoded',
        dir: ['all', 'rx', 'tx'].includes(mon.dir) ? mon.dir : 'all',
        kind: ['all', 'message', 'request', 'response', 'anonymous'].includes(mon.kind) ? mon.kind : 'all',
        nodes: typeof mon.nodes === 'string' ? mon.nodes : '',
        types: Array.isArray(mon.types) ? mon.types.map(String) : [],
        typeQuery: typeof mon.typeQuery === 'string' ? mon.typeQuery : '',
        autoScroll: mon.autoScroll !== false,
      },
      logs: {
        nodes: typeof logs.nodes === 'string' ? logs.nodes : '',
        level: ['0', '1', '2', '3'].includes(String(logs.level)) ? String(logs.level) : '0',
        text: typeof logs.text === 'string' ? logs.text : '',
      },
      firmware: {
        targetNode: typeof fw.targetNode === 'string' ? fw.targetNode : '',
      },
      injector: {
        typeName: typeof inj.typeName === 'string' ? inj.typeName : 'uavcan.protocol.NodeStatus',
        part: ['message', 'request', 'response'].includes(inj.part) ? inj.part : 'message',
        mode: inj.mode === 'json' ? 'json' : 'form',
        priority: clampInt(inj.priority, 0, 31, 16),
        srcNode: typeof inj.srcNode === 'string' ? inj.srcNode : '126',
        dstNode: typeof inj.dstNode === 'string' ? inj.dstNode : '42',
        format: inj.format === 'fd' ? 'fd' : 'classic',
        tid: clampInt(inj.tid, -1, 31, -1),
        rateHz: Number.isFinite(Number(inj.rateHz)) ? Math.max(0.2, Math.min(50, Number(inj.rateHz))) : 5,
        value: inj.value !== undefined ? inj.value : null,
      },
      capture: {
        maxFrames: clampInt(cap.maxFrames, MIN_MAX_FRAMES, MAX_MAX_FRAMES, DEFAULT_MAX_FRAMES),
        autoPersist: cap.autoPersist !== false,
        exportFilters: {
          startSec: exp.startSec !== undefined && exp.startSec !== null ? String(exp.startSec) : '',
          endSec: exp.endSec !== undefined && exp.endSec !== null ? String(exp.endSec) : '',
          nodeMin: typeof exp.nodeMin === 'string' ? exp.nodeMin : '',
          nodeMax: typeof exp.nodeMax === 'string' ? exp.nodeMax : '',
          nodeList: typeof exp.nodeList === 'string' ? exp.nodeList : '',
          nodeMatch: ['either', 'src', 'dst'].includes(exp.nodeMatch) ? exp.nodeMatch : 'either',
          trafficType: ['all', 'message', 'request', 'response', 'anonymous'].includes(exp.trafficType) ? exp.trafficType : 'all',
          dtids: Array.isArray(exp.dtids) ? exp.dtids.map(String) : [],
          dtidQuery: typeof exp.dtidQuery === 'string' ? exp.dtidQuery : '',
        },
        replay: {
          target: rep.target === 'tx' ? 'tx' : 'local',
          speed: ['0.25', '0.5', '1', '2', '5', '0'].includes(String(rep.speed)) ? String(rep.speed) : '1',
          loop: Boolean(rep.loop),
        },
      },
      plotter: {
        charts,
      },
    },
  };
  // Non-enumerable import metadata so H6 knows whether `bridge` (and which
  // keys) actually existed in the source file without polluting serialized JSON.
  Object.defineProperty(out, '_importMeta', {
    value: { hasBridge, bridgePresentKeys },
    enumerable: false,
    configurable: true,
  });
  return out;
}

export function serializeConfig(cfg, { includeWifiPassword = false } = {}) {
  const normalized = normalizeConfig({ ...cfg, savedAt: new Date().toISOString() });
  if (!includeWifiPassword && normalized.bridge) {
    // APP-22 / C2: never export plaintext Wi-Fi passwords by default.
    delete normalized.bridge.wifi_password;
  }
  return JSON.stringify(normalized, null, 2) + '\n';
}

export function parseConfigJson(text) {
  let parsed;
  try {
    parsed = JSON.parse(text);
  } catch (err) {
    throw new Error(`Invalid JSON: ${err.message}`);
  }
  if (!parsed || typeof parsed !== 'object' || Array.isArray(parsed)) {
    throw new Error('Config JSON must be an object');
  }
  if (parsed.format && parsed.format !== CONFIG_FORMAT) {
    throw new Error(`Unsupported config format "${parsed.format}" (expected "${CONFIG_FORMAT}")`);
  }
  if (!parsed.format && !parsed.ui && !parsed.bridge && !parsed.connection) {
    throw new Error('JSON file does not contain twai-bridge configuration sections');
  }
  return normalizeConfig(parsed);
}

export function loadConfigFromStorage(storage = globalThis.localStorage) {
  if (!storage) return null;
  try {
    const raw = storage.getItem(CONFIG_STORAGE_KEY);
    if (!raw) return null;
    const parsed = JSON.parse(raw);
    const cfg = parseConfigJson(raw);
    // One-time migration from v1 localStorage defaults (localNodeId 127 -> 126
    // to avoid colliding with bridge #127, and capture maxFrames 5000 -> 50000).
    if (!parsed || Number(parsed.schemaVersion || 1) < CONFIG_SCHEMA_VERSION) {
      if (cfg.connection.localNodeId === 127) {
        cfg.connection.localNodeId = 126;
      }
      if (cfg.ui.capture.maxFrames === 5000) {
        cfg.ui.capture.maxFrames = DEFAULT_MAX_FRAMES;
      }
      saveConfigToStorage(cfg, storage);
    }
    return cfg;
  } catch {
    return null;
  }
}

export function saveConfigToStorage(cfg, storage = globalThis.localStorage) {
  if (!storage) return null;
  try {
    const normalized = normalizeConfig({ ...cfg, savedAt: new Date().toISOString() });
    if (normalized.bridge) {
      delete normalized.bridge.wifi_password;
    }
    const text = JSON.stringify(normalized);
    storage.setItem(CONFIG_STORAGE_KEY, text);
    return { bytes: text.length, savedAt: normalized.savedAt };
  } catch {
    return null;
  }
}

export function clearConfigStorage(storage = globalThis.localStorage) {
  if (!storage) return;
  try {
    storage.removeItem(CONFIG_STORAGE_KEY);
  } catch {
    // Ignore storage errors.
  }
}
