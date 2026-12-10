/* Multi-chart real-time DroneCAN signal plotter supporting:
 * - Multiple independent charts (add/remove/rename)
 * - Multi-select node filtering (shared trace color, distinct dash patterns per node)
 * - Multi-select DSDL field paths per trace add
 * - Configurable X axis: Time (s) default or Field (X vs Y)
 * - Configurable X and Y axis scales: Auto or Fixed Min/Max (with rolling negative time support)
 * - JSON configuration export / restoration
 */

import { SearchCombobox, formatNodeIdRanges, listNumericFieldPaths } from './combobox.js';
import { parseNodeFilter } from './capture.js';

export const PLOT_COLORS = ['#FF8000', '#0969da', '#2ea043', '#d29922', '#cf222e', '#8250df', '#00a896', '#d946ef'];
export const PLOT_DASH_PATTERNS = [
  [],
  [8, 4],
  [3, 3],
  [10, 4, 2, 4],
  [10, 3, 2, 3, 2, 3],
  [4, 6],
];

export function extractNumericField(obj, pathStr) {
  if (!obj || !pathStr) return undefined;
  const parts = String(pathStr).split('.').filter(Boolean);
  let cur = obj;
  for (const p of parts) {
    if (cur === null || cur === undefined) return undefined;
    cur = Array.isArray(cur) ? cur[Number(p)] : cur[p];
  }
  if (typeof cur === 'boolean') return cur ? 1 : 0;
  if (typeof cur === 'bigint') {
    const n = Number(cur);
    return Number.isFinite(n) ? n : undefined;
  }
  return typeof cur === 'number' && Number.isFinite(cur) ? cur : undefined;
}

export function resolveAxisRange(values, scaleCfg = { mode: 'auto' }, { isTime = false, minSpan = 1e-6 } = {}) {
  const mode = scaleCfg?.mode === 'fixed' ? 'fixed' : 'auto';
  const rawMin = scaleCfg?.min === '' || scaleCfg?.min === null || scaleCfg?.min === undefined ? NaN : Number(scaleCfg.min);
  const rawMax = scaleCfg?.max === '' || scaleCfg?.max === null || scaleCfg?.max === undefined ? NaN : Number(scaleCfg.max);

  let dataMin = Infinity;
  let dataMax = -Infinity;
  for (const v of values) {
    if (typeof v !== 'number' || !Number.isFinite(v)) continue;
    if (v < dataMin) dataMin = v;
    if (v > dataMax) dataMax = v;
  }
  const hasData = Number.isFinite(dataMin) && Number.isFinite(dataMax);

  if (mode === 'fixed' && Number.isFinite(rawMin) && Number.isFinite(rawMax) && rawMax > rawMin) {
    if (isTime && rawMin < 0 && rawMax <= 0) {
      const refMax = hasData ? dataMax : 0;
      return {
        min: refMax + rawMin,
        max: refMax + rawMax,
        fixed: true,
        rolling: true,
        refMax,
      };
    }
    return { min: rawMin, max: rawMax, fixed: true, rolling: false, refMax: 0 };
  }

  if (!hasData) {
    return { min: 0, max: isTime ? 10 : 1, fixed: false, rolling: false, refMax: 0 };
  }
  if (isTime) {
    let lo = dataMin;
    let hi = dataMax;
    if (hi - lo < 1) {
      lo = Math.max(0, hi - 1);
      if (hi - lo < 1) hi = lo + 1;
    }
    return { min: lo, max: hi, fixed: false, rolling: false, refMax: 0 };
  }
  let lo = dataMin;
  let hi = dataMax;
  const halfSpan = (hi / 2) - (lo / 2);
  if (halfSpan * 2 < minSpan) {
    lo -= 1;
    hi += 1;
  } else if (Number.isFinite(halfSpan)) {
    // APP-19: avoid Infinity overflow on near-MAX_VALUE doubles.
    const pad = halfSpan * 0.16;
    const nextLo = lo - pad;
    const nextHi = hi + pad;
    if (Number.isFinite(nextLo) && Number.isFinite(nextHi)) {
      lo = nextLo;
      hi = nextHi;
    }
  }
  return { min: lo, max: hi, fixed: false, rolling: false, refMax: 0 };
}

export function formatAxisTick(val) {
  if (!Number.isFinite(val)) return '0';
  if (Math.abs(val) < 1e-12) return '0';
  const abs = Math.abs(val);
  if (abs >= 1e6 || abs < 1e-3) return val.toExponential(2);
  return String(Number(val.toPrecision(5)));
}

function plotEscHtml(s) {
  return String(s ?? '')
    .replace(/&/g, '&amp;')
    .replace(/</g, '&lt;')
    .replace(/>/g, '&gt;')
    .replace(/"/g, '&quot;');
}

const PLOT_SAFE_HEX_COLOR_RE = /^#[0-9a-fA-F]{6}$/;

function safePlotColor(color, fallback = PLOT_COLORS[0]) {
  return typeof color === 'string' && PLOT_SAFE_HEX_COLOR_RE.test(color.trim()) ? color.trim() : fallback;
}

function dashSwatchSvg(color, dashIdx) {
  const safeColor = plotEscHtml(safePlotColor(color));
  const dash = PLOT_DASH_PATTERNS[dashIdx % PLOT_DASH_PATTERNS.length];
  const da = dash.length ? ` stroke-dasharray="${dash.join(',')}"` : '';
  return `<svg width="24" height="8" viewBox="0 0 24 8" aria-hidden="true" style="flex:0 0 auto">` +
    `<line x1="0" y1="4" x2="24" y2="4" stroke="${safeColor}" stroke-width="2.2"${da}/></svg>`;
}

const X_MODE_OPTIONS = [
  { value: 'time', label: 'Time (s)' },
  { value: 'field', label: 'Field (X vs Y)' },
];

const SCALE_MODE_OPTIONS = [
  { value: 'auto', label: 'Auto' },
  { value: 'fixed', label: 'Fixed' },
];

export class PlotterManager {
  constructor({
    container,
    wasm,
    getNodeOptions,
    getMessageTypeOptions,
    parseNodeMultiSet,
    onCountChange = () => {},
    onConfigChange = () => {},
    toast = () => {},
  }) {
    this.container = container;
    this.wasm = wasm;
    this.getNodeOptions = getNodeOptions;
    this.getMessageTypeOptions = getMessageTypeOptions;
    this.parseNodeMultiSet = parseNodeMultiSet;
    this.onCountChange = onCountChange;
    this.onConfigChange = onConfigChange;
    this.toast = toast;

    this.paused = false;
    this.charts = [];
    this.nextChartId = 1;
    this.nextTraceId = 1;
    this._suppressConfigEmit = false;

    this._defaultType = this.wasm.resolveType('uavcan.equipment.air_data.RawAirData')
      ? 'uavcan.equipment.air_data.RawAirData'
      : (this.getMessageTypeOptions()[0]?.value || '');
  }

  _fieldOptionsFor(typeName) {
    return listNumericFieldPaths(this.wasm, typeName, 'message').map((p) => ({
      value: p.path,
      label: p.path,
      badge: p.typeLabel,
      searchText: `${p.path} ${p.typeLabel}`,
    }));
  }

  _defaultFieldsFor(typeName) {
    const opts = this._fieldOptionsFor(typeName);
    if (!opts.length) return [];
    if (opts.some((o) => o.value === 'differential_pressure')) return ['differential_pressure'];
    return [opts[0].value];
  }

  _defaultXFieldFor(typeName, avoidField = '') {
    const opts = this._fieldOptionsFor(typeName);
    if (!opts.length) return '';
    if (avoidField) {
      const alt = opts.find((o) => o.value !== avoidField);
      if (alt) return alt.value;
    }
    return opts[0].value;
  }

  _emitConfigChange() {
    if (!this._suppressConfigEmit) {
      this.onConfigChange();
    }
  }

  getTotalTraceCount() {
    let n = 0;
    for (const c of this.charts) n += c.traces.length;
    return n;
  }

  setPaused(flag) {
    this.paused = Boolean(flag);
  }

  addChart(cfg = null, { silent = false } = {}) {
    const id = this.nextChartId++;
    const msgTypes = this.getMessageTypeOptions();
    const fallbackType = this._defaultType || msgTypes[0]?.value || '';

    const draftType = cfg?.draft?.typeName && this.wasm.resolveType(cfg.draft.typeName)
      ? cfg.draft.typeName
      : fallbackType;
    const validDraftFieldOpts = this._fieldOptionsFor(draftType);
    let draftFields = Array.isArray(cfg?.draft?.fields)
      ? cfg.draft.fields.filter((f) => validDraftFieldOpts.some((o) => o.value === f))
      : [];
    if (!draftFields.length) draftFields = this._defaultFieldsFor(draftType);

    const xType = cfg?.xAxis?.typeName && this.wasm.resolveType(cfg.xAxis.typeName)
      ? cfg.xAxis.typeName
      : draftType;
    const validXFieldOpts = this._fieldOptionsFor(xType);
    const xField = cfg?.xAxis?.fieldPath && validXFieldOpts.some((o) => o.value === cfg.xAxis.fieldPath)
      ? cfg.xAxis.fieldPath
      : this._defaultXFieldFor(xType, draftFields[0] || '');

    const chart = {
      id,
      title: String(cfg?.title || `Chart ${this.charts.length + 1}`),
      xAxis: {
        mode: cfg?.xAxis?.mode === 'field' ? 'field' : 'time',
        typeName: xType,
        fieldPath: xField,
      },
      xScale: {
        mode: cfg?.xScale?.mode === 'fixed' ? 'fixed' : 'auto',
        min: cfg?.xScale?.min ?? '',
        max: cfg?.xScale?.max ?? '',
      },
      yScale: {
        mode: cfg?.yScale?.mode === 'fixed' ? 'fixed' : 'auto',
        min: cfg?.yScale?.min ?? '',
        max: cfg?.yScale?.max ?? '',
      },
      traces: [],
      t0: null,
      latestXByNode: new Map(),
      latestXGlobal: null,
      el: null,
      canvas: null,
      legendEl: null,
      removeBtn: null,
      combos: {},
      inputs: {},
    };

    const card = document.createElement('div');
    card.className = 'card stack plot-chart-card';
    card.dataset.chartId = String(id);
    card.innerHTML =
      `<div class="card-head" style="margin-bottom:0">` +
      `  <input type="text" class="plot-chart-title" value="${plotEscHtml(chart.title)}" aria-label="Chart title" title="Click to rename chart">` +
      `  <div style="display:flex;gap:6px;flex-wrap:wrap;align-items:center">` +
      `    <button class="btn btn-sm" data-chart-act="clear">Clear Data</button>` +
      `    <button class="btn btn-sm btn-danger" data-chart-act="remove">Remove</button>` +
      `  </div>` +
      `</div>` +
      `<div class="toolbar plot-toolbar" style="margin-bottom:0">` +
      `  <div class="toolbar-field"><span>Nodes</span><div class="plot-node-slot" style="width:155px"></div></div>` +
      `  <div class="toolbar-field plot-auto-field"><span>Type</span><div class="plot-type-slot"></div></div>` +
      `  <div class="toolbar-field plot-auto-field"><span>Field Path</span><div class="plot-field-slot"></div></div>` +
      `  <button class="btn btn-primary btn-sm" data-chart-act="add-trace">Add Trace</button>` +
      `</div>` +
      `<div class="toolbar plot-axes-bar" style="margin-bottom:0">` +
      `  <div class="toolbar-field"><span>X Axis</span><div class="plot-xmode-slot" style="width:142px"></div></div>` +
      `  <div class="toolbar-field plot-auto-field plot-xfield-group"><span>X Type</span><div class="plot-xtype-slot"></div></div>` +
      `  <div class="toolbar-field plot-auto-field plot-xfield-group"><span>X Field</span><div class="plot-xfield-slot"></div></div>` +
      `  <div class="toolbar-field"><span>X Scale</span><div class="plot-xscale-slot" style="width:88px"></div>` +
      `    <span class="plot-scale-bounds plot-xbounds">` +
      `      <input type="number" step="any" class="mono plot-scale-in" data-scale="xmin" placeholder="min" aria-label="X scale minimum">` +
      `      <span class="muted">–</span>` +
      `      <input type="number" step="any" class="mono plot-scale-in" data-scale="xmax" placeholder="max" aria-label="X scale maximum">` +
      `    </span>` +
      `  </div>` +
      `  <div class="toolbar-field"><span>Y Scale</span><div class="plot-yscale-slot" style="width:88px"></div>` +
      `    <span class="plot-scale-bounds plot-ybounds">` +
      `      <input type="number" step="any" class="mono plot-scale-in" data-scale="ymin" placeholder="min" aria-label="Y scale minimum">` +
      `      <span class="muted">–</span>` +
      `      <input type="number" step="any" class="mono plot-scale-in" data-scale="ymax" placeholder="max" aria-label="Y scale maximum">` +
      `    </span>` +
      `  </div>` +
      `</div>` +
      `<div class="plot-legend" style="display:flex;gap:8px;flex-wrap:wrap"></div>` +
      `<canvas class="plot-canvas"></canvas>`;

    chart.el = card;
    chart.canvas = card.querySelector('.plot-canvas');
    chart.legendEl = card.querySelector('.plot-legend');
    chart.removeBtn = card.querySelector('[data-chart-act="remove"]');
    const titleInput = card.querySelector('.plot-chart-title');
    const xFieldGroups = Array.from(card.querySelectorAll('.plot-xfield-group'));
    const xBoundsEl = card.querySelector('.plot-xbounds');
    const yBoundsEl = card.querySelector('.plot-ybounds');
    const xMinIn = card.querySelector('[data-scale="xmin"]');
    const xMaxIn = card.querySelector('[data-scale="xmax"]');
    const yMinIn = card.querySelector('[data-scale="ymin"]');
    const yMaxIn = card.querySelector('[data-scale="ymax"]');
    xMinIn.value = chart.xScale.min === '' || chart.xScale.min === null ? '' : String(chart.xScale.min);
    xMaxIn.value = chart.xScale.max === '' || chart.xScale.max === null ? '' : String(chart.xScale.max);
    yMinIn.value = chart.yScale.min === '' || chart.yScale.min === null ? '' : String(chart.yScale.min);
    yMaxIn.value = chart.yScale.max === '' || chart.yScale.max === null ? '' : String(chart.yScale.max);
    chart.inputs = { titleInput, xMinIn, xMaxIn, yMinIn, yMaxIn };

    const syncAxesVisibility = () => {
      const isFieldX = chart.xAxis.mode === 'field';
      for (const el of xFieldGroups) el.style.display = isFieldX ? 'inline-flex' : 'none';
      xBoundsEl.style.display = chart.xScale.mode === 'fixed' ? 'inline-flex' : 'none';
      yBoundsEl.style.display = chart.yScale.mode === 'fixed' ? 'inline-flex' : 'none';
      xMinIn.placeholder = isFieldX ? 'min' : 'min s';
      xMaxIn.placeholder = isFieldX ? 'max' : 'max s';
      xMinIn.title = isFieldX ? 'Fixed X minimum' : 'Fixed X minimum in seconds (use negative values like -30..0 for rolling window)';
      xMaxIn.title = isFieldX ? 'Fixed X maximum' : 'Fixed X maximum in seconds (use 0 with negative min for rolling window)';
    };

    const nodeCombo = new SearchCombobox(card.querySelector('.plot-node-slot'), {
      mode: 'multi',
      placeholder: 'All nodes…',
      ariaLabel: `${chart.title} nodes`,
      getOptions: () => this.getNodeOptions(),
      parseMultiValue: this.parseNodeMultiSet,
      formatMultiValue: formatNodeIdRanges,
      initialValue: cfg?.draft?.nodeSpec || '',
      onChange: () => this._emitConfigChange(),
    });
    if (cfg?.draft?.nodeSpec) {
      nodeCombo.setValue(cfg.draft.nodeSpec, { silent: true });
    }

    let fieldCombo;
    const typeCombo = new SearchCombobox(card.querySelector('.plot-type-slot'), {
      mode: 'single',
      strict: true,
      autoExpand: true,
      minWidth: 220,
      placeholder: 'Search message type…',
      ariaLabel: `${chart.title} data type`,
      initialValue: draftType,
      getOptions: () => this.getMessageTypeOptions(),
      onChange: (val) => {
        if (fieldCombo) {
          const defFields = this._defaultFieldsFor(val);
          fieldCombo.setSelectedValues(defFields, { silent: true });
          fieldCombo.refresh();
          fieldCombo.syncLayout();
        }
        this._emitConfigChange();
      },
    });

    fieldCombo = new SearchCombobox(card.querySelector('.plot-field-slot'), {
      mode: 'multi',
      strict: true,
      autoExpand: true,
      minWidth: 190,
      placeholder: 'Select field path(s)…',
      ariaLabel: `${chart.title} field paths`,
      initialValues: draftFields,
      getOptions: () => this._fieldOptionsFor(typeCombo.getValue()),
      formatMultiValue: (set) => Array.from(set).join(', '),
      onChange: () => this._emitConfigChange(),
    });

    let xFieldCombo;
    const xTypeCombo = new SearchCombobox(card.querySelector('.plot-xtype-slot'), {
      mode: 'single',
      strict: true,
      autoExpand: true,
      minWidth: 190,
      placeholder: 'X message type…',
      ariaLabel: `${chart.title} X axis data type`,
      initialValue: xType,
      getOptions: () => this.getMessageTypeOptions(),
      onChange: (val) => {
        chart.xAxis.typeName = val;
        const nextField = this._defaultXFieldFor(val);
        chart.xAxis.fieldPath = nextField;
        if (xFieldCombo) {
          xFieldCombo.setValue(nextField, { silent: true });
          xFieldCombo.refresh();
          xFieldCombo.syncLayout();
        }
        this._resetChartXCache(chart);
        this.drawChart(chart);
        this._emitConfigChange();
      },
    });

    xFieldCombo = new SearchCombobox(card.querySelector('.plot-xfield-slot'), {
      mode: 'single',
      strict: true,
      autoExpand: true,
      minWidth: 150,
      placeholder: 'X field path…',
      ariaLabel: `${chart.title} X axis field path`,
      initialValue: xField,
      getOptions: () => this._fieldOptionsFor(xTypeCombo.getValue()),
      onChange: (val) => {
        chart.xAxis.fieldPath = val;
        this._resetChartXCache(chart);
        this.drawChart(chart);
        this._emitConfigChange();
      },
    });

    const xModeCombo = new SearchCombobox(card.querySelector('.plot-xmode-slot'), {
      selectOnly: true,
      ariaLabel: `${chart.title} X axis mode`,
      initialValue: chart.xAxis.mode,
      getOptions: () => X_MODE_OPTIONS,
      onChange: (val) => {
        chart.xAxis.mode = val === 'field' ? 'field' : 'time';
        if (chart.xAxis.mode === 'field') {
          // If chart has traces of a specific type and X type hasn't been used yet, align X type cleanly.
          const firstTraceType = chart.traces[0]?.typeName || typeCombo.getValue();
          if (firstTraceType && chart.xAxis.typeName !== firstTraceType && !chart.latestXByNode.size) {
            chart.xAxis.typeName = firstTraceType;
            xTypeCombo.setValue(firstTraceType, { silent: true });
            const altField = this._defaultXFieldFor(firstTraceType, chart.traces[0]?.fieldPath || '');
            chart.xAxis.fieldPath = altField;
            xFieldCombo.setValue(altField, { silent: true });
          }
        }
        syncAxesVisibility();
        xTypeCombo.syncLayout();
        xFieldCombo.syncLayout();
        this.drawChart(chart);
        this._emitConfigChange();
      },
    });

    const xScaleCombo = new SearchCombobox(card.querySelector('.plot-xscale-slot'), {
      selectOnly: true,
      ariaLabel: `${chart.title} X scale mode`,
      initialValue: chart.xScale.mode,
      getOptions: () => SCALE_MODE_OPTIONS,
      onChange: (val) => {
        chart.xScale.mode = val === 'fixed' ? 'fixed' : 'auto';
        syncAxesVisibility();
        this.drawChart(chart);
        this._emitConfigChange();
      },
    });

    const yScaleCombo = new SearchCombobox(card.querySelector('.plot-yscale-slot'), {
      selectOnly: true,
      ariaLabel: `${chart.title} Y scale mode`,
      initialValue: chart.yScale.mode,
      getOptions: () => SCALE_MODE_OPTIONS,
      onChange: (val) => {
        chart.yScale.mode = val === 'fixed' ? 'fixed' : 'auto';
        syncAxesVisibility();
        this.drawChart(chart);
        this._emitConfigChange();
      },
    });

    chart.combos = {
      nodeCombo,
      typeCombo,
      fieldCombo,
      xModeCombo,
      xTypeCombo,
      xFieldCombo,
      xScaleCombo,
      yScaleCombo,
    };

    // Wire events on chart card
    titleInput.addEventListener('input', () => {
      chart.title = titleInput.value.trim() || `Chart ${chart.id}`;
      this._emitConfigChange();
    });

    const onScaleInput = () => {
      chart.xScale.min = xMinIn.value.trim() === '' ? '' : Number(xMinIn.value);
      chart.xScale.max = xMaxIn.value.trim() === '' ? '' : Number(xMaxIn.value);
      chart.yScale.min = yMinIn.value.trim() === '' ? '' : Number(yMinIn.value);
      chart.yScale.max = yMaxIn.value.trim() === '' ? '' : Number(yMaxIn.value);
      this.drawChart(chart);
      this._emitConfigChange();
    };
    [xMinIn, xMaxIn, yMinIn, yMaxIn].forEach((inp) => {
      inp.addEventListener('input', onScaleInput);
      inp.addEventListener('change', onScaleInput);
    });

    card.querySelector('[data-chart-act="add-trace"]').addEventListener('click', () => {
      const selectedFields = fieldCombo.getSelectedValues();
      if (!selectedFields.length) {
        this.toast('Select at least one valid field path to plot', 'err');
        return;
      }
      const added = this.addTracesToChart(chart, nodeCombo.getValue(), typeCombo.getValue(), selectedFields);
      if (added > 0) {
        this.drawChart(chart);
      }
    });

    card.querySelector('[data-chart-act="clear"]').addEventListener('click', () => {
      this.clearChartData(chart);
    });

    chart.removeBtn.addEventListener('click', () => {
      this.removeChart(chart.id);
    });

    chart.legendEl.addEventListener('pointerdown', (ev) => {
      if (ev.button !== 0) return;
      const btn = ev.target.closest('button[data-rm-trace]');
      if (!btn) return;
      ev.preventDefault();
      const tid = Number(btn.dataset.rmTrace);
      chart.traces = chart.traces.filter((t) => t.id !== tid);
      this.renderChartLegend(chart);
      this.drawChart(chart);
      this.onCountChange(this.getTotalTraceCount());
      this._emitConfigChange();
    });
    chart.legendEl.addEventListener('click', (ev) => {
      const btn = ev.target.closest('button[data-rm-trace]');
      if (!btn) return;
      const tid = Number(btn.dataset.rmTrace);
      if (!chart.traces.some((t) => t.id === tid)) return;
      chart.traces = chart.traces.filter((t) => t.id !== tid);
      this.renderChartLegend(chart);
      this.drawChart(chart);
      this.onCountChange(this.getTotalTraceCount());
      this._emitConfigChange();
    });

    this.charts.push(card ? chart : chart);
    this.container.appendChild(card);

    if (Array.isArray(cfg?.traces)) {
      for (const tr of cfg.traces) {
        if (tr?.typeName && tr?.fieldPath) {
          this.addTracesToChart(chart, tr.nodeSpec || '', tr.typeName, [tr.fieldPath], {
            silent: true,
            colorOverride: tr.color,
          });
        }
      }
    }

    syncAxesVisibility();
    this._syncRemoveButtons();
    this.renderChartLegend(chart);
    this.drawChart(chart);
    this.syncChartLayout(chart);
    this.onCountChange(this.getTotalTraceCount());
    if (!silent) this._emitConfigChange();
    return chart;
  }

  _resetChartXCache(chart) {
    chart.latestXByNode.clear();
    chart.latestXGlobal = null;
    for (const tr of chart.traces) {
      for (const s of tr.series.values()) {
        for (const p of s.points) p.x = null;
      }
    }
  }

  _syncRemoveButtons() {
    const canRemove = this.charts.length > 1;
    for (const c of this.charts) {
      if (c.removeBtn) c.removeBtn.disabled = !canRemove;
    }
  }

  removeChart(chartId) {
    if (this.charts.length <= 1) return false;
    const idx = this.charts.findIndex((c) => c.id === chartId);
    if (idx < 0) return false;
    const [chart] = this.charts.splice(idx, 1);
    for (const combo of Object.values(chart.combos)) {
      combo.destroy();
    }
    chart.el?.remove();
    this._syncRemoveButtons();
    this.onCountChange(this.getTotalTraceCount());
    this._emitConfigChange();
    return true;
  }

  addTracesToChart(chart, nodeSpec, typeName, fieldPaths, { silent = false, colorOverride = null } = {}) {
    const validPaths = listNumericFieldPaths(this.wasm, typeName, 'message');
    const validSet = new Set(validPaths.map((p) => p.path));
    const rawNode = String(nodeSpec || '').trim();
    const parsedNodes = (!rawNode || rawNode === '*' || rawNode.toLowerCase() === 'all')
      ? null
      : parseNodeFilter(rawNode);
    const nodeLabel = parsedNodes ? formatNodeIdRanges(parsedNodes) : 'all';

    let added = 0;
    for (const fp of fieldPaths) {
      if (!validSet.has(fp)) {
        if (!silent) this.toast(`"${fp}" is not a valid field path for ${typeName}`, 'err');
        continue;
      }
      const dup = chart.traces.some((t) =>
        t.typeName === typeName && t.fieldPath === fp && t.nodeLabel === nodeLabel
      );
      if (dup) continue;

      const id = this.nextTraceId++;
      const color = safePlotColor(colorOverride, PLOT_COLORS[chart.traces.length % PLOT_COLORS.length]);
      const series = new Map();
      if (parsedNodes) {
        const sorted = Array.from(parsedNodes).sort((a, b) => a - b);
        sorted.forEach((nid, idx) => {
          series.set(nid, { nodeId: nid, dashIdx: idx, points: [], lastVal: null });
        });
      }
      chart.traces.push({
        id,
        nodes: parsedNodes,
        nodeSpec: rawNode,
        nodeLabel,
        typeName,
        fieldPath: fp,
        color,
        series,
      });
      added++;
    }

    if (added > 0) {
      this.renderChartLegend(chart);
      this.onCountChange(this.getTotalTraceCount());
      if (!silent) this._emitConfigChange();
    } else if (!silent && fieldPaths.length > 0) {
      this.toast('Selected trace(s) already added to this chart', 'info');
    }
    return added;
  }

  recordTransfer(transfer, decoded, nowSec = performance.now() / 1000) {
    if (this.paused || !this.charts.length) return false;
    let dirty = false;
    const typeName = decoded.type.name;

    for (const chart of this.charts) {
      let sameMsgX = undefined;
      if (chart.xAxis.typeName === typeName && chart.xAxis.fieldPath) {
        const xv = extractNumericField(decoded.value, chart.xAxis.fieldPath);
        if (xv !== undefined) {
          sameMsgX = xv;
          chart.latestXByNode.set(transfer.source, xv);
          chart.latestXGlobal = xv;
        }
      }

      for (const tr of chart.traces) {
        if (tr.typeName !== typeName) continue;
        if (tr.nodes !== null && !tr.nodes.has(transfer.source)) continue;
        const yv = extractNumericField(decoded.value, tr.fieldPath);
        if (yv === undefined) continue;

        if (chart.t0 === null) chart.t0 = nowSec;
        const relT = nowSec - chart.t0;

        let xVal = null;
        if (chart.xAxis.mode === 'field') {
          if (chart.xAxis.typeName === typeName) {
            xVal = sameMsgX !== undefined ? sameMsgX : null;
          } else if (chart.latestXByNode.has(transfer.source)) {
            xVal = chart.latestXByNode.get(transfer.source);
          } else if (chart.latestXGlobal !== null) {
            xVal = chart.latestXGlobal;
          }
        } else if (sameMsgX !== undefined) {
          xVal = sameMsgX;
        }

        let s = tr.series.get(transfer.source);
        if (!s) {
          s = { nodeId: transfer.source, dashIdx: tr.series.size, points: [], lastVal: null };
          tr.series.set(transfer.source, s);
        }
        s.points.push({ t: relT, x: xVal, y: yv });
        s.lastVal = yv;
        if (s.points.length > 600) s.points.shift();
        dirty = true;
      }
    }
    return dirty;
  }

  clearChartData(chart) {
    chart.t0 = null;
    chart.latestXByNode.clear();
    chart.latestXGlobal = null;
    for (const tr of chart.traces) {
      for (const s of tr.series.values()) {
        s.points = [];
        s.lastVal = null;
      }
    }
    this.renderChartLegend(chart);
    this.drawChart(chart);
  }

  clearAllData() {
    for (const chart of this.charts) {
      this.clearChartData(chart);
    }
  }

  refreshNodeCombos() {
    for (const chart of this.charts) {
      chart.combos.nodeCombo.refresh();
    }
  }

  syncChartLayout(chart) {
    chart.combos.typeCombo.syncLayout();
    chart.combos.fieldCombo.syncLayout();
    chart.combos.xTypeCombo.syncLayout();
    chart.combos.xFieldCombo.syncLayout();
  }

  syncLayout() {
    for (const chart of this.charts) {
      this.syncChartLayout(chart);
    }
  }

  _computeLegendStructureKey(chart) {
    return chart.traces.map((tr) => {
      const nids = Array.from(tr.series.keys()).sort((a, b) => a - b).join(',');
      return `${tr.id}:${tr.color}:${nids}`;
    }).join('|');
  }

  renderChartLegend(chart) {
    chart._legendKey = this._computeLegendStructureKey(chart);
    chart._legendValEls = new Map();
    const items = [];
    for (const tr of chart.traces) {
      const shortType = tr.typeName.split('.').slice(-2).join('.');
      const seriesList = Array.from(tr.series.values()).sort((a, b) => a.nodeId - b.nodeId);
      if (!seriesList.length) {
        items.push(
          `<span class="pill plot-legend-chip" style="background:var(--surface);border:1px solid var(--border);color:var(--ink)">` +
          `${dashSwatchSvg(tr.color, 0)} ` +
          `<span>[${plotEscHtml(tr.nodeLabel)}] ${plotEscHtml(shortType)}.${plotEscHtml(tr.fieldPath)}</span> ` +
          `<button type="button" class="btn btn-sm plot-rm-btn" data-rm-trace="${tr.id}" title="Remove trace">×</button></span>`
        );
      } else {
        const nodeParts = seriesList.map((s) => {
          const vText = s.lastVal !== null ? formatAxisTick(s.lastVal) : '—';
          return `<span class="plot-legend-series">${dashSwatchSvg(tr.color, s.dashIdx)}` +
            `<span>#${s.nodeId}=</span><strong class="mono plot-legend-val" data-plot-val="${tr.id}:${s.nodeId}">${plotEscHtml(vText)}</strong></span>`;
        }).join('<span class="muted"> · </span>');
        items.push(
          `<span class="pill plot-legend-chip" style="background:var(--surface);border:1px solid var(--border);color:var(--ink);gap:6px">` +
          `<span>${plotEscHtml(shortType)}.${plotEscHtml(tr.fieldPath)}:</span> ${nodeParts} ` +
          `<button type="button" class="btn btn-sm plot-rm-btn" data-rm-trace="${tr.id}" title="Remove trace">×</button></span>`
        );
      }
    }
    chart.legendEl.innerHTML = items.join('') ||
      '<span class="muted" style="font-size:12px">Select nodes, a data type, and one or more field paths, then click <strong>Add Trace</strong>.</span>';
    chart.legendEl.querySelectorAll('[data-plot-val]').forEach((el) => {
      chart._legendValEls.set(el.dataset.plotVal, el);
    });
  }

  updateChartLegendValues(chart) {
    // Only rebuild DOM if traces or discovered node IDs changed; otherwise
    // mutate fixed-width value spans in place so × buttons never jump or lose clicks.
    if (chart._legendKey !== this._computeLegendStructureKey(chart)) {
      this.renderChartLegend(chart);
      return;
    }
    if (!chart._legendValEls) return;
    for (const tr of chart.traces) {
      for (const s of tr.series.values()) {
        const el = chart._legendValEls.get(`${tr.id}:${s.nodeId}`);
        if (el) {
          el.textContent = s.lastVal !== null ? formatAxisTick(s.lastVal) : '—';
        }
      }
    }
  }

  drawAll() {
    for (const chart of this.charts) {
      this.drawChart(chart);
    }
  }

  drawChart(chart) {
    const canvas = chart.canvas;
    if (!canvas) return;
    const ctx = canvas.getContext('2d');
    const rect = typeof canvas.getBoundingClientRect === 'function' ? canvas.getBoundingClientRect() : null;
    const dpr = (typeof window !== 'undefined' && window.devicePixelRatio) ? Math.min(window.devicePixelRatio, 3) : 1;
    const cssW = Math.max(240, Math.round((rect && rect.width) || canvas.clientWidth || 960));
    const cssH = Math.max(180, Math.round((rect && rect.height) || canvas.clientHeight || 360));
    const backingW = Math.round(cssW * dpr);
    const backingH = Math.round(cssH * dpr);
    if (canvas.width !== backingW || canvas.height !== backingH) {
      canvas.width = backingW;
      canvas.height = backingH;
    }
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    const W = cssW;
    const H = cssH;
    ctx.clearRect(0, 0, W, H);

    const style = getComputedStyle(document.documentElement);
    const borderCol = style.getPropertyValue('--border').trim() || '#2f373f';
    const mutedCol = style.getPropertyValue('--muted').trim() || '#9aa5b1';

    const pad = { l: 72, r: 22, t: 16, b: 38 };
    const pw = W - pad.l - pad.r;
    const ph = H - pad.t - pad.b;

    const isFieldX = chart.xAxis.mode === 'field';
    const xVals = [];
    const yVals = [];
    for (const tr of chart.traces) {
      for (const s of tr.series.values()) {
        for (const p of s.points) {
          const xv = isFieldX ? p.x : p.t;
          if (typeof xv === 'number' && Number.isFinite(xv) && Number.isFinite(p.y)) {
            xVals.push(xv);
            yVals.push(p.y);
          }
        }
      }
    }

    const xAxisLabel = isFieldX
      ? `${(chart.xAxis.typeName || '').split('.').slice(-2).join('.')}.${chart.xAxis.fieldPath || '?'}`
      : 'Time (s)';

    if (xVals.length < 2 && chart.xScale.mode !== 'fixed' && chart.yScale.mode !== 'fixed') {
      ctx.fillStyle = mutedCol;
      ctx.font = '13px monospace';
      ctx.fillText(
        isFieldX
          ? `Waiting for X (${xAxisLabel}) & Y samples…`
          : 'Waiting for numeric samples…',
        pad.l + 12,
        H / 2
      );
      this.renderChartLegend(chart);
      return;
    }

    const xRange = resolveAxisRange(xVals, chart.xScale, { isTime: !isFieldX });
    const yRange = resolveAxisRange(yVals, chart.yScale, { isTime: false });

    // Gridlines & axis ticks
    ctx.strokeStyle = borderCol;
    ctx.lineWidth = 1;
    ctx.setLineDash([]);
    ctx.fillStyle = mutedCol;
    ctx.font = '11px monospace';

    // Horizontal gridlines (Y axis)
    ctx.textAlign = 'right';
    for (let i = 0; i <= 4; i++) {
      const y = pad.t + (ph * i) / 4;
      const val = yRange.max - ((yRange.max - yRange.min) * i) / 4;
      ctx.beginPath();
      ctx.moveTo(pad.l, y);
      ctx.lineTo(W - pad.r, y);
      ctx.stroke();
      ctx.fillText(formatAxisTick(val), pad.l - 8, y + 4);
    }

    // Vertical gridlines (X axis)
    ctx.textAlign = 'center';
    const xSteps = 5;
    for (let i = 0; i <= xSteps; i++) {
      const x = pad.l + (pw * i) / xSteps;
      const rawVal = xRange.min + ((xRange.max - xRange.min) * i) / xSteps;
      const labelVal = xRange.rolling ? (rawVal - xRange.refMax) : rawVal;
      ctx.beginPath();
      ctx.moveTo(x, pad.t);
      ctx.lineTo(x, pad.t + ph);
      ctx.stroke();
      ctx.fillText(formatAxisTick(labelVal), x, pad.t + ph + 15);
    }

    // X axis title
    ctx.textAlign = 'center';
    ctx.fillText(xAxisLabel, pad.l + pw / 2, H - 6);
    ctx.textAlign = 'left';

    if (xVals.length < 1) {
      ctx.fillStyle = mutedCol;
      ctx.font = '13px monospace';
      ctx.fillText('Waiting for numeric samples…', pad.l + 12, pad.t + ph / 2);
      this.renderChartLegend(chart);
      return;
    }

    // Plot series clipped to axis rectangle
    ctx.save();
    ctx.beginPath();
    ctx.rect(pad.l, pad.t, pw, ph);
    ctx.clip();

    const xSpan = xRange.max - xRange.min || 1;
    const ySpan = yRange.max - yRange.min || 1;

    for (const tr of chart.traces) {
      const seriesList = Array.from(tr.series.values()).sort((a, b) => a.nodeId - b.nodeId);
      for (const s of seriesList) {
        const pts = [];
        for (const p of s.points) {
          const xv = isFieldX ? p.x : p.t;
          if (typeof xv === 'number' && Number.isFinite(xv) && Number.isFinite(p.y)) {
            pts.push({ xv, yv: p.y });
          }
        }
        if (!pts.length) continue;

        ctx.strokeStyle = tr.color;
        ctx.fillStyle = tr.color;
        ctx.lineWidth = 2;
        ctx.setLineDash(PLOT_DASH_PATTERNS[s.dashIdx % PLOT_DASH_PATTERNS.length]);

        if (pts.length >= 2) {
          ctx.beginPath();
          pts.forEach((pt, idx) => {
            const x = pad.l + ((pt.xv - xRange.min) / xSpan) * pw;
            const y = pad.t + (1 - (pt.yv - yRange.min) / ySpan) * ph;
            if (idx === 0) ctx.moveTo(x, y);
            else ctx.lineTo(x, y);
          });
          ctx.stroke();
        }

        if (isFieldX) {
          // Highlight latest X vs Y coordinate with a marker dot
          const last = pts[pts.length - 1];
          const lx = pad.l + ((last.xv - xRange.min) / xSpan) * pw;
          const ly = pad.t + (1 - (last.yv - yRange.min) / ySpan) * ph;
          ctx.setLineDash([]);
          ctx.beginPath();
          ctx.arc(lx, ly, 3.5, 0, Math.PI * 2);
          ctx.fill();
        }
      }
    }

    ctx.restore();
    ctx.setLineDash([]);
    this.updateChartLegendValues(chart);
  }

  exportConfig() {
    return {
      charts: this.charts.map((c) => ({
        title: c.title,
        xAxis: {
          mode: c.xAxis.mode,
          typeName: c.xAxis.typeName,
          fieldPath: c.xAxis.fieldPath,
        },
        xScale: {
          mode: c.xScale.mode,
          min: c.xScale.min === '' ? null : Number(c.xScale.min),
          max: c.xScale.max === '' ? null : Number(c.xScale.max),
        },
        yScale: {
          mode: c.yScale.mode,
          min: c.yScale.min === '' ? null : Number(c.yScale.min),
          max: c.yScale.max === '' ? null : Number(c.yScale.max),
        },
        draft: {
          nodeSpec: c.combos.nodeCombo.getValue(),
          typeName: c.combos.typeCombo.getValue(),
          fields: c.combos.fieldCombo.getSelectedValues(),
        },
        traces: c.traces.map((tr) => ({
          nodeSpec: tr.nodeSpec || (tr.nodeLabel === 'all' ? '' : tr.nodeLabel),
          typeName: tr.typeName,
          fieldPath: tr.fieldPath,
          color: tr.color,
        })),
      })),
    };
  }

  importConfig(plotterCfg) {
    this._suppressConfigEmit = true;
    try {
      for (const chart of this.charts) {
        for (const combo of Object.values(chart.combos)) combo.destroy();
        chart.el?.remove();
      }
      this.charts = [];
      this.nextChartId = 1;

      const list = Array.isArray(plotterCfg?.charts) && plotterCfg.charts.length
        ? plotterCfg.charts
        : [null];
      for (const item of list) {
        this.addChart(item, { silent: true });
      }
    } finally {
      this._suppressConfigEmit = false;
    }
    this.onCountChange(this.getTotalTraceCount());
  }
}
