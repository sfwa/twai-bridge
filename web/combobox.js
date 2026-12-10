/* Reusable searchable combobox widgets (single-select & multi-select with
 * checkboxes + shift-click range selection) plus DSDL numeric field-path
 * enumeration for the Plotter.
 */

export function listNumericFieldPaths(wasm, typeNameOrIdx, partName = 'message') {
  const typeDef = wasm.resolveType(typeNameOrIdx);
  if (!typeDef) return [];
  const paths = [];

  const walk = (tDef, pName, prefix, depth) => {
    if (!tDef || depth > 8) return;
    const fields = pName === 'response' ? tDef.respFields : tDef.reqFields;
    for (const f of fields) {
      if (f.code === 'void' || !f.name) continue;
      const base = prefix ? `${prefix}.${f.name}` : f.name;
      if (f.arrayMode === 'none') {
        if (f.code === 'struct') {
          walk(wasm.schema.types[f.nestedType], 'message', base, depth + 1);
        } else {
          paths.push({
            path: base,
            typeLabel: f.code === 'bool' ? 'bool' : `${f.code}${f.bits}`,
          });
        }
      } else {
        // Limit enumerated array indices for very large arrays (e.g. byte buffers)
        const limit = Math.min(f.maxSize, f.code === 'struct' ? 8 : 16);
        if (f.code === 'struct') {
          const elemType = wasm.schema.types[f.nestedType];
          for (let i = 0; i < limit; i++) {
            walk(elemType, 'message', `${base}.${i}`, depth + 1);
          }
        } else if (!(f.code === 'uint' && f.bits === 8 && f.maxSize > 32)) {
          for (let i = 0; i < limit; i++) {
            paths.push({
              path: `${base}.${i}`,
              typeLabel: `${f.code === 'bool' ? 'bool' : f.code + f.bits}[${i}]`,
            });
          }
        }
      }
    }
  };

  walk(typeDef, partName, '', 0);
  return paths;
}

export function formatNodeIdRanges(ids) {
  const sorted = Array.from(new Set(Array.from(ids, Number).filter((n) => Number.isInteger(n) && n >= 0 && n <= 127)))
    .sort((a, b) => a - b);
  if (!sorted.length) return '';
  const ranges = [];
  let start = sorted[0];
  let prev = sorted[0];
  for (let i = 1; i < sorted.length; i++) {
    if (sorted[i] === prev + 1) {
      prev = sorted[i];
    } else {
      ranges.push(start === prev ? String(start) : `${start}-${prev}`);
      start = prev = sorted[i];
    }
  }
  ranges.push(start === prev ? String(start) : `${start}-${prev}`);
  return ranges.join(',');
}

export function computeShiftRangeSelection(visibleValues, selectedSet, anchorIndex, targetIndex, nextChecked) {
  const next = new Set(selectedSet);
  const lo = Math.max(0, Math.min(anchorIndex, targetIndex));
  const hi = Math.min(visibleValues.length - 1, Math.max(anchorIndex, targetIndex));
  for (let i = lo; i <= hi; i++) {
    if (nextChecked) next.add(visibleValues[i]);
    else next.delete(visibleValues[i]);
  }
  return next;
}

/* Single-select and multi-select searchable combobox bound to a container element.
 *
 * Options format: [{ value: string, label: string, sublabel?: string, badge?: string, searchText?: string }]
 */
export class SearchCombobox {
  constructor(container, {
    mode = 'single', // 'single' | 'multi'
    strict = false,  // single-mode: only allow values present in options
    placeholder = '',
    ariaLabel = '',
    getOptions = () => [],
    onChange = () => {},
    formatMultiValue = null,
    parseMultiValue = null,
    initialValue = '',
  } = {}) {
    this.container = container;
    this.mode = mode;
    this.strict = strict;
    this.getOptions = getOptions;
    this.onChange = onChange;
    this.formatMultiValue = formatMultiValue || ((vals) => Array.from(vals).join(','));
    this.parseMultiValue = parseMultiValue;

    this.value = String(initialValue ?? '');
    this.selectedSet = new Set();
    this.freeText = '';
    this.open = false;
    this.filterText = '';
    this.activeIndex = -1;
    this.lastCheckboxIndex = -1;
    this._visibleOpts = [];
    this._disabled = false;

    this.container.classList.add('combo');
    this.container.innerHTML = '';

    this.input = document.createElement('input');
    this.input.type = 'text';
    this.input.className = 'combo-input mono';
    this.input.placeholder = placeholder;
    if (ariaLabel) this.input.setAttribute('aria-label', ariaLabel);
    this.input.autocomplete = 'off';
    this.input.value = this.value;

    this.chevron = document.createElement('button');
    this.chevron.type = 'button';
    this.chevron.className = 'combo-toggle';
    this.chevron.tabIndex = -1;
    this.chevron.setAttribute('aria-label', 'Toggle options');
    this.chevron.textContent = '▾';

    this.menu = document.createElement('div');
    this.menu.className = 'combo-menu';
    this.menu.style.display = 'none';

    this.container.append(this.input, this.chevron, this.menu);
    this._bindEvents();
  }

  _bindEvents() {
    this.input.addEventListener('focus', () => {
      if (this._disabled) return;
      this.filterText = '';
      this.openMenu();
    });

    this.input.addEventListener('input', () => {
      const raw = this.input.value;
      this.filterText = raw;
      if (this.mode === 'single') {
        if (!this.strict) {
          this.value = raw;
          this.onChange(this.value);
        } else {
          const exact = this.getOptions().find((o) => o.value === raw);
          if (exact) {
            this.value = exact.value;
            this.onChange(this.value);
          }
        }
      } else {
        if (raw.trim() === '') {
          this.selectedSet.clear();
          this.freeText = '';
          this.value = '';
          this.onChange('', this.selectedSet);
        } else if (this.parseMultiValue) {
          if (/^[\d,\-\s]+$/.test(raw.trim())) {
            const parsed = this.parseMultiValue(raw);
            if (parsed !== null) {
              this.selectedSet = parsed;
              this.freeText = '';
              this.value = raw.trim();
              this.onChange(this.value, this.selectedSet);
            }
          }
        } else {
          // Non-numeric multi-select (e.g. data types): allow free-text filter when no checkboxes selected
          this.freeText = raw.trim();
          if (this.selectedSet.size === 0) {
            this.value = this.freeText;
            this.onChange(this.value, this.selectedSet);
          }
        }
      }
      this.openMenu();
    });

    this.input.addEventListener('keydown', (ev) => {
      if (ev.key === 'Escape') {
        this.closeMenu();
        return;
      }
      if (ev.key === 'ArrowDown') {
        ev.preventDefault();
        if (!this.open) this.openMenu();
        if (this._visibleOpts.length) {
          this.activeIndex = (this.activeIndex + 1) % this._visibleOpts.length;
          this._renderMenu();
        }
      } else if (ev.key === 'ArrowUp') {
        ev.preventDefault();
        if (!this.open) this.openMenu();
        if (this._visibleOpts.length) {
          this.activeIndex = (this.activeIndex - 1 + this._visibleOpts.length) % this._visibleOpts.length;
          this._renderMenu();
        }
      } else if (ev.key === 'Enter') {
        if (this.open && this.activeIndex >= 0 && this.activeIndex < this._visibleOpts.length) {
          ev.preventDefault();
          const opt = this._visibleOpts[this.activeIndex];
          if (this.mode === 'single') {
            this.selectSingle(opt.value);
          } else {
            this._toggleMultiAt(this.activeIndex, !this.selectedSet.has(opt.value), ev.shiftKey);
          }
        } else if (this.strict) {
          this._enforceStrict();
        }
      }
    });

    this.chevron.addEventListener('mousedown', (ev) => {
      ev.preventDefault();
      if (this._disabled) return;
      if (this.open) {
        this.closeMenu();
      } else {
        this.filterText = '';
        this.input.focus();
        this.openMenu();
      }
    });

    this.menu.addEventListener('mousedown', (ev) => {
      // Prevent focus loss and shift-click text selection while interacting with menu items.
      ev.preventDefault();
    });

    document.addEventListener('mousedown', (ev) => {
      if (!this.open) return;
      if (!this.container.contains(ev.target)) {
        this.closeMenu();
      }
    });
  }

  _enforceStrict() {
    if (!this.strict || this.mode !== 'single') return;
    const opts = this.getOptions();
    if (!opts.length) {
      this.value = '';
      this.input.value = '';
      return;
    }
    const match = opts.find((o) => o.value === this.input.value);
    if (match) {
      this.value = match.value;
    } else {
      const stillValid = opts.find((o) => o.value === this.value);
      this.value = stillValid ? stillValid.value : opts[0].value;
      this.input.value = this.value;
    }
  }

  setDisabled(flag) {
    this._disabled = Boolean(flag);
    this.input.disabled = this._disabled;
    this.chevron.disabled = this._disabled;
    if (this._disabled) this.closeMenu();
  }

  setValue(val, { silent = false } = {}) {
    this.value = String(val ?? '');
    this.input.value = this.value;
    this.freeText = '';
    if (this.mode === 'multi') {
      if (this.parseMultiValue) {
        const parsed = this.parseMultiValue(this.value);
        this.selectedSet = parsed || new Set();
      } else if (!this.value) {
        this.selectedSet = new Set();
      }
    }
    if (!silent) {
      this.onChange(this.value, this.selectedSet);
    }
  }

  getValue() {
    return this.value;
  }

  getSelectedSet() {
    return this.selectedSet;
  }

  isAllSelected() {
    const all = this.getOptions();
    return all.length > 0 && this.selectedSet.size >= all.length;
  }

  selectSingle(val) {
    this.value = String(val);
    this.input.value = this.value;
    this.filterText = '';
    this.closeMenu();
    this.onChange(this.value);
  }

  _toggleMultiAt(idx, nextChecked, shiftKey) {
    const visibleValues = this._visibleOpts.map((o) => o.value);
    if (shiftKey && this.lastCheckboxIndex >= 0 && this.lastCheckboxIndex < visibleValues.length) {
      this.selectedSet = computeShiftRangeSelection(
        visibleValues,
        this.selectedSet,
        this.lastCheckboxIndex,
        idx,
        nextChecked
      );
    } else {
      const v = visibleValues[idx];
      if (nextChecked) this.selectedSet.add(v);
      else this.selectedSet.delete(v);
    }
    this.lastCheckboxIndex = idx;
    this.freeText = '';
    this.value = this.formatMultiValue(this.selectedSet, this.getOptions());
    this.input.value = this.value;
    this.filterText = '';
    this._renderMenu();
    this.onChange(this.value, this.selectedSet);
  }

  openMenu() {
    if (this._disabled) return;
    this.open = true;
    this.activeIndex = -1;
    this.menu.style.display = 'block';
    this._renderMenu();
  }

  closeMenu() {
    if (!this.open) return;
    this.open = false;
    this.menu.style.display = 'none';
    if (this.strict && this.mode === 'single') {
      this._enforceStrict();
    } else if (this.mode === 'multi') {
      this.input.value = this.value;
    }
    this.filterText = '';
  }

  refresh() {
    if (this.strict && this.mode === 'single') {
      const opts = this.getOptions();
      if (opts.length && !opts.some((o) => o.value === this.value)) {
        this.value = opts[0].value;
        this.input.value = this.value;
      } else if (!opts.length) {
        this.value = '';
        this.input.value = '';
      }
    }
    if (this.open) this._renderMenu();
  }

  _filteredOptions() {
    const all = this.getOptions();
    const rawQ = this.filterText.trim().toLowerCase();
    // In multi-select, if the text equals the formatted selection summary, show all options.
    if (!rawQ || (this.mode === 'multi' && rawQ === this.value.trim().toLowerCase() && (this.selectedSet.size > 0 || rawQ === 'all'))) {
      return all;
    }
    return all.filter((o) => {
      const hay = `${o.value} ${o.label || ''} ${o.sublabel || ''} ${o.badge || ''} ${o.searchText || ''}`.toLowerCase();
      return hay.includes(rawQ);
    });
  }

  _renderMenu() {
    const opts = this._filteredOptions();
    this._visibleOpts = opts;
    this.menu.innerHTML = '';

    if (this.mode === 'multi') {
      const bar = document.createElement('div');
      bar.className = 'combo-multi-bar';
      const hint = document.createElement('span');
      hint.className = 'muted';
      hint.textContent = 'Shift+click for range';
      const actions = document.createElement('span');
      actions.style.display = 'inline-flex';
      actions.style.gap = '6px';
      const btnAll = document.createElement('button');
      btnAll.type = 'button';
      btnAll.className = 'combo-mini-btn';
      btnAll.textContent = 'All';
      btnAll.addEventListener('click', () => {
        for (const o of opts) this.selectedSet.add(o.value);
        this.freeText = '';
        this.value = this.formatMultiValue(this.selectedSet, this.getOptions());
        this.input.value = this.value;
        this.filterText = '';
        this._renderMenu();
        this.onChange(this.value, this.selectedSet);
      });
      const btnClear = document.createElement('button');
      btnClear.type = 'button';
      btnClear.className = 'combo-mini-btn';
      btnClear.textContent = 'Clear';
      btnClear.addEventListener('click', () => {
        this.selectedSet.clear();
        this.freeText = '';
        this.value = '';
        this.input.value = '';
        this.filterText = '';
        this.lastCheckboxIndex = -1;
        this._renderMenu();
        this.onChange(this.value, this.selectedSet);
      });
      actions.append(btnAll, btnClear);
      bar.append(hint, actions);
      this.menu.appendChild(bar);
    }

    const list = document.createElement('div');
    list.className = 'combo-list';

    if (!opts.length) {
      const empty = document.createElement('div');
      empty.className = 'combo-empty';
      empty.textContent = this.strict ? 'No matching valid options' : 'No matching entries (type a custom value)';
      list.appendChild(empty);
      this.menu.appendChild(list);
      return;
    }

    const cap = Math.min(opts.length, 150);
    for (let i = 0; i < cap; i++) {
      const opt = opts[i];
      const row = document.createElement('div');
      row.className = 'combo-item' + (i === this.activeIndex ? ' active' : '');
      if (this.mode === 'single' && opt.value === this.value) row.classList.add('selected');

      if (this.mode === 'multi') {
        const cb = document.createElement('input');
        cb.type = 'checkbox';
        cb.checked = this.selectedSet.has(opt.value);
        cb.tabIndex = -1;
        row.appendChild(cb);
        row.addEventListener('click', (ev) => {
          ev.preventDefault();
          const nextChecked = !this.selectedSet.has(opt.value);
          this._toggleMultiAt(i, nextChecked, ev.shiftKey);
        });
      } else {
        row.addEventListener('click', () => this.selectSingle(opt.value));
      }

      const main = document.createElement('span');
      main.className = 'combo-item-main mono';
      main.textContent = opt.label || opt.value;
      row.appendChild(main);

      if (opt.sublabel) {
        const sub = document.createElement('span');
        sub.className = 'combo-item-sub';
        sub.textContent = opt.sublabel;
        row.appendChild(sub);
      }
      if (opt.badge) {
        const b = document.createElement('span');
        b.className = 'combo-item-badge mono';
        b.textContent = opt.badge;
        row.appendChild(b);
      }
      list.appendChild(row);
    }
    this.menu.appendChild(list);
  }
}
