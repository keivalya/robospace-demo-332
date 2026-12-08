// examples/utils/tilePicker.js
//
// A picture picker laid over a native <select>: the toolbar's Robot grid and its
// Environment cards.
//
// The <select> stays in the DOM and stays the single source of truth. Every
// integration point that reads or writes it (ParentBridge's snapshot restore and
// _ensureSceneOption, the environment controller's refresh, FileUploadManager, the
// change handler in main.js) keeps working unchanged. The picker is only a view:
//
//   - choosing a tile sets select.value and dispatches a bubbling `change`, so the
//     existing handlers, analytics and the environment controller all run as before;
//   - a MutationObserver sees options added or removed and `disabled`/`title`
//     changes;
//   - select.value = … fires neither an event nor a mutation, and the bridge restore
//     and environmentUI.refresh() both do it. So the instance's `value` and
//     `selectedIndex` setters are wrapped: the native setter runs first, then the
//     picker re-syncs.
//
// The page has single-key shortcuts on window/document (Space pauses, `e` reloads the
// scene, `r` resets) that only skip <input>/<textarea>. A focused tile is neither, so
// every keydown inside the picker stops propagating here. Without that, pressing `e`
// on a tile would reload the scene.
//
// Labels, names and descriptions are always set as text, never as HTML: option text
// can come from an uploaded file's <mujoco model="…">.

const METRICS = {
  grid: { w: 96, h: 112, well: 74, gap: 6, pad: 12 },
  cards: { w: 160, h: 0, well: 100, gap: 8, pad: 12 },
};
const MARGIN = 8;          // panel distance from the viewport edges
const SHEET_BELOW = 640;   // at or below this viewport width the panel spans the width

// Static, trusted markup only.
const GLYPHS = {
  robot: '<svg viewBox="0 0 48 48" fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round" stroke-linejoin="round" aria-hidden="true"><path d="M13 40h22"/><path d="M18 40v-4h12v4"/><path d="M24 36V27l8-9"/><circle cx="24" cy="27" r="2.4"/><circle cx="32" cy="18" r="2.4"/><path d="M34 16.5l4.5-3M34 19.5l4.5 3"/></svg>',
  room: '<svg viewBox="0 0 48 48" fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round" stroke-linejoin="round" aria-hidden="true"><path d="M8 34l16-8 16 8-16 8z"/><path d="M8 34V18l16-8v16"/><path d="M24 10l16 8v16"/></svg>',
  upload: '<svg viewBox="0 0 48 48" fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round" stroke-linejoin="round" aria-hidden="true"><path d="M24 31V15"/><path d="M17 21l7-7 7 7"/><path d="M13 31v4a3 3 0 003 3h16a3 3 0 003-3v-4"/></svg>',
};
const CARET = '<svg width="10" height="6" viewBox="0 0 10 6" aria-hidden="true"><path fill="currentColor" d="M5 6L0 0h10z"/></svg>';
const SEARCH_ICON = '<svg width="14" height="14" viewBox="0 0 16 16" fill="none" stroke="currentColor" stroke-width="1.6" stroke-linecap="round" aria-hidden="true"><circle cx="7" cy="7" r="4.75"/><path d="M10.5 10.5L14 14"/></svg>';

let uid = 0;
let openPicker = null;     // one panel open at a time

function make(doc, tag, className, attrs = {}) {
  const el = doc.createElement(tag);
  if (className) el.className = className;
  for (const [k, v] of Object.entries(attrs)) el.setAttribute(k, v);
  return el;
}

function findDescriptor(obj, prop) {
  for (let p = Object.getPrototypeOf(obj); p; p = Object.getPrototypeOf(p)) {
    const d = Object.getOwnPropertyDescriptor(p, prop);
    if (d) return d;
  }
  return null;
}

const clamp = (v, lo, hi) => Math.min(hi, Math.max(lo, v));

export class TilePicker {
  /**
   * @param {HTMLSelectElement} select
   * @param {object} opts
   * @param {(option: HTMLOptionElement) => {label: string, sublabel?: string, title?: string,
   *   thumb?: string|null, glyph?: 'robot'|'room'|'upload', group?: string, search?: string,
   *   unavailable?: string|null, stage?: 'floor'}} opts.describe
   * @param {'grid'|'cards'} [opts.layout]
   * @param {number} [opts.columns]      most columns; fewer when the viewport is narrower
   * @param {number} [opts.visibleRows]  rows in view before scrolling; 0 = no limit
   * @param {{placeholder: string, empty: (q: string) => string}|null} [opts.search]
   * @param {{id: string, label: string}[]|null} [opts.groups]  filter chips, in order
   * @param {{key: string, label: string, sublabel?: string, title?: string,
   *   glyph?: string, onChoose: Function}[]} [opts.extraTiles]  action tiles, always last
   * @param {() => boolean} [opts.isBusy]  shows a spinner on the trigger
   * @param {(picker: TilePicker) => void} [opts.onSync]
   * @param {string} [opts.name]          'Robot', 'Environment': the accessible names
   * @param {boolean} [opts.triggerSublabel]
   */
  constructor(select, {
    describe,
    layout = 'grid',
    columns = layout === 'cards' ? 4 : 6,
    visibleRows = layout === 'cards' ? 0 : 3,
    search = null,
    groups = null,
    extraTiles = [],
    isBusy = () => false,
    onSync = null,
    name = 'Choose',
    triggerSublabel = layout === 'grid',
  } = {}) {
    this.select = select;
    this.doc = select.ownerDocument;
    this.win = this.doc.defaultView || globalThis;
    this.describe = describe;
    this.layout = layout;
    this.metrics = METRICS[layout] || METRICS.grid;
    this.maxColumns = columns;
    this.visibleRows = visibleRows;
    this.searchOpts = search;
    this.groups = groups;
    this.extraTiles = extraTiles;
    this.isBusy = isBusy;
    this.onSync = onSync;
    this.name = name;
    this.triggerSublabel = triggerSublabel;

    this.items = [];            // [{ value, option, desc, tile, extra }]
    this.built = false;         // tiles exist (first open)
    this.dirty = true;          // the option set changed since the tiles were built
    this.group = 'all';
    this.query = '';
    this.cols = columns;
    this.rows = visibleRows;
    this.activeItem = null;
    this.isOpen = false;
    this._syncQueued = false;

    const id = `tp-${++uid}`;
    this.id = id;
    this._buildShell(id);
    this._wrapSelect();
    this._observe();
    this.sync();
  }

  // ── construction ─────────────────────────────────────────────────────────────

  _buildShell(id) {
    const { doc, select } = this;
    const root = make(doc, 'div', 'tp');
    root.dataset.layout = this.layout;

    const trigger = make(doc, 'button', 'tp-trigger', {
      type: 'button',
      id: `${select.id || id}-picker`,
      'aria-haspopup': 'listbox',
      'aria-expanded': 'false',
      'aria-controls': `${id}-panel`,
    });
    const thumb = make(doc, 'span', 'tp-trigger-thumb');
    const text = make(doc, 'span', 'tp-trigger-text');
    const label = make(doc, 'span', 'tp-trigger-label');
    const sub = make(doc, 'span', 'tp-trigger-sub');
    text.append(label, sub);
    const caret = make(doc, 'span', 'tp-caret', { 'aria-hidden': 'true' });
    caret.innerHTML = CARET;
    caret.appendChild(make(doc, 'span', 'tp-spinner'));
    trigger.append(thumb, text, caret);

    const panel = make(doc, 'div', 'tp-panel', {
      id: `${id}-panel`, role: 'dialog', 'aria-label': `Choose ${this.name.toLowerCase()}`,
    });
    panel.hidden = true;
    const m = this.metrics;
    panel.style.setProperty('--tp-tile-w', `${m.w}px`);
    panel.style.setProperty('--tp-tile-h', `${m.h}px`);
    panel.style.setProperty('--tp-well-h', `${m.well}px`);
    panel.style.setProperty('--tp-gap', `${m.gap}px`);
    panel.style.setProperty('--tp-pad', `${m.pad}px`);

    let searchInput = null;
    if (this.searchOpts) {
      const wrap = make(doc, 'div', 'tp-search-wrap');
      wrap.innerHTML = SEARCH_ICON;
      searchInput = make(doc, 'input', 'tp-search', {
        type: 'search', autocomplete: 'off', spellcheck: 'false',
        placeholder: this.searchOpts.placeholder || 'Search',
        'aria-label': this.searchOpts.placeholder || 'Search',
        'aria-controls': `${id}-list`,
      });
      wrap.appendChild(searchInput);
      panel.appendChild(wrap);
    }
    const chips = this.groups ? make(doc, 'div', 'tp-chips', { role: 'group', 'aria-label': 'Filter' }) : null;
    if (chips) panel.appendChild(chips);

    const scroll = make(doc, 'div', 'tp-scroll');
    const empty = make(doc, 'p', 'tp-empty', { role: 'status' });
    empty.hidden = true;
    const list = make(doc, 'div', 'tp-grid', {
      id: `${id}-list`, role: 'listbox', 'aria-label': this.name,
    });
    scroll.append(empty, list);
    panel.appendChild(scroll);
    root.append(trigger, panel);

    select.classList.add('picker-native');
    select.setAttribute('tabindex', '-1');
    select.setAttribute('aria-hidden', 'true');
    select.parentNode.insertBefore(root, select.nextSibling);
    // A <label for=select> would now point at a hidden control.
    for (const l of doc.querySelectorAll('label')) {
      if (select.id && l.getAttribute('for') === select.id) l.setAttribute('for', trigger.id);
    }

    Object.assign(this, { root, trigger, thumb, label, sub, panel, searchInput, chips, scroll, empty, list });

    trigger.addEventListener('click', () => (this.isOpen ? this.close({ returnFocus: true }) : this.open()));
    root.addEventListener('keydown', (e) => this._onKeyDown(e));
    root.addEventListener('focusout', (e) => {
      if (this.isOpen && e.relatedTarget && !root.contains(e.relatedTarget)) this.close();
    });
    list.addEventListener('click', (e) => {
      const item = this._itemForTarget(e.target);
      if (item) this._choose(item);
    });
    if (chips) {
      chips.addEventListener('click', (e) => {
        const chip = e.target.closest?.('.tp-chip');
        if (!chip) return;
        this.group = chip.dataset.group;
        if (searchInput) searchInput.value = '';
        this.query = '';
        this._applyFilter();
        this.scroll.scrollTop = 0;
      });
    }
    if (searchInput) {
      searchInput.addEventListener('input', () => {
        this.query = searchInput.value.trim();
        this._applyFilter();
        this.scroll.scrollTop = 0;
      });
    }
    scroll.addEventListener('scroll', () => this._updateFade(), { passive: true });

    this._onDocPointer = (e) => { if (this.isOpen && !root.contains(e.target)) this.close(); };
    this._onResize = () => { if (this.isOpen) this._place(); };
  }

  /** Programmatic select.value = … must reach the picker. See the header. */
  _wrapSelect() {
    const { select } = this;
    for (const prop of ['value', 'selectedIndex']) {
      const native = findDescriptor(select, prop);
      if (!native?.get) continue;
      const picker = this;
      Object.defineProperty(select, prop, {
        configurable: true,
        enumerable: native.enumerable,
        get() { return native.get.call(this); },
        set(v) {
          if (native.set) native.set.call(this, v);
          else picker._fallbackSet(prop, v);
          picker.scheduleSync();
        },
      });
    }
  }

  /** DOM implementations without a value setter (linkedom in the Node tests). */
  _fallbackSet(prop, v) {
    const options = [...this.select.querySelectorAll('option')];
    const target = prop === 'value'
      ? options.find((o) => o.value === String(v))
      : options[Number(v)];
    for (const o of options) {
      if (o === target) o.setAttribute('selected', '');
      else o.removeAttribute('selected');
    }
  }

  _observe() {
    const MO = this.win.MutationObserver || globalThis.MutationObserver;
    if (!MO) return;
    this._mo = new MO((records) => {
      // Option set, text or an option's own label/disabled/title changed: rebuild the
      // tiles. The select's disabled/title, or an option's `selected`, only re-syncs.
      if (records.some((r) => r.type === 'childList' || r.type === 'characterData'
        || (r.type === 'attributes' && r.target !== this.select && r.attributeName !== 'selected'))) {
        this.dirty = true;
      }
      this.scheduleSync();
    });
    this._mo.observe(this.select, {
      childList: true, subtree: true, characterData: true,
      attributes: true, attributeFilter: ['disabled', 'title', 'label', 'selected'],
    });
  }

  // ── state → view ────────────────────────────────────────────────────────────

  scheduleSync() {
    if (this._syncQueued) return;
    this._syncQueued = true;
    queueMicrotask(() => this.sync());
  }

  /** Re-describe every option, e.g. when what a description depends on changed. */
  refresh() {
    this.dirty = true;
    this.sync();
  }

  _options() {
    return [...this.select.querySelectorAll('option')];
  }

  _selectedOption() {
    const value = this.select.value;
    const options = this._options();
    // A browser selects the first option until told otherwise; linkedom reports
    // undefined instead.
    if (value == null) return options[0] || null;
    return options.find((o) => o.value === value) || null;
  }

  sync() {
    this._syncQueued = false;
    const option = this._selectedOption();
    const desc = option ? this._describe(option) : { label: '—' };
    this._fillThumb(this.thumb, desc, 'tp-trigger-img');
    this.label.textContent = desc.label || '';
    this.sub.textContent = this.triggerSublabel ? (desc.sublabel || '') : '';
    this.sub.hidden = !this.sub.textContent;

    const disabled = !!this.select.disabled;
    const busy = !!this.isBusy();
    this.root.classList.toggle('is-disabled', disabled);
    this.root.classList.toggle('is-busy', busy);
    if (disabled) this.trigger.setAttribute('aria-disabled', 'true');
    else this.trigger.removeAttribute('aria-disabled');
    if (busy) this.trigger.setAttribute('aria-busy', 'true');
    else this.trigger.removeAttribute('aria-busy');
    this.trigger.setAttribute('aria-label', `${this.name}: ${desc.label || 'none'}`);
    this.trigger.title = disabled ? (this.select.title || '') : (desc.title || this.select.title || '');

    if (disabled && this.isOpen) this.close();
    if (this.built && this.dirty) this._buildTiles();
    else if (this.built) this._markSelected();
    this.onSync?.(this);
  }

  _describe(option) {
    try {
      return this.describe(option) || { label: option.textContent };
    } catch (err) {
      console.warn('[tilePicker] describe failed:', err);
      return { label: option.textContent || option.value };
    }
  }

  _fillThumb(host, desc, imgClass) {
    const key = `${desc.thumb || ''}|${desc.glyph || ''}`;
    if (host.dataset.key === key) return;
    host.dataset.key = key;
    host.textContent = '';
    if (desc.thumb) {
      const img = make(this.doc, 'img', imgClass, { alt: '', decoding: 'async', draggable: 'false' });
      img.addEventListener('error', () => {
        host.innerHTML = GLYPHS[desc.glyph] || GLYPHS.robot;
        host.classList.add('has-glyph');
      }, { once: true });
      img.src = desc.thumb;
      host.classList.remove('has-glyph');
      host.appendChild(img);
    } else {
      host.innerHTML = GLYPHS[desc.glyph] || GLYPHS.robot;
      host.classList.add('has-glyph');
    }
  }

  _buildTiles() {
    const { doc, list } = this;
    list.textContent = '';
    this.items = [];
    const m = this.metrics;
    for (const option of this._options()) {
      const desc = this._describe(option);
      const tile = make(doc, 'div', 'tp-tile', { role: 'option', tabindex: '-1', 'aria-selected': 'false' });
      tile.dataset.value = option.value;
      if (desc.title) tile.title = desc.title;
      const unavailable = desc.unavailable || option.disabled;
      if (unavailable) {
        tile.classList.add('is-unavailable');
        tile.setAttribute('aria-disabled', 'true');
      }
      tile.appendChild(this._well(desc, m));
      tile.appendChild(this._text('tp-name', desc.label));
      if (desc.sublabel) tile.appendChild(this._text('tp-sub', desc.sublabel));
      list.appendChild(tile);
      this.items.push({ value: option.value, option, desc, tile, extra: null });
    }
    for (const extra of this.extraTiles) {
      const desc = { label: extra.label, sublabel: extra.sublabel, glyph: extra.glyph || 'upload' };
      const tile = make(doc, 'div', 'tp-tile tp-tile--action', { role: 'option', tabindex: '-1', 'aria-selected': 'false' });
      tile.dataset.action = extra.key;
      if (extra.title) tile.title = extra.title;
      tile.appendChild(this._well(desc, m));
      tile.appendChild(this._text('tp-name', desc.label));
      if (desc.sublabel) tile.appendChild(this._text('tp-sub', desc.sublabel));
      list.appendChild(tile);
      this.items.push({ value: null, option: null, desc, tile, extra });
    }
    this.built = true;
    this.dirty = false;
    this._buildChips();
    this._applyFilter();
  }

  _well(desc, m) {
    const well = make(this.doc, 'span', `tp-well${desc.stage === 'floor' ? ' tp-well--floor' : ''}`);
    if (desc.thumb) {
      const img = make(this.doc, 'img', '', {
        alt: '', loading: 'lazy', decoding: 'async', draggable: 'false',
        width: String(m.w), height: String(m.well),
      });
      img.addEventListener('error', () => {
        well.innerHTML = GLYPHS[desc.glyph] || GLYPHS.robot;
        well.classList.add('has-glyph');
      }, { once: true });
      img.src = desc.thumb;
      well.appendChild(img);
    } else {
      well.innerHTML = GLYPHS[desc.glyph] || GLYPHS.robot;
      well.classList.add('has-glyph');
    }
    return well;
  }

  _text(className, value) {
    const span = make(this.doc, 'span', className);
    span.textContent = value || '';
    return span;
  }

  _buildChips() {
    const { chips, groups } = this;
    if (!chips) return;
    const counts = new Map();
    let total = 0;
    for (const item of this.items) {
      if (item.extra) continue;
      total++;
      const g = item.desc.group || '';
      counts.set(g, (counts.get(g) || 0) + 1);
    }
    chips.textContent = '';
    const entries = [{ id: 'all', label: 'All', count: total }];
    for (const g of groups) {
      const count = counts.get(g.id) || 0;
      if (count) entries.push({ id: g.id, label: g.label, count });
    }
    if (!entries.some((e) => e.id === this.group)) this.group = 'all';
    for (const e of entries) {
      const chip = make(this.doc, 'button', 'tp-chip', { type: 'button', 'aria-pressed': 'false' });
      chip.dataset.group = e.id;
      chip.appendChild(this._text('tp-chip-label', e.label));
      // "All" needs no count: the search box already says how many there are.
      if (e.id !== 'all') chip.appendChild(this._text('tp-chip-count', String(e.count)));
      chips.appendChild(chip);
    }
  }

  // ── filtering and selection ─────────────────────────────────────────────────

  _matches(item) {
    if (item.extra) return true;
    if (this.query) {
      const hay = `${item.desc.search || ''} ${item.desc.label || ''} ${item.desc.sublabel || ''}`.toLowerCase();
      return this.query.toLowerCase().split(/\s+/).every((t) => hay.includes(t));
    }
    return this.group === 'all' || item.desc.group === this.group;
  }

  /** Visible tiles, in order. */
  visibleItems() {
    return this.items.filter((item) => !item.tile.hidden);
  }

  _applyFilter() {
    let shown = 0;
    for (const item of this.items) {
      const visible = this._matches(item);
      item.tile.hidden = !visible;
      if (visible && !item.extra) shown++;
    }
    if (this.chips) {
      this.chips.classList.toggle('is-muted', !!this.query);
      for (const chip of this.chips.querySelectorAll('.tp-chip')) {
        chip.setAttribute('aria-pressed', String(!this.query && chip.dataset.group === this.group));
      }
    }
    const none = !shown && !!this.query;
    this.empty.hidden = !none;
    this.empty.textContent = none ? (this.searchOpts?.empty?.(this.query) || `Nothing matches "${this.query}"`) : '';
    this._markSelected();
    this._updateFade();
  }

  _markSelected() {
    const value = this._selectedOption()?.value;
    let selected = null;
    for (const item of this.items) {
      const on = !item.extra && item.value === value;
      item.tile.setAttribute('aria-selected', String(on));
      item.tile.classList.toggle('is-selected', on);
      if (on) selected = item;
    }
    const visible = this.visibleItems();
    const active = (this.activeItem && visible.includes(this.activeItem)) ? this.activeItem
      : (selected && visible.includes(selected)) ? selected : visible[0] || null;
    this._setActive(active);
  }

  _setActive(item) {
    for (const it of this.items) it.tile.setAttribute('tabindex', it === item ? '0' : '-1');
    this.activeItem = item;
  }

  _itemForTarget(target) {
    const tile = target?.closest?.('.tp-tile');
    return tile ? this.items.find((it) => it.tile === tile) || null : null;
  }

  _choose(item) {
    if (item.extra) {
      this.close();
      item.extra.onChoose?.();
      return;
    }
    if (item.tile.getAttribute('aria-disabled') === 'true') return;
    this.close({ returnFocus: true });
    if (this.select.value === item.value) return;
    this.select.value = item.value;
    const EventCtor = this.win.Event || globalThis.Event;
    this.select.dispatchEvent(new EventCtor('change', { bubbles: true }));
  }

  // ── open / close / place ────────────────────────────────────────────────────

  open() {
    if (this.isOpen || this.select.disabled) return;
    if (openPicker && openPicker !== this) openPicker.close();
    openPicker = this;
    if (!this.built || this.dirty) this._buildTiles();
    this.isOpen = true;
    this.panel.hidden = false;
    this.root.classList.add('is-open');
    this.trigger.setAttribute('aria-expanded', 'true');
    this._place();
    this._applyFilter();
    this._center(this.items.find((it) => it.tile.classList.contains('is-selected')));
    const coarse = this.win.matchMedia?.('(pointer: coarse)').matches;
    if (this.searchInput && !coarse) this.searchInput.focus({ preventScroll: true });
    else this.activeItem?.tile.focus({ preventScroll: true });
    this.doc.addEventListener('pointerdown', this._onDocPointer, true);
    this.win.addEventListener('resize', this._onResize);
  }

  close({ returnFocus = false } = {}) {
    if (!this.isOpen) return;
    this.isOpen = false;
    if (openPicker === this) openPicker = null;
    this.panel.hidden = true;
    this.root.classList.remove('is-open');
    this.trigger.setAttribute('aria-expanded', 'false');
    this.doc.removeEventListener('pointerdown', this._onDocPointer, true);
    this.win.removeEventListener('resize', this._onResize);
    if (this.searchInput && this.query) {
      this.searchInput.value = '';
      this.query = '';
      this._applyFilter();
    }
    if (returnFocus) this.trigger.focus({ preventScroll: true });
  }

  /** Columns and rows that fit the viewport, then the panel's position. */
  _place() {
    const { panel, scroll, trigger, metrics: m } = this;
    const vw = this.win.innerWidth || 1280;
    const vh = this.win.innerHeight || 800;
    const sheet = vw <= SHEET_BELOW;
    const avail = vw - 2 * MARGIN - 2 * m.pad - 2;
    this.cols = clamp(Math.floor((avail + m.gap) / (m.w + m.gap)), 1, this.maxColumns);
    panel.style.setProperty('--tp-cols', String(this.cols));
    panel.classList.toggle('is-sheet', sheet);

    const r = trigger.getBoundingClientRect?.() || { left: 0, bottom: 0 };
    const top = Math.round(r.bottom + 6);
    panel.style.top = `${top}px`;

    // Rows: as many as asked for, fewer if the viewport is too short for them.
    if (this.visibleRows) {
      this.rows = this.visibleRows;
      panel.style.setProperty('--tp-rows', String(this.rows));
      const chrome = (panel.offsetHeight || 0) - (scroll.offsetHeight || 0);
      const room = vh - top - MARGIN - chrome - 8;
      const fit = Math.floor((room + m.gap) / (m.h + m.gap));
      if (Number.isFinite(fit)) this.rows = clamp(fit, 1, this.visibleRows);
      panel.style.setProperty('--tp-rows', String(this.rows));
      scroll.style.maxHeight = '';
    } else {
      this.rows = 0;
      const chrome = (panel.offsetHeight || 0) - (scroll.offsetHeight || 0);
      scroll.style.maxHeight = `${Math.max(120, vh - top - MARGIN - chrome)}px`;
    }

    if (sheet) {
      panel.style.left = `${MARGIN}px`;
      panel.style.right = `${MARGIN}px`;
    } else {
      const width = panel.offsetWidth || 0;
      panel.style.right = '';
      panel.style.left = `${Math.round(clamp(r.left, MARGIN, Math.max(MARGIN, vw - MARGIN - width)))}px`;
    }
  }

  /** Scroll so `item` sits mid-view, e.g. the selected robot on open. */
  _center(item) {
    const { scroll } = this;
    if (!item || item.tile.hidden || !scroll.clientHeight) return;
    const top = item.tile.offsetTop || 0;
    scroll.scrollTop = Math.max(0, top - (scroll.clientHeight - item.tile.offsetHeight) / 2);
    this._updateFade();
  }

  /** Scroll the least distance that shows `item` whole. */
  _reveal(item) {
    const { scroll } = this;
    if (!item || !scroll.clientHeight) return;
    const pad = 4;
    const top = item.tile.offsetTop || 0;
    const bottom = top + (item.tile.offsetHeight || 0);
    if (top - pad < scroll.scrollTop) scroll.scrollTop = top - pad;
    else if (bottom + pad > scroll.scrollTop + scroll.clientHeight) scroll.scrollTop = bottom + pad - scroll.clientHeight;
  }

  _updateFade() {
    const s = this.scroll;
    const more = (s.scrollHeight || 0) - (s.scrollTop || 0) - (s.clientHeight || 0) > 2;
    s.classList.toggle('has-more', more);
  }

  _focusItem(item) {
    if (!item) return;
    this._setActive(item);
    item.tile.focus?.({ preventScroll: true });
    this._reveal(item);
  }

  // ── keyboard ────────────────────────────────────────────────────────────────

  _onKeyDown(e) {
    e.stopPropagation();    // see the header: the page's single-key shortcuts
    const k = e.key;
    const plain = !e.ctrlKey && !e.metaKey && !e.altKey;

    if (e.target === this.trigger) {
      // Enter and Space reach the button's own click handler, which toggles.
      if (k === 'ArrowDown' && !this.isOpen) {
        e.preventDefault();
        this.open();
      } else if (k === 'Escape' && this.isOpen) {
        e.preventDefault();
        this.close({ returnFocus: true });
      }
      return;
    }
    if (!this.isOpen) return;

    if (k === 'Escape') {
      e.preventDefault();
      if (e.target === this.searchInput && this.searchInput.value) {
        this.searchInput.value = '';
        this.query = '';
        this._applyFilter();
        return;
      }
      this.close({ returnFocus: true });
      return;
    }

    if (e.target === this.searchInput) {
      if (k === 'ArrowDown') {
        e.preventDefault();
        this._focusItem(this.activeItem || this.visibleItems()[0]);
      } else if (k === 'Enter') {
        e.preventDefault();
        const first = this.visibleItems().find((it) => !it.extra && it.tile.getAttribute('aria-disabled') !== 'true');
        if (first && this.query) this._choose(first);
      }
      return;
    }

    const chip = e.target.closest?.('.tp-chip');
    if (chip) {
      if (k === 'ArrowRight' || k === 'ArrowLeft') {
        e.preventDefault();
        const all = [...this.chips.querySelectorAll('.tp-chip')];
        const next = all[clamp(all.indexOf(chip) + (k === 'ArrowRight' ? 1 : -1), 0, all.length - 1)];
        next?.focus();
      } else if (k === 'ArrowDown') {
        e.preventDefault();
        this._focusItem(this.activeItem || this.visibleItems()[0]);
      } else if (plain && k.length === 1 && k !== ' ' && this.searchInput) {
        this.searchInput.focus();     // no preventDefault: the character lands in the box
      }
      return;
    }

    const item = this._itemForTarget(e.target);
    if (!item) return;
    const list = this.visibleItems();
    const i = list.indexOf(item);
    const page = this.cols * Math.max(1, this.rows || 1);
    let next = null;
    switch (k) {
      case 'ArrowRight': next = i + 1; break;
      case 'ArrowLeft': next = i - 1; break;
      case 'ArrowDown': next = Math.min(i + this.cols, list.length - 1); break;
      case 'ArrowUp':
        if (i - this.cols < 0) {
          e.preventDefault();
          (this.searchInput || this.chips?.querySelector('.tp-chip[aria-pressed="true"]'))?.focus();
          return;
        }
        next = i - this.cols; break;
      case 'PageDown': next = Math.min(i + page, list.length - 1); break;
      case 'PageUp': next = Math.max(i - page, 0); break;
      case 'Home': next = 0; break;
      case 'End': next = list.length - 1; break;
      case 'Enter': case ' ':
        e.preventDefault();
        this._choose(item);
        return;
      default:
        if (plain && k.length === 1 && this.searchInput) this.searchInput.focus();
        return;
    }
    e.preventDefault();
    if (next >= 0 && next < list.length) this._focusItem(list[next]);
  }
}
