// forms.html: the wine pourer's forms compared on one stage. A design switcher that also
// carries each one's wood and cost, one θ shared by every design (scrub or play), camera
// presets, and the cover and bottle shown, hidden or see-through. A design with sizes swaps
// its bottle, seats, straps and pegs per size and reads out the size's settings; one with a
// packed scene shows it flat. The camera, θ, size and what's shown are kept when the design
// or size changes, so the forms compare like for like.

import './forms.css';
import { formatLitres, formatSaving, formatTheta, woodShares } from './compare';
import { loadForms, type FormsData, type Role, type SizeKey, type Variant } from './data';
import {
  assembledParts, effectiveMode, fittingOf, initialDesign, parseMode, parseSize, scrollArrows, settingRows, type Mode,
} from './fittings';
import { clampTheta, sweep } from './pose';
import { FormsStage, type ViewName } from './stage';

const PLAY_DEG_PER_S = 22;

function el<T extends HTMLElement>(id: string): T {
  const e = document.getElementById(id);
  if (!e) throw new Error(`forms.html is missing #${id}`);
  return e as T;
}

const canvas = el<HTMLCanvasElement>('stage');
const status = el<HTMLParagraphElement>('status');
const slider = el<HTMLInputElement>('theta');
const out = el<HTMLOutputElement>('theta-out');
const play = el<HTMLButtonElement>('play');
const list = el<HTMLOListElement>('designs');
const vName = el<HTMLHeadingElement>('v-name');
const vMech = el<HTMLParagraphElement>('v-mech');
const vNote = el<HTMLParagraphElement>('v-note');
const sizesWrap = el<HTMLDivElement>('sizes-wrap');
const sizesSeg = el<HTMLDivElement>('sizes');
const readout = el<HTMLDListElement>('readout');
const sizeOnly = el<HTMLParagraphElement>('size-only');
const modeSeg = el<HTMLDivElement>('mode');
const modeButtons = [...modeSeg.querySelectorAll<HTMLButtonElement>('[data-mode]')];
const ghost = el<HTMLInputElement>('ghost-bottle');
const showBottle = el<HTMLInputElement>('show-bottle');
const fitButton = el<HTMLButtonElement>('fit');
const prev = el<HTMLButtonElement>('designs-prev');
const next = el<HTMLButtonElement>('designs-next');
const viewButtons = [...document.querySelectorAll<HTMLButtonElement>('[data-view]')];
const toggles: [Role, HTMLInputElement][] = [
  ['guard', el<HTMLInputElement>('show-guard')],
  ['bottle', showBottle],
];

const reduceMotion = window.matchMedia('(prefers-reduced-motion: reduce)').matches;

function fail(msg: string): void {
  status.hidden = false;
  status.classList.add('error');
  status.textContent = msg;
}

function designButton(v: Variant, share: number, index: number): HTMLLIElement {
  const li = document.createElement('li');
  const b = document.createElement('button');
  b.type = 'button';
  b.className = 'pick';
  b.dataset.key = v.key;
  b.setAttribute('aria-pressed', 'false');
  b.title = `${v.name} (${index + 1})`;
  const name = document.createElement('span');
  name.className = 'name';
  name.textContent = v.name;
  const mech = document.createElement('span');
  mech.className = 'mech';
  mech.textContent = v.mechanism;
  const bar = document.createElement('span');
  bar.className = 'bar';
  const fill = document.createElement('i');
  fill.style.transform = `scaleX(${share})`;
  bar.append(fill);
  const figs = document.createElement('span');
  figs.className = 'figs';
  const wood = document.createElement('span');
  const wb = document.createElement('b');
  wb.textContent = formatLitres(v.wood_l);
  wood.append(wb, ' wood');
  const saving = document.createElement('span');
  saving.textContent = formatSaving(v.saving);
  const budget = document.createElement('span');
  budget.textContent = v.budget;
  figs.append(wood, saving, budget);
  b.append(name, mech, bar, figs);
  li.append(b);
  return li;
}

function start(data: FormsData): void {
  const stage = new FormsStage(canvas, getComputedStyle(document.documentElement).getPropertyValue('--paper').trim() || '#f3eee3');
  const variants = data.variants;
  if (variants.length === 1 && variants[0]!.key === 'travel') {
    list.closest<HTMLElement>('.picker')!.hidden = true;
    document.querySelector('h1')!.textContent = 'Bottle fit';
  }
  const byKey = new Map(variants.map((v) => [v.key, v]));
  const params = new URLSearchParams(location.search);

  let current: Variant = initialDesign(variants, params.get('design'));
  let size: SizeKey = parseSize(params.get('size'));
  let mode: Mode = parseMode(params.get('mode'));
  let theta = clampTheta(Number(params.get('theta') ?? 18) || 0);
  let dir: 1 | -1 = 1;
  let playing = false;
  let view: ViewName = 'three-quarter';

  // the toggles only for roles some design has
  const hasRole = (role: Role): boolean =>
    variants.some((v) => [...assembledParts(v), ...(v.packed ?? [])].some((p) => p.role === role));
  for (const [role, input] of toggles) {
    const label = input.closest('label');
    if (label) label.hidden = !hasRole(role);
  }

  const shares = woodShares(variants);
  list.replaceChildren(...variants.map((v, i) => designButton(v, shares.get(v.key) ?? 0, i)));
  const picks = [...list.querySelectorAll<HTMLButtonElement>('.pick')];

  // the sizes, labelled from the first design that has them
  const sized = variants.find((v) => v.fittings?.length);
  const sizeButtons = (sized?.fittings ?? []).map((f) => {
    const b = document.createElement('button');
    b.type = 'button';
    b.setAttribute('role', 'radio');
    b.dataset.size = f.key;
    b.textContent = f.label;
    return b;
  });
  sizesSeg.replaceChildren(...sizeButtons);
  sizesWrap.hidden = !sized;
  modeSeg.hidden = !variants.some((v) => v.packed?.length);

  const packedNow = (): boolean => effectiveMode(current, mode) === 'packed';

  /** The controls and caption for what's on stage: design, size and mode. */
  const spread = el<HTMLInputElement>('spread');
  spread.addEventListener('input', () => stage.spread(Number(spread.value) / 100));
  function refresh(): void {
    const packed = packedNow();
    const f = fittingOf(current, size);
    stage.show(current, size, mode);
    el('spread-row').hidden = !packed;
    slider.closest<HTMLElement>('.scrub')!.hidden = packed;
    if (packed) {
      stage.spread(Number(spread.value) / 100);
      el('pack-size').textContent = (current.packed_note ?? '').split(' · ')[0]!;
    }
    const guard = el<HTMLInputElement>('show-guard');
    const shown = packed ? current.packed! : current.parts;
    guard.disabled = !shown.some((p) => p.role === 'guard');
    guard.closest('label')!.style.opacity = guard.disabled ? '0.45' : '1';
    // the bottle's toggles: a packed scene has no bottle
    for (const input of [showBottle, ghost]) input.closest('label')!.hidden = packed || !hasRole('bottle');
    ghost.disabled = !showBottle.checked;
    ghost.closest('label')!.style.opacity = ghost.disabled ? '0.45' : '1';
    for (const b of picks) b.setAttribute('aria-pressed', String(b.dataset.key === current.key));
    for (const b of sizeButtons) {
      const on = b.dataset.size === size;
      b.setAttribute('aria-checked', String(on));
      b.setAttribute('aria-pressed', String(on));
      b.tabIndex = on ? 0 : -1;
    }
    // sizes: the selector for a design that has them, a plain note for a 6 L-only one,
    // nothing while packed
    sizesSeg.hidden = packed || !f;
    readout.hidden = packed || !f;
    el('axis-key').hidden = packed || !f;
    sizeOnly.hidden = packed || !!f;
    sizesWrap.classList.toggle('off', packed);
    if (f) {
      readout.replaceChildren(...settingRows(f).flatMap((r) => {
        const dt = document.createElement('dt');
        dt.textContent = r.label;
        const dd = document.createElement('dd');
        dd.textContent = r.value;
        return [dt, dd];
      }));
    }
    modeSeg.classList.toggle('na', !current.packed?.length);
    for (const b of modeButtons) {
      b.setAttribute('aria-pressed', String(b.dataset.mode === (packed ? 'packed' : 'assembled')));
      b.disabled = b.dataset.mode === 'packed' && !current.packed?.length;
    }
    // a packed scene doesn't move
    slider.disabled = packed;
    play.disabled = packed;
    if (packed) setPlaying(false);
    vName.textContent = current.name;
    vMech.textContent = current.mechanism + (f && !packed ? ` · ${f.label}` : '');
    vNote.textContent = packed ? (current.packed_note ?? current.note) : current.note;
    document.title = `${current.name}: pourer forms`;
    const q = new URLSearchParams(location.search);
    q.set('design', current.key);
    if (sized) q.set('size', size); else q.delete('size');
    if (mode === 'packed') q.set('mode', 'packed'); else q.delete('mode');
    if (location.protocol.startsWith('http')) history.replaceState(null, '', `${location.pathname}?${q}${location.hash}`);
  }

  function select(v: Variant): void {
    current = v;
    refresh();
    picks.find((b) => b.dataset.key === v.key)?.scrollIntoView({ block: 'nearest', inline: 'nearest', behavior: reduceMotion ? 'auto' : 'smooth' });
  }

  function setSize(s: SizeKey): void {
    if (s === size) return;
    size = s;
    refresh();
  }

  function setMode(m: Mode): void {
    if (m === mode && effectiveMode(current, m) === stage.currentMode) return;
    mode = m;
    refresh();
  }

  // the design strip: arrows when it overflows
  function updateArrows(): void {
    const a = scrollArrows(list.scrollLeft, list.clientWidth, list.scrollWidth);
    prev.hidden = !a.prev;
    next.hidden = !a.next;
  }
  const nudge = (d: 1 | -1): void => list.scrollBy({ left: d * list.clientWidth * 0.8, behavior: reduceMotion ? 'auto' : 'smooth' });
  prev.addEventListener('click', () => nudge(-1));
  next.addEventListener('click', () => nudge(1));
  list.addEventListener('scroll', updateArrows, { passive: true });
  new ResizeObserver(updateArrows).observe(list);

  function setTheta(t: number, fromSlider = false): void {
    theta = clampTheta(t);
    if (!fromSlider) slider.value = theta.toFixed(1);
    out.textContent = formatTheta(theta);
    stage.setTheta(theta);
  }

  function setPlaying(p: boolean): void {
    playing = p;
    play.textContent = p ? 'Pause' : 'Play';
    play.setAttribute('aria-pressed', String(p));
  }

  function setView(v: ViewName, animate = !reduceMotion): void {
    view = v;
    for (const b of viewButtons) b.setAttribute('aria-pressed', String(b.dataset.view === v));
    stage.setView(v, animate);
  }

  const joints = el<HTMLInputElement>('joints');
  joints.addEventListener('change', () => stage.setJoints(joints.checked));

  // wire
  sizesSeg.addEventListener('click', (e) => {
    const b = (e.target as HTMLElement).closest<HTMLButtonElement>('[data-size]');
    if (b) setSize(b.dataset.size as SizeKey);
  });
  sizesSeg.addEventListener('keydown', (e) => {
    if (!['ArrowLeft', 'ArrowRight', 'ArrowUp', 'ArrowDown', 'Home', 'End'].includes(e.key)) return;
    e.preventDefault();
    e.stopPropagation();
    const i = sizeButtons.findIndex((b) => b.dataset.size === size);
    const n = sizeButtons.length;
    const j = e.key === 'Home' ? 0 : e.key === 'End' ? n - 1
      : (i + (e.key === 'ArrowLeft' || e.key === 'ArrowUp' ? -1 : 1) + n) % n;
    const b = sizeButtons[j];
    if (b) { setSize(b.dataset.size as SizeKey); b.focus(); }
  });
  modeSeg.addEventListener('click', (e) => {
    const b = (e.target as HTMLElement).closest<HTMLButtonElement>('[data-mode]');
    if (b && !b.disabled) setMode(b.dataset.mode as Mode);
  });
  fitButton.addEventListener('click', () => stage.fitCurrent(!reduceMotion));
  ghost.addEventListener('change', () => stage.setGhost(ghost.checked));
  showBottle.addEventListener('change', () => refresh());
  list.addEventListener('click', (e) => {
    const b = (e.target as HTMLElement).closest<HTMLButtonElement>('.pick');
    const v = b && byKey.get(b.dataset.key ?? '');
    if (v && v !== current) select(v);
  });
  slider.addEventListener('input', () => {
    setPlaying(false);
    setTheta(Number(slider.value), true);
  });
  play.addEventListener('click', () => { if (!packedNow()) setPlaying(!playing); });
  for (const b of viewButtons) b.addEventListener('click', () => setView(b.dataset.view as ViewName));
  for (const [role, input] of toggles) {
    input.addEventListener('change', () => stage.setRoleVisible(role, input.checked));
  }
  window.addEventListener('keydown', (e) => {
    if (e.metaKey || e.ctrlKey || e.altKey) return;
    const t = e.target as HTMLElement;
    if (t.closest('input, select, textarea')) return;
    const k = e.key.toLowerCase();
    if (k === 'f') { stage.fitCurrent(!reduceMotion); return; }
    if (k === 'b' && !showBottle.closest('label')!.hidden) { showBottle.click(); return; }
    if (k === 'g' && !ghost.closest('label')!.hidden && !ghost.disabled) { ghost.click(); return; }
    if (k === 'p' && current.packed?.length) { setMode(packedNow() ? 'assembled' : 'packed'); return; }
    if (e.key === ' ' && !t.closest('button, a')) {
      e.preventDefault();
      if (!packedNow()) setPlaying(!playing);
    } else if (/^[1-9]$/.test(e.key)) {
      const v = variants[Number(e.key) - 1];
      if (v) select(v);
    } else if (e.key === 'ArrowLeft' || e.key === 'ArrowRight') {
      if (t.closest('button, a')) return;
      if (packedNow()) return;
      setPlaying(false);
      setTheta(theta + (e.key === 'ArrowRight' ? 1 : -1) * (e.shiftKey ? 10 : 1));
    }
  });
  new ResizeObserver(() => stage.resize()).observe(canvas);

  // first frame
  stage.frame(variants, view);
  for (const [role, input] of toggles) stage.setRoleVisible(role, input.checked);
  select(current);
  setTheta(theta);
  setView(view, false);
  setPlaying(false);
  status.hidden = true;

  let last = performance.now();
  const loop = (now: number): void => {
    const dt = Math.min(0.1, (now - last) / 1000);
    last = now;
    if (playing) {
      const s = sweep(theta, dir, dt, PLAY_DEG_PER_S);
      dir = s.dir;
      setTheta(s.theta);
    }
    stage.tick(dt);
    requestAnimationFrame(loop);
  };
  requestAnimationFrame(loop);
}

const study = new URLSearchParams(location.search).get('design') === 'travel' ? 'fork-sizes' : 'pourer-forms';
loadForms(`${import.meta.env.BASE_URL}${study}.json`)
  .then(start)
  .catch((e: unknown) => {
    console.error(e);
    fail(`Couldn't load the forms. ${e instanceof Error ? e.message : String(e)}`);
  });
