// fork.html: the Fork taken apart in the field and laid flat in its case. One timeline over
// the data's steps: click a step, scrub between them, step with ‹ ›, or play the sequence;
// the camera orbits freely, with presets fitted to every step and Fit for this one.

import '../forms/forms.css';
import './fork.css';
import { caseLitres, formatDims, loadFork, type ForkData } from './data';
import { ForkStage, type ViewName } from './stage';
import { advance, clampStep, ease, jumpSeconds, nearestStep, parseStep, type PlayState } from './timeline';
import { isPlate } from './plates';
import { plateTheme, renderPlate } from './plate';

function el<T extends HTMLElement>(id: string): T {
  const e = document.getElementById(id);
  if (!e) throw new Error(`fork.html is missing #${id}`);
  return e as T;
}

const canvas = el<HTMLCanvasElement>('stage');
const status = el<HTMLParagraphElement>('status');
const slider = el<HTMLInputElement>('pos');
const out = el<HTMLOutputElement>('pos-out');
const play = el<HTMLButtonElement>('play');
const prev = el<HTMLButtonElement>('prev');
const next = el<HTMLButtonElement>('next');
const list = el<HTMLOListElement>('steps');
const count = el<HTMLParagraphElement>('step-count');
const title = el<HTMLHeadingElement>('step-title');
const body = el<HTMLParagraphElement>('step-body');
const caseBox = el<HTMLDListElement>('case');
const caseDims = el<HTMLElement>('case-dims');
const fitButton = el<HTMLButtonElement>('fit');
const viewButtons = [...document.querySelectorAll<HTMLButtonElement>('[data-view]')];
const reduceMotion = window.matchMedia('(prefers-reduced-motion: reduce)').matches;

function fail(msg: string): void {
  status.hidden = false;
  status.classList.add('error');
  status.textContent = msg;
}

function start(data: ForkData): void {
  if (data.steps.some(st => st.name === 'packed')) {
    document.title = data.foldActions ? 'The Fork · folding design study' : 'The Fork · merged design study';
    document.querySelector('.mast .sub')!.textContent = '· design review · HOLD';
    document.querySelector('#case dt')!.textContent = 'Bundle · L × W × H';
    const back = document.querySelector('.mast .back');
    if (back) back.textContent = 'Travel reference · five sizes';
  }
  const n = data.steps.length;
  const last = n - 1;
  const paper = getComputedStyle(document.documentElement).getPropertyValue('--paper').trim() || '#f3eee3';
  const stage = new ForkStage(canvas, paper);
  const params = new URLSearchParams(location.search);
  let view: ViewName = 'three-quarter';
  let s = parseStep(params.get('step'), n);
  let playing = false;
  let playState: PlayState = { s, hold: 0 };
  let jump: { from: number; to: number; t: number; dur: number } | null = null;
  let shown = -1;

  slider.max = String(last);
  slider.disabled = n < 2;
  caseDims.textContent = formatDims(data.box);
  caseBox.title = `${caseLitres(data.box).toFixed(1)} L inside`;
  caseBox.hidden = false;

  const buttons = data.steps.map((st, i) => {
    const li = document.createElement('li');
    const b = document.createElement('button');
    b.type = 'button';
    b.className = 'step';
    b.dataset.name = st.name;
    const num = document.createElement('span');
    num.className = 'num';
    num.textContent = String(i + 1).padStart(2, '0');
    const t = document.createElement('span');
    t.className = 'name';
    t.textContent = st.title;
    b.append(num, t);
    b.addEventListener('click', () => { setPlaying(false); goTo(i); });
    li.append(b);
    list.append(li);
    return b;
  });

  function render(): void {
    stage.setStep(s);
    slider.value = String(s);
    const i = nearestStep(s, n);
    out.textContent = `${i + 1} / ${n}`;
    const between = Math.abs(s - i) > 0.02;
    // a progress fill on the track
    slider.style.setProperty('--fill', `${last ? (s / last) * 100 : 0}%`);
    if (i !== shown) {
      shown = i;
      const st = data.steps[i]!;
      count.textContent = `Step ${i + 1} of ${n}`;
      title.textContent = st.title;
      body.textContent = st.body;
      buttons.forEach((b, k) => {
        b.setAttribute('aria-current', k === i ? 'step' : 'false');
        b.classList.toggle('done', k < i);
      });
      buttons[i]!.scrollIntoView({ block: 'nearest', inline: 'nearest', behavior: reduceMotion ? 'auto' : 'smooth' });
      const url = new URL(location.href);
      url.searchParams.set('step', String(i + 1));
      if (location.protocol.startsWith('http')) history.replaceState(null, '', url);
    }
    document.body.classList.toggle('moving', between);
    prev.disabled = s <= 0;
    next.disabled = s >= last;
  }

  function setS(v: number): void {
    s = clampStep(v, n);
    render();
  }

  function goTo(i: number): void {
    const to = clampStep(i, n);
    if (reduceMotion || to === s) { jump = null; setS(to); stage.fitCurrent(false); setPlaying(false); return; }
    stage.setView(view, true);
    jump = { from: s, to, t: 0, dur: jumpSeconds(to - s) };
  }

  function setPlaying(on: boolean): void {
    playing = on && n > 1;
    if (playing) {
      jump = null;
      stage.setView(view, !reduceMotion);
      if (s >= last) setS(0);
      playState = { s, hold: Number.isInteger(s) ? 0.35 : 0 };
    }
    play.textContent = playing ? 'Pause' : s >= last && n > 1 ? 'Replay' : 'Play';
    play.setAttribute('aria-pressed', String(playing));
  }

  function setView(v: ViewName, animate = !reduceMotion): void {
    view = v;
    for (const b of viewButtons) b.setAttribute('aria-pressed', String(b.dataset.view === v));
    stage.setView(v, animate);
  }

  const target = (): number => (jump ? jump.to : s);
  prev.addEventListener('click', () => { setPlaying(false); goTo(Math.ceil(target() - 1e-6) - 1); });
  next.addEventListener('click', () => { setPlaying(false); goTo(Math.floor(target() + 1e-6) + 1); });
  slider.addEventListener('input', () => { setPlaying(false); jump = null; stage.setView(view, false); setS(Number(slider.value)); });
  slider.addEventListener('change', () => {
    // let go between steps: settle on the nearest
    const i = nearestStep(s, n);
    if (Math.abs(s - i) > 1e-3) goTo(i);
  });
  play.addEventListener('click', () => setPlaying(!playing));
  fitButton.addEventListener('click', () => stage.fitCurrent(!reduceMotion));
  for (const b of viewButtons) b.addEventListener('click', () => setView(b.dataset.view as ViewName));
  window.addEventListener('keydown', (e) => {
    if (e.metaKey || e.ctrlKey || e.altKey) return;
    const t = e.target as HTMLElement;
    if (t.closest('textarea, select')) return;
    const onRange = t === slider;
    const k = e.key;
    if (k === 'f' || k === 'F') stage.fitCurrent(!reduceMotion);
    else if (k === ' ' && !t.closest('button, a')) { e.preventDefault(); setPlaying(!playing); }
    else if ((k === 'ArrowRight' || k === 'ArrowLeft') && !onRange) {
      e.preventDefault();
      (k === 'ArrowRight' ? next : prev).click();
    } else if (k === 'Home' && !onRange) { setPlaying(false); goTo(0); }
    else if (k === 'End' && !onRange) { setPlaying(false); goTo(last); }
    else if (/^[1-9]$/.test(k) && Number(k) <= n) { setPlaying(false); goTo(Number(k) - 1); }
  });
  new ResizeObserver(() => stage.resize()).observe(canvas);

  stage.load(data, view);
  setS(s);
  stage.fitCurrent(false);
  setPlaying(false);
  status.hidden = true;

  let lastT = performance.now();
  const loop = (now: number): void => {
    const dt = Math.min(0.1, (now - lastT) / 1000);
    lastT = now;
    if (playing) {
      const r = advance(playState, dt, n);
      playState = r;
      setS(r.s);
      if (r.done) setPlaying(false);
    } else if (jump) {
      jump.t = Math.min(1, jump.t + dt / jump.dur);
      setS(jump.from + (jump.to - jump.from) * ease(jump.t));
      if (jump.t >= 1) { jump = null; stage.fitCurrent(true); setPlaying(false); }
    }
    stage.tick(dt);
    requestAnimationFrame(loop);
  };
  requestAnimationFrame(loop);
}

/** ``?plate=<id>``: one still plate for the shooting script, not the interactive page. */
async function plate(data: ForkData, id: string): Promise<void> {
  if (!isPlate(id)) throw new Error(`No plate "${id}"`);
  const q = new URLSearchParams(location.search);
  const theme = plateTheme(q.get('theme'));
  document.documentElement.classList.add('plate-mode');
  document.documentElement.dataset.theme = theme;
  const samples = Math.min(512, Math.max(1, Number(q.get('samples')) || 96));
  await document.fonts.ready;
  // ?dir=x,y,z: try another camera direction (tuning only; the stills use the plate's own)
  const dir = q.get('dir')?.split(',').map(Number);
  const opts = dir?.length === 3 && dir.every(Number.isFinite) ? { dir: dir as [number, number, number] } : {};
  await renderPlate(data, id, { theme, samples, ...opts });
  document.body.dataset.plate = 'ready';
}

const params = new URLSearchParams(location.search);
const plateId = params.get('plate');
const scene = params.get('design') === 'travel' ? 'fork-travel.json' : 'fork.json';
loadFork(`${import.meta.env.BASE_URL}${scene}`)
  .then((data) => (plateId ? plate(data, plateId) : start(data)))
  .catch((e: unknown) => {
    console.error(e);
    if (plateId) {
      document.documentElement.classList.remove('plate-mode');
      document.body.dataset.plate = 'error';
    }
    fail(`Couldn't load the Fork. ${e instanceof Error ? e.message : String(e)}`);
  });
