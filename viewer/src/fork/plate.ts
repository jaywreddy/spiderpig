// fork.html?plate=<id>&theme=light|dark: one render plate, laid out at a fixed size for
// spiderpig/fork_merged_render.py to shoot. The studio renders each view as a still; the
// words, callouts and dimension lines are HTML and SVG over it, placed from the same camera.
// Sets body[data-plate] to "ready" (or "error") when done.

import './plate.css';
import type { ForkData, ForkDim, ForkPart, Vec3 } from './data';
import {
  CALLOUTS, boxAt, dimsOf, focusPoints, kitLines, kitTotals, matches, mm, plateSpec, tiltText, type PlateId, type PlatePart,
  type PlateSpec, type PlateView,
} from './plates';
import { FULL, Studio, type Safe, type Shot, type ThemeName } from './studio';

const SVG = 'http://www.w3.org/2000/svg';

function h<K extends keyof HTMLElementTagNameMap>(tag: K, cls: string, text?: string): HTMLElementTagNameMap[K] {
  const e = document.createElement(tag);
  if (cls) e.className = cls;
  if (text !== undefined) e.textContent = text;
  return e;
}

function svgEl(tag: string, attrs: Record<string, string | number>): SVGElement {
  const e = document.createElementNS(SVG, tag);
  for (const [k, v] of Object.entries(attrs)) e.setAttribute(k, String(v));
  return e;
}

interface Panel {
  el: HTMLDivElement;
  canvas: HTMLCanvasElement;
  svg: SVGSVGElement;
  labels: HTMLDivElement;
  w: number;
  h: number;
}

function panel(root: HTMLElement, x: number, y: number, w: number, hgt: number): Panel {
  const el = h('div', 'panel');
  Object.assign(el.style, { left: `${x}px`, top: `${y}px`, width: `${w}px`, height: `${hgt}px` });
  const canvas = h('canvas', '');
  const svg = document.createElementNS(SVG, 'svg') as SVGSVGElement;
  svg.setAttribute('class', 'ink');
  svg.setAttribute('viewBox', `0 0 ${w} ${hgt}`);
  const labels = h('div', 'labels');
  el.append(canvas, svg, labels);
  root.append(el);
  return { el, canvas, svg, labels, w, h: hgt };
}

const KICKER = 'Fork pourer, merged design';

function head(spec: PlateSpec, lede: string, note = ''): HTMLElement {
  const hd = h('header', 'plate-head');
  hd.append(h('p', 'kicker', spec.fold ? 'Fork pourer · folding study' : KICKER), h('h1', '', spec.head));
  if (lede) hd.append(h('p', 'lede', lede));
  if (note) hd.append(h('p', 'note', note));
  return hd;
}

function foot(spec: PlateSpec, measure = ''): HTMLElement {
  const f = h('footer', 'plate-foot');
  const left = h('span', 'measure', measure);
  const right = h('span', spec.provisional ? 'prov' : '',
    spec.missing.length
      ? `Provisional: the scene has no ${spec.missing.slice(0, 3).join(', ')}${spec.missing.length > 3 ? '…' : ''}; an earlier step stands in`
      : spec.provisional ? 'Provisional geometry: the scene is not final'
      : spec.fold ? 'Design study · qualification pending'
      : `View ${spec.n}`);
  f.append(left, right);
  return f;
}

/** A scene label shortened for a callout or the kit's key: up to the first comma, colon or bracket. */
export function shortLabel(s: string, max = 34, parts = 1): string {
  const bits = s.replace(/\s*\([^)]*\)/g, '').split(/,|:|;/).map((b) => b.trim()).filter(Boolean);
  const cut = bits.slice(0, parts).join(', ') || s.trim();
  const t = cut.length > max ? `${cut.slice(0, max - 1).trimEnd()}…` : cut;
  return t.charAt(0).toUpperCase() + t.slice(1);
}

const bare = (s: string): string => s.toLowerCase().replace(/[^a-z0-9]+/g, '');

/** The plate's lede and note from its step: the title unless it only repeats the head. */
function words(spec: PlateSpec, st: { title: string; body: string }): [string, string] {
  const t = bare(st.title);
  if (!t || bare(spec.head).includes(t) || t.includes(bare(spec.head))) return [sentence(st.body), ''];
  return [sentence(st.title), st.body];
}

function sentence(s: string): string {
  const t = s.trim();
  return t && !/[.!?]$/.test(t) ? `${t}.` : t;
}

/** Render one view into a panel's canvas at the device's pixel ratio. */
async function draw(studio: Studio, p: Panel, shot: Shot, samples: number): Promise<void> {
  const dpr = window.devicePixelRatio || 1;
  const w = Math.round(p.w * dpr), hh = Math.round(p.h * dpr);
  const src = await studio.shoot(shot, w, hh, samples);
  p.canvas.width = w;
  p.canvas.height = hh;
  p.canvas.getContext('2d')!.drawImage(src, 0, 0);
}

// ---- callouts ---------------------------------------------------------------------------

interface Callout { text: string; sub?: string; pts: [number, number][] }

/**
 * Labels in two columns beside the subject, each on a leader with a knee. A part whose
 * projected centre lies left of ``split`` goes to the left column, else the right; its
 * leader starts at the part's outermost point on that side (its silhouette), so leaders
 * stay short and do not cross the machine. Sorted by height and spread apart.
 */
function callouts(p: Panel, items: Callout[], leftX: number, rightX: number, split: number, gap = 46, minLeftY = 0): void {
  const mid = (c: Callout): [number, number] => [
    c.pts.reduce((n, q) => n + q[0], 0) / c.pts.length, c.pts.reduce((n, q) => n + q[1], 0) / c.pts.length];
  const live = items.filter((c) => c.pts.length);
  // more than four: split at the callouts' own median, so the columns balance
  if (live.length > 4) {
    const xs = live.map((c) => mid(c)[0]).sort((a, b) => a - b);
    split = (xs[Math.floor((xs.length - 1) / 2)]! + xs[Math.floor(xs.length / 2)]!) / 2 + 0.5;
  }
  const taken: [number, number][] = [];
  const placed = live.map((c) => {
    const [cx, cy] = mid(c);
    const side = cx < split ? 'left' : 'right';
    const sorted = [...c.pts].sort((a, b) => (side === 'left' ? a[0] - b[0] : b[0] - a[0]));
    const edge = sorted.slice(0, Math.max(1, Math.ceil(sorted.length * 0.04)));
    edge.sort((a, b) => Math.abs(a[1] - cy) - Math.abs(b[1] - cy));
    // a third of the way from the middle to the silhouette: on the part, leader short
    const goal: [number, number] = [cx + (edge[0]![0] - cx) * 0.65, cy];
    // nearest the goal, but never on top of another callout's anchor
    const byGoal = [...c.pts].sort((a, b) => Math.hypot(a[0] - goal[0], a[1] - goal[1]) - Math.hypot(b[0] - goal[0], b[1] - goal[1]));
    const at = byGoal.find((q) => taken.every((t) => Math.hypot(t[0] - q[0], t[1] - q[1]) >= 40)) ?? byGoal[0]!;
    taken.push(at);
    return { ...c, side, at };
  });
  for (const side of ['left', 'right'] as const) {
    const list = placed.filter((c) => c.side === side);
    list.sort((a, b) => a.at[1] - b.at[1]);
    const ys = list.map((c) => (side === 'left' ? Math.max(minLeftY, c.at[1]) : c.at[1]));
    for (let i = 1; i < ys.length; i++) ys[i] = Math.max(ys[i]!, ys[i - 1]! + gap);
    const over = ys.length ? ys[ys.length - 1]! - (p.h - 90) : 0;
    if (over > 0) for (let i = 0; i < ys.length; i++) ys[i] = ys[i]! - over;
    for (let i = ys.length - 2; i >= 0; i--) ys[i] = Math.min(ys[i]!, ys[i + 1]! - gap);
    if (side === 'left' && ys.length && ys[0]! < minLeftY) {
      const d = minLeftY - ys[0]!;
      for (let i = 0; i < ys.length; i++) ys[i] = ys[i]! + d;
    }
    list.forEach((c, i) => {
      const y = ys[i]!;
      // the right column never runs past the plate (labels cap at 260 px)
      const lx = side === 'left' ? leftX : Math.min(rightX, p.w - 64 - 260);
      const dx = side === 'left' ? -1 : 1;
      // out from the part, then level to the label
      const knee = Math.abs(y - c.at[1]) < 2 ? c.at[0] + dx * 24 : c.at[0] + dx * Math.max(24, Math.abs(y - c.at[1]) * 0.6);
      const kneeX = side === 'left' ? Math.max(knee, lx + 16) : Math.min(knee, lx - 16);
      p.svg.append(svgEl('path', { d: `M ${c.at[0]} ${c.at[1]} L ${kneeX} ${y} L ${lx - dx * 8} ${y}` }));
      p.svg.append(svgEl('circle', { cx: c.at[0], cy: c.at[1], r: 3.2 }));
      const lab = h('div', `callout ${side}`, c.text);
      if (c.sub) lab.append(h('small', '', c.sub));
      Object.assign(lab.style, { left: `${lx}px`, top: `${y}px` });
      p.labels.append(lab);
    });
  }
}

/**
 * The projected points of the parts matching ``test`` that the camera actually sees (a ray
 * test per sampled vertex), so a leader never ends on a hidden part; none when all are hidden.
 */
function projected(studio: Studio, shot: Shot, p: Panel, test: (q: ForkPart) => boolean, parts: readonly ForkPart[]): [number, number][] {
  const out: [number, number][] = [];
  for (const q of parts) {
    if (!test(q)) continue;
    const all = studio.points((r) => r === q, 1);
    const stride = Math.max(1, Math.floor(all.length / 3 / 80));
    const some: number[] = [];
    for (let i = 0; i < all.length; i += 3 * stride) some.push(all[i]!, all[i + 1]!, all[i + 2]!);
    const vis = studio.seen(shot, p.w, p.h, q, some);
    for (let i = 0; i < vis.length; i += 3) out.push(studio.project(shot, p.w, p.h, [vis[i]!, vis[i + 1]!, vis[i + 2]!]));
  }
  return out;
}

// ---- the plates -------------------------------------------------------------------------

export interface PlateOptions { theme: ThemeName; samples: number; dir?: Vec3 }

function sharedShot(studio: Studio, views: readonly PlateView[], w: number, hh: number, safe: Safe,
  hide: (p: ForkPart) => boolean): Shot {
  const pts: number[] = [];
  for (const v of views) {
    studio.pose(v.step, hide);
    for (const x of studio.points(v.focus ? (q) => v.focus!.includes(q.role) : undefined, 3)) pts.push(x);
  }
  return studio.fit(pts, views[0]!.dir, views[0]!.fov, w, hh, safe);
}

export async function renderPlate(data: ForkData, id: PlateId, opts: PlateOptions): Promise<void> {
  const spec = plateSpec(id, data);
  const [W, H] = spec.size;
  const root = h('div', 'plate');
  root.dataset.plate = id;
  Object.assign(root.style, { width: `${W}px`, height: `${H}px` });
  document.body.append(root);
  const studio = new Studio(opts.theme);
  studio.load(data);
  const parts = data.parts as PlatePart[];
  const none = (): boolean => false;
  const step = (v: PlateView): ForkData['steps'][number] => data.steps[v.step]!;
  if (opts.dir) for (const v of spec.views) v.dir = opts.dir;

  if (id === 'limiter' || id === 'hero' || id === 'rest' || id === 'pour' || id === 'drive' || id === 'packed' || id === 'kit') {
    const v = spec.views[0]!;
    const p = panel(root, 0, 0, W, H);
    const hide = id === 'drive' ? (q: ForkPart) => !!q.group && (
      (q.group !== 'drive' && q.key !== 'shoe') || q.role === 'base' || q.body === 'tray'
      || /^(rib|frame|post-inner|runner|link)/.test(q.key ?? '')
      || /^(driven lip|X,|X pivot)/i.test(q.where ?? '')
    ) : none;
    studio.pose(v.step, hide);
    const safe: Safe = id === 'hero' ? { x0: 0.3, y0: 0.06, x1: 0.84, y1: 0.93 }
      : id === 'drive' || id === 'limiter' ? { x0: 0.36, y0: 0.1, x1: 0.8, y1: 0.88 }
        : id === 'packed' ? { x0: 0.4, y0: 0.16, x1: 0.92, y1: 0.84 }
          : id === 'kit' ? { x0: 0.04, y0: 0.2, x1: 0.96, y1: 0.63 }
            : { x0: 0.34, y0: 0.12, x1: 0.95, y1: 0.86 };
    const focus = v.focus ? (q: ForkPart): boolean => v.focus!.includes(q.role) : undefined;
    let fitPts = studio.points(focus, 2);
    if (!fitPts.length) fitPts = studio.points(undefined, 2);
    let shot: Shot;
    if (v.shareKey === 'side') {
      // rest and pour share one camera and scale: the swing plate's
      const both = plateSpec('swing', data).views.map((w) => ({ ...w, dir: v.dir }));
      shot = sharedShot(studio, both, W, H, safe, hide);
      studio.pose(v.step, hide);
    } else {
      shot = studio.fit(fitPts, v.dir, v.fov, W, H, safe);
    }
    await draw(studio, p, shot, opts.samples);
    const st = step(v);
    const visible = parts.filter((q) => studio.points((r) => r === q, 50).length > 0);

    if (id === 'hero') {
      const hd = head(spec, ...words(spec, st));
      root.append(hd);
      const items: Callout[] = notes(studio, shot, p, st);
      if (!items.length) {
        for (const c of CALLOUTS.hero ?? []) {
          const pts = projected(studio, shot, p, (q) => matches(c, q), visible);
          if (pts.length) items.push({ text: c.text, pts });
        }
      }
      callouts(p, items, W * 0.27, W * 0.9, W * (safe.x0 + safe.x1) / 2, 46, hd.offsetTop + hd.offsetHeight + 48);
      root.append(foot(spec));
    } else if (id === 'rest' || id === 'pour') {
      root.append(head(spec, ...words(spec, st)), foot(spec, v.shareKey === 'side'
        ? `Side elevation from the ${v.dir[2] >= 0 ? 'drive' : 'plain'} side`
        : 'From the front, plain side: the mouth over the funnel'));
    } else if (id === 'limiter') {
      const hd = head(spec, ...words(spec, st));
      root.append(hd);
      callouts(p, notes(studio, shot, p, st), W * 0.32, W * 0.86, W * 0.55, 50, hd.offsetTop + hd.offsetHeight + 48);
      root.append(foot(spec, 'Exploded assembly · batch and full assembly tests required before use'));
    } else if (id === 'drive') {
      const hd = head(spec, spec.fold ? st.body : 'The screw moves the nut between the bell plates. The shield, posts and long link are hidden. The guard shoe supports the two recessed bolt heads.');
      root.append(hd);
      const seen = new Set<string>();
      const items: Callout[] = notes(studio, shot, p, st);
      for (const q of visible) {
        if (!['drive-wheel', 'spinner-knob', 'thrust-plate', 'swivel-plate',
          'bell-outer', 'shoe', 'drive-plate'].includes(q.key ?? '') && !/threaded rod/.test(q.key ?? '')) continue;
        const text = calloutText(q);
        if (seen.has(text) || items.length >= 7 || st.notes?.length) continue;
        seen.add(text);
        const pts = projected(studio, shot, p, (r) => calloutText(r) === text, visible);
        if (pts.length) items.push({ text, pts });
      }
      callouts(p, items, W * 0.33, W * 0.86, W * (safe.x0 + safe.x1) / 2, 46, hd.offsetTop + hd.offsetHeight + 48);
      root.append(foot(spec, 'O2 from inner post outward · SAE washer, 15/16 in spacer, lock nut. Shim for free rotation without side play.'));
    } else if (id === 'packed') {
      const b = boxAt(parts, v.step, parts.map((_, i) => i).filter((i) => visible.includes(parts[i]!)));
      root.append(head(spec, ...words(spec, st)));
      let measure = '';
      if (b) {
        const d = dimsOf(b);
        measure = `${mm(d.l)} × ${mm(d.w)} × ${mm(d.h)} mm, ${d.litres.toFixed(1)} L`;
        dimensions(studio, shot, p, b, st.dims);
      }
      root.append(foot(spec, measure ? `The bundle, L × W × H: ${measure}` : ''));
    } else {
      // kit
      if (spec.missing.includes('kit')) {
        root.append(head(spec, 'The scene has no kit step yet.'), foot(spec));
      } else {
        const lines = kitLines(parts, v.step);
        const t = kitTotals(lines);
        const hd = head(spec, `${t.wood} wood pieces and ${t.hardware} pieces of hardware, laid out.`);
        hd.classList.add('wide');
        root.append(hd);
        const shorts = lines.map((l) => shortLabel(l.label, 36));
        // two lines that shorten alike keep their second clause ("Tray rib, drive side")
        const twice = new Set(shorts.filter((t, i) => shorts.indexOf(t) !== i));
        kitLegend(root, studio, shot, p, lines.map((l, i) => ({ text: twice.has(shorts[i]!) ? shortLabel(l.label, 36, 2) : shorts[i]!, qty: l.qty, kind: l.kind, parts: l.parts.map((i) => parts[i]!) })), W, H);
        root.append(foot(spec, `${t.woodLines} wood lines, ${t.hardwareLines} hardware lines`));
      }
    }
  } else if (id === 'swing') {
    const top = 250, padX = 72, gap = 40;
    const pw = (W - 2 * padX - gap) / 2, ph = H - top - 110;
    const ps = spec.views.map((_, i) => panel(root, padX + i * (pw + gap), top, pw, ph));
    const safe: Safe = { x0: 0.04, y0: 0.04, x1: 0.96, y1: 0.96 };
    const shot = sharedShot(studio, spec.views, pw, ph, safe, none);
    for (const [i, v] of spec.views.entries()) {
      studio.pose(v.step, none);
      await draw(studio, ps[i]!, shot, opts.samples);
      const tilt = tiltText(step(v).tilt_deg);
      const lab = h('div', 'viewlabel', `${v.label ?? step(v).title}${tilt ? `, ${tilt}` : ''}`);
      lab.append(h('small', '', step(v).body));
      Object.assign(lab.style, { left: `${padX + i * (pw + gap)}px`, top: `${top + ph + 14}px`, bottom: 'auto' });
      root.append(lab);
    }
    const rule = h('div', 'rule');
    Object.assign(rule.style, { left: `${padX + pw + gap / 2}px`, top: `${top + 20}px`, width: '1px', height: `${ph - 40}px`, position: 'absolute' });
    root.append(rule);
    root.append(head(spec, 'The bottle turns through 80° around the lip. Both elevations use the same scale.'));
    root.append(foot(spec));
  } else if (spec.fold) {
    const count = spec.views.length;
    const gap = 22, top = 190, height = 320, width = (W - 128 - (count - 1) * gap) / count;
    const hd = head(spec, `${count - 1} hand operations · no loose structural parts`);
    hd.classList.add('wide');
    root.append(hd);
    const safe = { x0: 0.035, y0: 0.035, x1: 0.965, y1: 0.965 };
    const shot = sharedShot(studio, spec.views, width, height, safe, none);
    for (const [index, view] of spec.views.entries()) {
      const x = 64 + index * (width + gap);
      const p = panel(root, x, top, width, height);
      studio.pose(view.step, none);
      await draw(studio, p, shot, opts.samples);
      const caption = h('div', 'viewlabel', (index ? index + ' · ' : '') + step(view).title);
      caption.append(h('small', '', step(view).body));
      Object.assign(caption.style, { left: x + 'px', width: width + 'px', top: top + height + 26 + 'px', bottom: 'auto' });
      root.append(caption);
      // Detail row. The carrier moves only 16 mm on engagement.
      const inset = panel(root, x, 670, width, 276);
      const last = index === count - 1;
      const aim: Vec3 = last ? [310, 128, 302]
        : index === 0 ? [0, 32, 0] : index === 1 ? [-24, 14, 270] : [-118, 16, 313];
      const half = last ? 83 : index <= 1 ? 164 : 84;
      const pts: number[] = [];
      for (const dx of [-half, half]) for (const dz of [-half, half]) {
        for (const dy of [0, last ? 62 : 32]) pts.push(aim[0] + dx, aim[1] + dy, aim[2] + dz);
      }
      studio.pose(view.step, q => last
        ? !(['drive-wheel', 'hub-disc', 'spinner-knob'].includes(q.key ?? '') ||
            /^(hub,|hold pawl|handwheel|spinner|thrust outer)/.test(q.where ?? ''))
        : index === 0 ? !(q.key === 'collar' || q.group === 'loose' || q.role === 'base' ||
            (q.where ?? '').includes('funnel') || ['bridge','runner-a'].includes(q.key ?? ''))
        : !(q.role === 'base' || ['guide','bridge','outrigger','runner-b'].includes(q.key ?? '')));
      const dir: Vec3 = last ? [.52,.46,1] : [-.9, 1.4, .65];
      const close = studio.fit(pts, dir, 17, width, 276, FULL);
      await draw(studio, inset, close, opts.samples);
    }
    root.append(foot(spec, 'Empty setup · verify restraint and travel before loading'));
  } else {
    // setup: 4 x 3, the head in the first cell
    root.classList.add('grid');
    const cols = 4, rows = 3, padX = 56, padY = 48, gx = 28, gy = 26;
    const cw = (W - 2 * padX - (cols - 1) * gx) / cols, ch = (H - 2 * padY - (rows - 1) * gy) / rows;
    const cell = (k: number): [number, number] => [padX + (k % cols) * (cw + gx), padY + Math.floor(k / cols) * (ch + gy)];
    const [hx, hy] = cell(0);
    const box = h('div', 'cell');
    Object.assign(box.style, { left: `${hx}px`, top: `${hy}px`, width: `${cw}px`, height: `${ch}px` });
    box.append(head(spec, `${spec.views.length} steps, two people, no tools.`));
    root.append(box);
    // the step number in its own column: a zoomed render runs to the panel's edges
    const capH = 40, numW = 44;
    const safe: Safe = { x0: 0.03, y0: 0.05, x1: 0.97, y1: 0.97 };
    const pw = cw - numW, ph = ch - capH;
    for (const [i, v] of spec.views.entries()) {
      const [x, y] = cell(i + 1);
      const c = h('div', 'cell');
      Object.assign(c.style, { left: `${x}px`, top: `${y}px`, width: `${cw}px`, height: `${ch}px` });
      root.append(c);
      const p = panel(c, numW, 0, pw, ph);
      // each step fitted on its own (loose parts spread far in some), one direction and lens.
      // Step 3 drops the parts set aside on the far table; from step 4 the view zooms on what
      // the step changes (the scene's step camera), the rest of the machine as context.
      const at = (q: ForkPart): number => q.frames[v.step]?.[0] ?? 0;
      studio.pose(v.step, (q) => (i === 2 && at(q) < -420) || (i > 2 && (q.group === 'loose' ||
        Math.abs(q.frames[v.step]?.[2] ?? 0) > 525 || at(q) > 660 || at(q) < -420)));
      const zoom = focusPoints(v.stepName, step(v).camera);
      // a zoomed step looks from the scene's own direction for it (a joint the drive box hides)
      const dir = zoom && !opts.dir ? step(v).camera!.dir : v.dir;
      const shot = studio.fit(zoom ?? studio.points(undefined, 3), dir, v.fov, pw, ph, safe);
      await draw(studio, p, shot, Math.max(32, Math.round(opts.samples / 2)));
      c.append(h('span', 'num', String(i + 1)), h('p', 'cap', step(v).title));
      const cap = c.lastElementChild as HTMLElement;
      cap.style.margin = '0';
      if (i < spec.views.length - 1 && (i + 2) % cols !== 0) {
        const rule = h('div', 'rule');
        Object.assign(rule.style, { left: `${x + cw + gx / 2}px`, top: `${y + 16}px`, width: '1px', height: `${ch - 32}px` });
        root.append(rule);
      }
    }
    const f = foot(spec);
    Object.assign(f.style, { bottom: '14px', left: `${padX}px`, right: `${padX}px` });
    root.append(f);
  }
}

// ---- dimensions and kit labels ----------------------------------------------------------

/** L x W x H dimension lines on the box's edges nearest the camera, offset outward. */
function dimensions(studio: Studio, shot: Shot, p: Panel, b: { min: Vec3; max: Vec3 }, given?: ForkDim[]): void {
  const P = (v: Vec3): [number, number] => studio.project(shot, p.w, p.h, v);
  const [x0, y0, z0] = b.min, [x1, y1, z1] = b.max;
  // the box, dashed
  const corners: Vec3[] = [];
  for (const x of [x0, x1]) for (const y of [y0, y1]) for (const z of [z0, z1]) corners.push([x, y, z]);
  const edges = [[0, 1], [2, 3], [4, 5], [6, 7], [0, 2], [1, 3], [4, 6], [5, 7], [0, 4], [1, 5], [2, 6], [3, 7]];
  for (const [a, c] of edges) {
    const [ax, ay] = P(corners[a!]!), [cx, cy] = P(corners[c!]!);
    p.svg.append(svgEl('line', { x1: ax, y1: ay, x2: cx, y2: cy, class: 'ghost' }));
  }
  if (given?.length) {
    for (const d of given) dimLine(p, P(d.a), P(d.b), null, null, d.text);
    return;
  }
  // the bottom corner nearest the camera
  const near = (lo: number, hi: number, cam: number): [number, number] => (Math.abs(cam - lo) < Math.abs(cam - hi) ? [lo, -1] : [hi, 1]);
  const [nx, sx] = near(x0, x1, shot.pos.x), [nz, sz] = near(z0, z1, shot.pos.z);
  const size = Math.max(x1 - x0, z1 - z0);
  const off = size * 0.09;
  const dims: { a: Vec3; b: Vec3; ea: Vec3; eb: Vec3; text: string }[] = [
    { a: [x0, y0, nz + sz * off], b: [x1, y0, nz + sz * off], ea: [x0, y0, nz], eb: [x1, y0, nz], text: `${mm(x1 - x0)} mm` },
    { a: [nx + sx * off, y0, z0], b: [nx + sx * off, y0, z1], ea: [nx, y0, z0], eb: [nx, y0, z1], text: `${mm(z1 - z0)} mm` },
  ];
  // height on the far-side vertical edge that projects outermost (left or right)
  const vert = [[x0, z0], [x0, z1], [x1, z0], [x1, z1]].map(([x, z]) => ({ x: x!, z: z!, s: P([x!, y0, z!])[0] }));
  vert.sort((a, c) => a.s - c.s);
  const outer = vert[0]!;
  const ox = outer.x === x0 ? -off : off, oz = 0;
  dims.push({ a: [outer.x + ox, y0, outer.z + oz], b: [outer.x + ox, y1, outer.z + oz], ea: [outer.x, y0, outer.z], eb: [outer.x, y1, outer.z], text: `${mm(y1 - y0)} mm` });
  for (const d of dims) dimLine(p, P(d.a), P(d.b), P(d.ea), P(d.eb), d.text);
}

type XY = [number, number];

/** A dimension line A-B with extension lines from EA and EB, end ticks and its text. */
function dimLine(p: Panel, A: XY, B: XY, EA: XY | null, EB: XY | null, text: string): void {
  if (EA) p.svg.append(svgEl('line', { x1: EA[0], y1: EA[1], x2: A[0], y2: A[1], class: 'ext' }));
  if (EB) p.svg.append(svgEl('line', { x1: EB[0], y1: EB[1], x2: B[0], y2: B[1], class: 'ext' }));
  p.svg.append(svgEl('line', { x1: A[0], y1: A[1], x2: B[0], y2: B[1], class: 'dim' }));
  // architectural ticks at the ends
  for (const E of [A, B]) {
    p.svg.append(svgEl('line', { x1: E[0] - 6, y1: E[1] + 6, x2: E[0] + 6, y2: E[1] - 6, class: 'tick' }));
  }
  const t = h('div', 'dimtext', text);
  Object.assign(t.style, { left: `${(A[0] + B[0]) / 2}px`, top: `${(A[1] + B[1]) / 2}px` });
  p.labels.append(t);
}

/** A callout's words: hardware by what it does there (its name), wood by its short label. */
function calloutText(q: ForkPart): string {
  return shortLabel(q.kind === 'hardware' ? q.name : (q.label ?? q.name), 30);
}

/** The step's own callouts (``step.notes``), as callouts at one point each. */
function notes(studio: Studio, shot: Shot, p: Panel, st: ForkData['steps'][number]): Callout[] {
  return (st.notes ?? []).map((n) => ({ text: n.text, pts: [studio.project(shot, p.w, p.h, n.at)] }));
}

/**
 * The kit as a numbered key: a number on each line's pieces, and the key beside the
 * render in two lists (wood, then hardware), set smaller until it fits.
 */
function kitLegend(root: HTMLElement, studio: Studio, shot: Shot, p: Panel,
  lines: { text: string; qty: number; kind: string; parts: ForkPart[] }[], W: number, H: number): void {
  const key = h('div', 'kitkey');
  Object.assign(key.style, { left: '72px', top: `${Math.round(H * 0.665)}px`, width: `${W - 144}px`, height: `${Math.round(H * 0.265)}px` });
  const dense = lines.filter(l => l.kind === 'hardware').length > 32;
  if (dense) key.style.gridTemplateColumns = 'minmax(0, 1fr) minmax(0, 1fr)';
  const marks: [number, number][] = [];
  let n = 0;
  for (const kind of ['wood', 'hardware']) {
    const mine = lines.filter((l) => l.kind === kind);
    if (!mine.length) continue;
    const sec = h('section', '');
    sec.append(h('h2', '', kind === 'wood' ? 'Wood' : 'Hardware'));
    const ol = h('ol', '');
    if (dense) ol.style.columnCount = '3';
    for (const l of mine) {
      n += 1;
      const li = h('li', '');
      li.append(h('span', 'n', String(n)), h('span', 't', l.text));
      if (l.qty > 1) li.append(h('span', 'q', `× ${l.qty}`));
      ol.append(li);
      const pts = studio.points((q) => l.parts.includes(q), 2);
      if (!pts.length) continue;
      let x = 0, y = 0;
      for (let i = 0; i < pts.length; i += 3) {
        const [px, py] = studio.project(shot, p.w, p.h, [pts[i]!, pts[i + 1]!, pts[i + 2]!]);
        x += px; y += py;
      }
      x /= pts.length / 3; y /= pts.length / 3;
      for (let k = 0; k < 8 && marks.some((m) => Math.hypot(m[0] - x, m[1] - y) < 22); k++) y += 22;
      marks.push([x, y]);
      const mk = h('span', 'kitnum', String(n));
      Object.assign(mk.style, { left: `${x}px`, top: `${y}px` });
      p.labels.append(mk);
    }
    sec.append(ol);
    key.append(sec);
  }
  root.append(key);
  // set smaller until the key fits its column
  for (let fs = 14; fs >= 8 && key.scrollHeight > key.clientHeight + 1; fs -= 0.5) key.style.fontSize = `${fs}px`;
}

export function plateTheme(raw: string | null): ThemeName {
  if (raw === 'dark' || raw === 'light') return raw;
  return window.matchMedia('(prefers-color-scheme: dark)').matches ? 'dark' : 'light';
}

export { FULL };
