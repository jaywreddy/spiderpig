// The Fork's render plates (fork.html?plate=<id>): which scene steps each plate shows, from
// where, and the words and measures it sets beside them. Pure: no DOM, no WebGL, so the
// tests read it directly. The scene names its steps (build/fork/merged/scene.md); a scene
// that lacks one (Fork Travel) falls back and the plate says it is provisional.

import type { ForkData, ForkMaterial, ForkPart, Vec3 } from './data';
import { applyPose, poseAt } from './timeline';

export const PLATE_IDS = ['hero', 'rest', 'pour', 'swing', 'drive', 'kit', 'packed', 'setup'] as const;
export type PlateId = (typeof PLATE_IDS)[number] | 'limiter';

export const SETUP_STEPS = 11;
/** Setup steps from this one on zoom on what they change (the scene's step camera). */
export const SETUP_ZOOM_FROM = 4;

/** The setup step's number from its scene name (``step7`` -> 7), else 0. */
export function setupNumber(name: string): number {
  const m = /^step(\d+)$/.exec(name);
  return m ? Number(m[1]) : 0;
}

/**
 * Points round the scene's focus for a zoomed setup step (its camera target and radius), for
 * the studio to fit; null when the step is not zoomed or names no radius. None below the
 * table (y 0): a focus on the base frames what stands on it, not the floor under it.
 */
export function focusPoints(name: string, camera?: { target: Vec3; radius?: number }): number[] | null {
  if (setupNumber(name) < SETUP_ZOOM_FROM || !camera?.radius) return null;
  const [x, y, z] = camera.target, r = camera.radius, c = r / Math.sqrt(3);
  const out: number[] = [];
  for (const a of [-1, 1]) out.push(x + a * r, y, z, x, y + a * r, z, x, y, z + a * r);
  for (const a of [-1, 1]) for (const b of [-1, 1]) for (const d of [-1, 1]) out.push(x + a * c, y + b * c, z + d * c);
  for (let i = 1; i < out.length; i += 3) out[i] = Math.max(0, out[i]!);
  return out;
}

/** Where a view looks from (toward the target), and what it fits. */
export interface PlateView {
  step: number;
  /** The step's name in the scene, or what stood in for it. */
  stepName: string;
  /** Unit-free direction from the target to the camera. */
  dir: Vec3;
  /** Vertical field of view, degrees: long lenses for elevations. */
  fov: number;
  /** Fit only these parts (by role); every visible part when absent. */
  focus?: readonly string[];
  /** Views sharing a key share one camera fitted to all of them (one scale). */
  shareKey?: string;
  label?: string;
}

export interface PlateSpec {
  id: PlateId;
  /** Plate number in the set, 1-based. */
  n: number;
  head: string;
  fold?: boolean;
  views: PlateView[];
  /** Steps the plate wanted and the scene lacks. */
  missing: string[];
  provisional: boolean;
  /** Pixel size of the plate, CSS px (the script shoots at 1.5x). */
  size: [number, number];
}

// Directions: y up; the scene's x runs along the runners (the pour), z across the machine
// with the drive side toward +z.
export const DIRS = {
  hero: [-0.95, 0.42, -1.0] as Vec3,
  side: [0, 0.035, -1] as Vec3,
  /** Front three-quarter, low: the bottle's mouth over the funnel, clear of the plain post. */
  pour: [-1, 0.12, -0.35] as Vec3,
  drive: [1.35, 0.62, 1.0] as Vec3,
  kit: [0, 1.0, 0.32] as Vec3,
  packed: [-0.85, 0.72, 1.0] as Vec3,
  setup: [-0.9, 0.62, 1.0] as Vec3,
};

const HEADS: Record<PlateId, string> = {
  hero: 'The Fork, assembled',
  rest: 'At rest',
  pour: 'Pouring',
  swing: 'Rest to pour',
  drive: 'The drive',
  limiter: 'Breakaway hub',
  kit: 'Everything in the kit',
  packed: 'Packed for travel',
  setup: 'Setting up',
};

function find(data: Pick<ForkData, 'steps'>, name: string): number {
  return data.steps.findIndex((s) => s.name === name);
}

/** The scene's own step if it has it, else the fallback (and a note that it was missing). */
function pick(data: Pick<ForkData, 'steps'>, name: string, fallbacks: readonly string[], missing: string[]):
  { step: number; stepName: string } {
  const i = find(data, name);
  if (i >= 0) return { step: i, stepName: name };
  missing.push(name);
  for (const f of fallbacks) {
    const j = find(data, f);
    if (j >= 0) return { step: j, stepName: f };
  }
  return { step: 0, stepName: data.steps[0]?.name ?? '' };
}

export function isPlate(id: string | null): id is PlateId {
  return id === 'limiter' || (!!id && (PLATE_IDS as readonly string[]).includes(id));
}

export function plateSpec(id: PlateId, data: Pick<ForkData, 'steps' | 'provisional' | 'foldActions'>): PlateSpec {
  const missing: string[] = [];
  const n = id === 'limiter' ? PLATE_IDS.length + 1 : PLATE_IDS.indexOf(id) + 1;
  const base = { id, n, fold: !!data.foldActions, head: HEADS[id], missing, size: [1600, 1067] as [number, number] };
  let views: PlateView[];
  switch (id) {
    case 'hero':
      views = [{ ...pick(data, 'hero', ['ready'], missing), dir: DIRS.hero, fov: 18 }];
      break;
    case 'rest':
      views = [{ ...pick(data, id, ['ready'], missing), dir: DIRS.side, fov: 12, shareKey: 'side' }];
      break;
    case 'pour':
      // the side elevation hides the mouth behind the plain post: the swing plate keeps it
      views = [{ ...pick(data, id, ['ready'], missing), dir: DIRS.pour, fov: 18 }];
      break;
    case 'swing':
      views = [
        { ...pick(data, 'rest', ['ready'], missing), dir: DIRS.side, fov: 12, shareKey: 'side', label: 'At rest' },
        { ...pick(data, 'pour', ['ready'], missing), dir: DIRS.side, fov: 12, shareKey: 'side', label: 'Pouring' },
      ];
      break;
    case 'limiter': {
      const pickStep = pick(data, id, ['drive'], missing);
      views = [{ ...pickStep, dir: data.steps[pickStep.step]?.camera?.dir ?? DIRS.drive, fov: 16 }];
      break;
    }
    case 'drive':
      views = [{ ...pick(data, 'drive', ['ready'], missing), dir: DIRS.drive, fov: 16, focus: ['drive'] }];
      break;
    case 'kit':
      views = [{ ...pick(data, 'kit', [], missing), dir: DIRS.kit, fov: 20 }];
      break;
    case 'packed':
      views = [{ ...pick(data, 'packed', ['nest', 'turn'], missing), dir: DIRS.packed, fov: 18 }];
      break;
    case 'setup': {
      views = [];
      if (data.foldActions) {
        const names = ['packed', ...Array.from({length: data.foldActions}, (_, i) => `step${i+1}`)];
        for (const name of names) {
          const chosen = pick(data, name, [], missing);
          views.push({ ...chosen, dir: DIRS.setup, fov: 18, shareKey: 'fold' });
        }
        return { ...base, views, provisional: !!missing.length || !!data.provisional, size: [1600, 1067] };
      }
      for (let k = 1; k <= SETUP_STEPS; k++) {
        const i = find(data, `step${k}`);
        if (i >= 0) views.push({ step: i, stepName: `step${k}`, dir: DIRS.setup, fov: 20, shareKey: 'setup' });
        else missing.push(`step${k}`);
      }
      if (!views.length) {
        // Travel: its own packing steps stand in, in their order
        views = data.steps.slice(0, SETUP_STEPS).map((s, i) => ({
          step: i, stepName: s.name, dir: DIRS.setup, fov: 20, shareKey: 'setup',
        }));
      }
      return { ...base, views, provisional: missing.length > 0 || !!data.provisional, size: [1600, 1000] };
    }
  }
  return { ...base, views, provisional: missing.length > 0 || !!data.provisional };
}

// ---- what the plates count and measure --------------------------------------------------

const WOOD: readonly ForkMaterial[] = ['birch', 'edge', 'walnut'];
const NOT_KIT: readonly ForkMaterial[] = ['glass', 'wine', 'label', 'foil', 'green', 'clear', 'case', 'foam', 'lid'];

export function isWood(m: ForkMaterial): boolean {
  return WOOD.includes(m);
}

export type Kind = 'wood' | 'hardware' | 'other';

/** The scene's ``kind`` when it has one (merged: wood, hardware, strap, bottle, receiver). */
export function kindOf(p: Pick<ForkPart, 'material' | 'role' | 'kind'>): Kind {
  if (p.kind === 'wood') return 'wood';
  if (p.kind === 'hardware' || p.kind === 'strap') return 'hardware';
  if (p.kind) return 'other';
  if (isWood(p.material)) return 'wood';
  if (NOT_KIT.includes(p.material) || p.role === 'bottle' || p.role === 'receiver' || p.role === 'case') return 'other';
  return 'hardware';
}

/** A part as the scene may extend it (render.md's optional fields, now on ForkPart). */
export type PlatePart = ForkPart;

export interface KitLine {
  key: string;
  label: string;
  kind: Kind;
  qty: number;
  parts: number[];
}

/** The kit's lines at step ``s``: parts sharing a ``qty_key`` (else label, else name) are one line. */
export function kitLines(parts: readonly PlatePart[], s: number): KitLine[] {
  const lines = new Map<string, KitLine>();
  parts.forEach((p, i) => {
    if (poseAt(p.frames, s).opacity < 0.5) return;
    const kind = kindOf(p);
    if (kind === 'other') return;
    const label = p.label ?? p.name;
    const key = `${kind}:${p.qty_key ?? label}`;
    const line = lines.get(key) ?? { key, label, kind, qty: 0, parts: [] };
    line.qty += 1;
    line.parts.push(i);
    lines.set(key, line);
  });
  return [...lines.values()];
}

export function kitTotals(lines: readonly KitLine[]): { wood: number; hardware: number; woodLines: number; hardwareLines: number } {
  const sum = (k: Kind): number => lines.filter((l) => l.kind === k).reduce((n, l) => n + l.qty, 0);
  return {
    wood: sum('wood'), hardware: sum('hardware'),
    woodLines: lines.filter((l) => l.kind === 'wood').length,
    hardwareLines: lines.filter((l) => l.kind === 'hardware').length,
  };
}

export interface Box { min: Vec3; max: Vec3 }

/** The world box of the parts shown at step ``s`` (``only`` limits it to those indices). */
export function boxAt(parts: readonly ForkPart[], s: number, only?: readonly number[]): Box | null {
  const min: Vec3 = [Infinity, Infinity, Infinity], max: Vec3 = [-Infinity, -Infinity, -Infinity];
  const idx = only ?? parts.map((_, i) => i);
  let any = false;
  for (const i of idx) {
    const p = parts[i]!;
    const pose = poseAt(p.frames, s);
    if (pose.opacity < 0.5) continue;
    for (let k = 0; k < p.vertices.length; k += 3) {
      const w = applyPose(pose, [p.vertices[k]!, p.vertices[k + 1]!, p.vertices[k + 2]!]);
      for (let a = 0; a < 3; a++) { min[a] = Math.min(min[a]!, w[a]!); max[a] = Math.max(max[a]!, w[a]!); }
      any = true;
    }
  }
  return any ? { min, max } : null;
}

/** ``L x W x H`` of a box: x the length, z the width, y the height (y up), whole mm. */
export function dimsOf(b: Box): { l: number; w: number; h: number; litres: number } {
  const l = b.max[0] - b.min[0], h = b.max[1] - b.min[1], w = b.max[2] - b.min[2];
  return { l: Math.round(l), w: Math.round(w), h: Math.round(h), litres: (l * w * h) / 1e6 };
}

export function mm(x: number): string {
  return Math.round(x).toLocaleString('en-US');
}

/**
 * The callouts a plate tries: the visible parts whose name or label matches, or material, or
 * (``key``) only the wood pieces whose profile key matches: a name such as "tabs into the
 * runner" must not pull the Runner callout onto a frame.
 */
export interface CalloutRule { re: RegExp; text: string; material?: ForkMaterial; key?: RegExp }

export const CALLOUTS: Partial<Record<PlateId, CalloutRule[]>> = {
  hero: [
    { re: /funnel/i, text: 'Funnel' },
    { re: /shoulder (collar|ring)/i, text: 'Shoulder ring' },
    { re: /^$/, text: 'Stained crosspieces', material: 'walnut' },
    { re: /tray rib|rib face|\brib\b/i, text: 'Tray' },
    { re: /runner/i, key: /^runner(-|$)/, text: 'Runner' },
  ],
};

export function matches(rule: CalloutRule, p: Pick<ForkPart, 'name' | 'material' | 'label' | 'role' | 'key'>): boolean {
  if (rule.material) return p.material === rule.material && p.role === 'cradle';
  if (rule.key && p.key !== undefined) return rule.key.test(p.key);
  return rule.re.test(p.name) || (!!p.label && rule.re.test(p.label));
}

/** ``−50°`` / ``+30°`` / ``0°``, or '' when the step has no tilt. */
export function tiltText(deg: number | undefined): string {
  if (deg === undefined) return '';
  const r = Math.round(deg);
  return `${r > 0 ? '+' : r < 0 ? '−' : ''}${Math.abs(r)}°`;
}
