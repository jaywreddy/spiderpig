// The step timeline: a position s in [0, steps - 1], whole numbers the steps themselves.
// Between steps i and i + 1 a part's translation goes linearly, its rotation by the shortest
// slerp, and its opacity from one step's visibility to the next (a part leaving fades out).

import type { Frame, Vec3 } from './data';

export type Quat = [number, number, number, number];

export interface Pose {
  t: Vec3;
  q: Quat;
  /** 0 hidden, 1 shown, between while fading. */
  opacity: number;
}

/** The shortest-arc slerp of unit quaternions ``a`` → ``b`` (``[x, y, z, w]``). */
export function slerp(a: Quat, b: Quat, u: number): Quat {
  let [bx, by, bz, bw] = b;
  let d = a[0] * bx + a[1] * by + a[2] * bz + a[3] * bw;
  if (d < 0) { bx = -bx; by = -by; bz = -bz; bw = -bw; d = -d; }
  let ka: number, kb: number;
  if (d > 0.9995) {
    ka = 1 - u; kb = u;
  } else {
    const th = Math.acos(Math.min(1, d)), s = Math.sin(th);
    ka = Math.sin((1 - u) * th) / s; kb = Math.sin(u * th) / s;
  }
  const q: Quat = [ka * a[0] + kb * bx, ka * a[1] + kb * by, ka * a[2] + kb * bz, ka * a[3] + kb * bw];
  const n = Math.hypot(...q) || 1;
  return [q[0] / n, q[1] / n, q[2] / n, q[3] / n];
}

export function clampStep(s: number, steps: number): number {
  return Math.min(Math.max(0, steps - 1), Math.max(0, s));
}

/** A part's pose at timeline position ``s``. */
export function poseAt(frames: readonly Frame[], s: number): Pose {
  const c = clampStep(s, frames.length);
  const i = Math.min(frames.length - 1, Math.floor(c));
  const j = Math.min(frames.length - 1, i + 1);
  const u = c - i;
  const a = frames[i]!, b = frames[j]!;
  const lerp = (k: number): number => a[k]! + (b[k]! - a[k]!) * u;
  return {
    t: [lerp(0), lerp(1), lerp(2)],
    q: slerp([a[3], a[4], a[5], a[6]], [b[3], b[4], b[5], b[6]], u),
    opacity: lerp(7),
  };
}

/** ``R(q) v + t``. */
export function applyPose(p: Pick<Pose, 't' | 'q'>, v: Vec3): Vec3 {
  const [x, y, z, w] = p.q;
  // v + 2w(q×v) + 2 q×(q×v)
  const cx = y * v[2] - z * v[1], cy = z * v[0] - x * v[2], cz = x * v[1] - y * v[0];
  const dx = y * cz - z * cy, dy = z * cx - x * cz, dz = x * cy - y * cx;
  return [
    v[0] + 2 * (w * cx + dx) + p.t[0],
    v[1] + 2 * (w * cy + dy) + p.t[1],
    v[2] + 2 * (w * cz + dz) + p.t[2],
  ];
}

/** The step nearest ``s`` (what the step list and the caption show). */
export function nearestStep(s: number, steps: number): number {
  return Math.round(clampStep(s, steps));
}

/** Playback: each move takes ``moveS`` seconds, then it holds ``holdS`` on the step. */
export interface PlayState {
  s: number;
  hold: number;
}

export const MOVE_S = 1.8;
export const HOLD_S = 0.9;

/** One frame of playback; ``done`` once it rests on the last step. */
export function advance(
  st: PlayState, dt: number, steps: number, moveS = MOVE_S, holdS = HOLD_S,
): PlayState & { done: boolean } {
  const last = steps - 1;
  let { s, hold } = st;
  let t = dt;
  for (let n = 0; n < 64 && t > 0 && s < last; n++) {
    if (hold > 0) {
      const h = Math.min(hold, t);
      hold -= h; t -= h;
      continue;
    }
    const next = Math.floor(s + 1e-9) + 1;
    const need = (next - s) * moveS;
    if (t >= need) { s = next; t -= need; hold = holdS; } else { s += t / moveS; t = 0; }
  }
  s = Math.min(last, s);
  return { s, hold, done: s >= last };
}

/** Ease for a jump between steps (prev, next, a click): cubic in-out. */
export function ease(u: number): number {
  const x = Math.min(1, Math.max(0, u));
  return x < 0.5 ? 4 * x * x * x : 1 - Math.pow(-2 * x + 2, 3) / 2;
}

/** How long a jump of ``span`` steps takes, s: quick for one, capped for far ones. */
export function jumpSeconds(span: number): number {
  return Math.min(2.4, 0.5 + 0.55 * Math.abs(span));
}

/** ``?step=N`` (1-based) as an index, or 0. */
export function parseStep(raw: string | null, steps: number): number {
  const n = Number(raw);
  return Number.isInteger(n) && n >= 1 && n <= steps ? n - 1 : 0;
}
