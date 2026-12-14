// Pose tables: a part's rigid motion over the cradle's sweep, one row per whole degree of
// θ from THETA_MIN to THETA_MAX, read between rows by linear interpolation (the angles are
// continuous, unwrapped, so a straight lerp of the angle is right). World point =
// Rz(angle) * vertex + t, which is three.js's Object3D order (rotate, then translate).

export const THETA_MIN = -50;
export const THETA_MAX = 30;
export const POSE_ROWS = THETA_MAX - THETA_MIN + 1;

/** ``[tx, ty, tz, angle_deg]``. */
export type Pose = [number, number, number, number];
export type Vec3 = [number, number, number];
export interface Spin { axis: Vec3; radius: number; turns: number[] }

/** Preserve the throw of a grip that can turn more than once in one degree of tray tilt. */
export function gripPose(spin: Spin, angle: number, theta: number): Pose {
  const i = clampTheta(theta) - THETA_MIN;
  const lo = Math.floor(i);
  const t0 = spin.turns[lo]!;
  const phase = 2 * Math.PI * (t0 + (spin.turns[Math.ceil(i)]! - t0) * (i - lo));
  const [x, y, z] = spin.axis;
  const r = spin.radius * Math.cos(phase);
  const a = angle * Math.PI / 180;
  return [x - r * Math.sin(a), y + r * Math.cos(a), z + spin.radius * Math.sin(phase), angle];
}

export function clampTheta(theta: number): number {
  return Math.min(THETA_MAX, Math.max(THETA_MIN, theta));
}

/** The pose at ``theta`` (clamped to the sweep); identity for a part with no table. */
export function poseAt(poses: readonly (readonly number[])[] | undefined, theta: number): Pose {
  if (!poses || poses.length === 0) return [0, 0, 0, 0];
  const last = poses.length - 1;
  const f = ((clampTheta(theta) - THETA_MIN) / (THETA_MAX - THETA_MIN)) * last;
  const i = Math.min(last, Math.floor(f));
  const a = poses[i]!;
  const b = poses[Math.min(last, i + 1)]!;
  const u = f - i;
  return [0, 1, 2, 3].map((k) => a[k]! + (b[k]! - a[k]!) * u) as Pose;
}

/** ``Rz(angle) * v + t``. */
export function applyPose(p: Pose, v: Vec3): Vec3 {
  const r = (p[3] * Math.PI) / 180, c = Math.cos(r), s = Math.sin(r);
  return [c * v[0] - s * v[1] + p[0], s * v[0] + c * v[1] + p[1], v[2] + p[2]];
}

/** The axis-aligned box a part's local box ``[min, max]`` sweeps through over every row. */
export function sweptBounds(
  min: Vec3, max: Vec3, poses: readonly (readonly number[])[] | undefined,
): { min: Vec3; max: Vec3 } {
  const lo: Vec3 = [Infinity, Infinity, Infinity], hi: Vec3 = [-Infinity, -Infinity, -Infinity];
  const rows: Pose[] = poses && poses.length ? poses.map((r) => [r[0]!, r[1]!, r[2]!, r[3]!]) : [[0, 0, 0, 0]];
  for (const p of rows) {
    for (let c = 0; c < 8; c++) {
      const w = applyPose(p, [c & 1 ? max[0] : min[0], c & 2 ? max[1] : min[1], c & 4 ? max[2] : min[2]]);
      for (let k = 0; k < 3; k++) {
        lo[k] = Math.min(lo[k]!, w[k]!);
        hi[k] = Math.max(hi[k]!, w[k]!);
      }
    }
  }
  return { min: lo, max: hi };
}

/** One step of the play sweep: θ runs end to end and turns back at each end. */
export function sweep(theta: number, dir: 1 | -1, dt: number, degPerSec: number): { theta: number; dir: 1 | -1 } {
  let t = theta + dir * degPerSec * dt;
  let d = dir;
  // fold any overshoot back in (a long frame can't leave the range)
  for (let n = 0; n < 4 && (t > THETA_MAX || t < THETA_MIN); n++) {
    if (t > THETA_MAX) { t = 2 * THETA_MAX - t; d = -1; }
    else if (t < THETA_MIN) { t = 2 * THETA_MIN - t; d = 1; }
  }
  return { theta: clampTheta(t), dir: d };
}

/** World points of ``parts`` at each of ``thetas``, every ``stride``-th vertex: what the
 * camera fits to (the swept boxes' corners are far outside the silhouette). */
export function posedSamples(
  parts: readonly { vertices: readonly number[]; poses?: readonly (readonly number[])[] }[],
  thetas: readonly number[], stride: number,
): Float32Array {
  const step = Math.max(1, Math.floor(stride));
  let n = 0;
  for (const p of parts) n += Math.ceil(p.vertices.length / 3 / step) * (p.poses ? thetas.length : 1);
  const out = new Float32Array(n * 3);
  let o = 0;
  for (const p of parts) {
    const poses = p.poses ? thetas.map((t) => poseAt(p.poses, t)) : [[0, 0, 0, 0] as Pose];
    for (const pose of poses) {
      for (let i = 0; i < p.vertices.length; i += 3 * step) {
        const w = applyPose(pose, [p.vertices[i]!, p.vertices[i + 1]!, p.vertices[i + 2]!]);
        out[o++] = w[0]; out[o++] = w[1]; out[o++] = w[2];
      }
    }
  }
  return out;
}
