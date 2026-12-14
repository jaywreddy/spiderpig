// The Fork's field assembly and packing (fork.html): a standalone export inlines the data in
// <script type="application/json" id="fork-data">; online it is fetched from /fork.json.
// Parsed and checked here, so the stage only sees well-formed meshes and one frame per step.

import { MATERIALS } from '../forms/data';

/** The forms' materials, plus the case's shell, its foam and its see-through lid. */
export const FORK_MATERIALS = [...MATERIALS, 'case', 'foam', 'lid'] as const;
export type ForkMaterial = (typeof FORK_MATERIALS)[number];

/** ``[tx, ty, tz, qx, qy, qz, qw, visible]``: world = R(q) v + t, mm; visible 0 or 1. */
export type Frame = [number, number, number, number, number, number, number, number];
export type Vec3 = [number, number, number];

/** A dimension line in world mm (the plates draw it). */
export interface ForkDim { a: Vec3; b: Vec3; text: string }
/** A callout in world mm. */
export interface ForkNote { text: string; at: Vec3 }

export interface ForkStep {
  name: string;
  title: string;
  body: string;
  /** Optional (the merged scene): measures and callouts the plates draw, a camera hint. */
  dims?: ForkDim[];
  notes?: ForkNote[];
  camera?: { target: Vec3; dir: Vec3; radius?: number };
  /** The tray's tilt at this step, degrees (−50 rest, 0 level, +30 full pour). */
  tilt_deg?: number;
}

export interface ForkPart {
  name: string;
  role: string;
  material: ForkMaterial;
  /** Optional (the merged scene): the kit's display name and line, wood or hardware, finish. */
  label?: string;
  qty_key?: string;
  group?: string;
  key?: string;
  where?: string;
  body?: string;
  kind?: string;
  finish?: string;
  vertices: number[];
  faces: number[];
  /** One per step, in step order. */
  frames: Frame[];
  /** Intermediate linkage transforms for the rest-to-pour interval. */
  swing?: { start: number; samples: Frame[] };
}

export interface ForkData {
  steps: ForkStep[];
  parts: ForkPart[];
  /** The case's inside, ``[x, y, z]`` mm (y up). */
  box: Vec3;
  /** The merged scene's ``source.provisional``: geometry not final. */
  provisional?: boolean;
  /** Number of hand operations declared by the Fold study. */
  foldActions?: number;
}

export class ForkDataError extends Error {
  override name = 'ForkDataError';
}

type Obj = Record<string, unknown>;

function obj(v: unknown, where: string): Obj {
  if (!v || typeof v !== 'object' || Array.isArray(v)) throw new ForkDataError(`${where}: expected an object`);
  return v as Obj;
}

function str(o: Obj, k: string, where: string): string {
  const v = o[k];
  if (typeof v !== 'string') throw new ForkDataError(`${where}.${k}: expected a string`);
  return v;
}

function nums(v: unknown, where: string): number[] {
  if (!Array.isArray(v) || !v.every((x) => typeof x === 'number' && Number.isFinite(x))) {
    throw new ForkDataError(`${where}: expected an array of finite numbers`);
  }
  return v as number[];
}

function parseFrame(v: unknown, where: string): Frame {
  const f = nums(v, where);
  if (f.length !== 8) throw new ForkDataError(`${where}: expected 8 numbers, got ${f.length}`);
  const [tx, ty, tz, qx, qy, qz, qw, vis] = f as Frame;
  const n = Math.hypot(qx, qy, qz, qw);
  if (n < 1e-9) throw new ForkDataError(`${where}: zero quaternion`);
  return [tx, ty, tz, qx / n, qy / n, qz / n, qw / n, vis > 0.5 ? 1 : 0];
}

function parsePart(v: unknown, i: number, steps: number, pour: number): ForkPart {
  const where = `parts[${i}]`;
  const o = obj(v, where);
  const name = str(o, 'name', where);
  const at = `${where} (${name})`;
  const material = str(o, 'material', at);
  if (!(FORK_MATERIALS as readonly string[]).includes(material)) {
    throw new ForkDataError(`${at}.material: unknown "${material}"`);
  }
  const vertices = nums(o.vertices, `${at}.vertices`);
  if (vertices.length % 3) throw new ForkDataError(`${at}.vertices: not a multiple of 3`);
  const faces = nums(o.faces, `${at}.faces`);
  const nv = vertices.length / 3;
  if (faces.length % 3) throw new ForkDataError(`${at}.faces: not a multiple of 3`);
  if (faces.some((f) => !Number.isInteger(f) || f < 0 || f >= nv)) {
    throw new ForkDataError(`${at}.faces: an index outside the ${nv} vertices`);
  }
  if (!Array.isArray(o.frames) || o.frames.length !== steps) {
    throw new ForkDataError(`${at}.frames: expected one per step (${steps})`);
  }
  const frames = o.frames.map((f, k) => parseFrame(f, `${at}.frames[${k}]`));
  const part: ForkPart = { name, role: str(o, 'role', at), material: material as ForkMaterial, vertices, faces, frames };
  if (pour > 0 && o.sweep) {
    const samples = obj(o.sweep, `${at}.sweep`).pour;
    if (!Array.isArray(samples) || samples.length < 2) {
      throw new ForkDataError(`${at}.sweep.pour needs at least two poses`);
    }
    part.swing = { start: pour - 1, samples: samples.map((f, k) => parseFrame(f, `${at}.sweep.pour[${k}]`)) };
  }
  for (const k of ['label', 'qty_key', 'kind', 'finish', 'group', 'key', 'where', 'body'] as const) {
    if (o[k] !== undefined && o[k] !== null) part[k] = str(o, k, at);
  }
  return part;
}

function vec3(v: unknown, where: string): Vec3 {
  const n = nums(v, where);
  if (n.length !== 3) throw new ForkDataError(`${where}: expected 3 numbers`);
  return n as Vec3;
}

function parseStep(s: unknown, i: number): ForkStep {
  const where = `steps[${i}]`;
  const so = obj(s, where);
  const step: ForkStep = { name: str(so, 'name', where), title: str(so, 'title', where), body: str(so, 'body', where) };
  if (Array.isArray(so.dims)) {
    step.dims = so.dims.map((d, k) => {
      const o = obj(d, `${where}.dims[${k}]`);
      return { a: vec3(o.a, `${where}.dims[${k}].a`), b: vec3(o.b, `${where}.dims[${k}].b`), text: str(o, 'text', `${where}.dims[${k}]`) };
    });
  }
  if (Array.isArray(so.notes)) {
    step.notes = so.notes.map((d, k) => {
      const o = obj(d, `${where}.notes[${k}]`);
      return { at: vec3(o.at, `${where}.notes[${k}].at`), text: str(o, 'text', `${where}.notes[${k}]`) };
    });
  }
  if (so.camera && typeof so.camera === 'object') {
    const c = obj(so.camera, `${where}.camera`);
    step.camera = { target: vec3(c.target, `${where}.camera.target`), dir: vec3(c.dir, `${where}.camera.dir`) };
    if (typeof c.radius === 'number') step.camera.radius = c.radius;
  }
  if (typeof so.tilt_deg === 'number' && Number.isFinite(so.tilt_deg)) step.tilt_deg = so.tilt_deg;
  return step;
}

export function parseFork(raw: unknown): ForkData {
  const o = obj(raw, 'fork');
  if (!Array.isArray(o.steps) || o.steps.length === 0) throw new ForkDataError('steps: expected a non-empty array');
  const steps = o.steps.map(parseStep);
  if (!Array.isArray(o.parts) || o.parts.length === 0) throw new ForkDataError('parts: expected a non-empty array');
  const pour = steps.findIndex((s, i) => s.name === 'pour' && steps[i - 1]?.name === 'rest');
  const parts = o.parts.map((p, i) => parsePart(p, i, steps.length, pour));
  const box = nums(o.box, 'box');
  if (box.length !== 3 || box.some((x) => x <= 0)) throw new ForkDataError('box: expected three positive numbers');
  const out: ForkData = { steps, parts, box: box as Vec3 };
  if (o.foldActions !== undefined) {
    const count = o.foldActions;
    if (typeof count !== 'number' || !Number.isInteger(count) || count < 1 || count > 4) {
      throw new ForkDataError('foldActions: expected 1 to 4 hand operations');
    }
    out.foldActions = count;
  }
  const src = o.source;
  if (src && typeof src === 'object' && (src as Obj).provisional === true) out.provisional = true;
  return out;
}

export async function loadFork(
  url: string,
  doc: Pick<Document, 'getElementById'> = document,
  fetcher: (url: string) => Promise<Pick<Response, 'ok' | 'status' | 'json'>> = (u) => fetch(u),
): Promise<ForkData> {
  const text = doc.getElementById('fork-data')?.textContent?.trim();
  if (text) return parseFork(JSON.parse(text));
  const res = await fetcher(url);
  if (!res.ok) throw new ForkDataError(`${url}: HTTP ${res.status}`);
  return parseFork(await res.json());
}

/** The case's inside as L × W × H: x, z, then y (up). */
export function caseDims(box: Vec3): { l: number; w: number; h: number } {
  return { l: box[0], w: box[2], h: box[1] };
}

export function formatDims(box: Vec3): string {
  const { l, w, h } = caseDims(box);
  const f = (x: number): string => (Math.round(x * 10) / 10).toLocaleString('en-US');
  return `${f(l)} × ${f(w)} × ${f(h)} mm`;
}

/** The case's inside volume, litres. */
export function caseLitres(box: Vec3): number {
  return (box[0] * box[1] * box[2]) / 1e6;
}
