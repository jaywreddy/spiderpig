// The pourer forms' data (forms.html): a standalone export inlines it in
// <script type="application/json" id="forms-data">; the dev server and the built viewer
// serve it as public/pourer-forms.json. Parsed and checked here, so the stage only ever
// sees well-formed meshes and pose tables.

import { POSE_ROWS, type Spin, type Vec3 } from './pose';

export const MATERIALS = [
  'birch', 'edge', 'walnut', 'bronze', 'steel', 'black', 'green', 'foil', 'label', 'wine',
  'glass', 'clear', 'strap',
] as const;
export type MaterialKey = (typeof MATERIALS)[number];

export const ROLES = [
  'frame', 'base', 'link', 'cradle', 'pivot', 'drive', 'guard', 'bottle', 'receiver',
] as const;
export type Role = (typeof ROLES)[number];

export interface Part {
  name: string;
  material: MaterialKey;
  role: Role;
  /** Flat xyz positions, mm, in the part's own frame. */
  vertices: number[];
  /** Flat triangle indices into ``vertices``. */
  faces: number[];
  /** One ``[tx, ty, tz, angle_deg]`` per θ from ``THETA_MIN`` to ``THETA_MAX``, 1° apart. */
  poses?: number[][];
  spin?: Spin;
  lift?: number;
}

/** The bottle sizes a fitted design carries, smallest first; ``methuselah`` is 6 L. */
export const SIZE_KEYS = ['standard', 'magnum', 'jeroboam', 'imperial', 'methuselah'] as const;
export type SizeKey = (typeof SIZE_KEYS)[number];
export const DEFAULT_SIZE: SizeKey = 'methuselah';

/** One bottle size's settings and its own bottle, blocks, restraints and pegs, drawn on
 * top of the design's base parts. */
export interface Fitting {
  key: SizeKey;
  label: string;
  front_u: number;
  rear_u: number;
  front_v: number;
  rear_v: number;
  heel_u: number;
  parts: Part[];
}

/** Roles a packed (flat, static) scene never holds. */
export const UNPACKED_ROLES: readonly Role[] = ['bottle', 'receiver'];

export interface Variant {
  key: string;
  name: string;
  mechanism: string;
  note: string;
  /** Wood volume, litres. */
  wood_l: number;
  /** Percent. */
  saving: number;
  budget: string;
  parts: Part[];
  /** Every size in ``SIZE_KEYS`` order, or absent: the design is drawn for 6 L only. */
  fittings?: Fitting[];
  /** The design packed: static parts, no bottle or receiver. */
  packed?: Part[];
  packed_note?: string;
}

export interface FormsData {
  variants: Variant[];
}

export class FormsDataError extends Error {
  override name = 'FormsDataError';
}

type Obj = Record<string, unknown>;

function fail(path: string, msg: string): never {
  throw new FormsDataError(`${path}: ${msg}`);
}

function obj(v: unknown, path: string): Obj {
  if (typeof v !== 'object' || v === null || Array.isArray(v)) fail(path, 'expected an object');
  return v as Obj;
}

function str(o: Obj, k: string, path: string): string {
  const v = o[k];
  if (typeof v !== 'string') fail(`${path}.${k}`, 'expected a string');
  return v;
}

function num(o: Obj, k: string, path: string): number {
  const v = o[k];
  if (typeof v !== 'number' || !Number.isFinite(v)) fail(`${path}.${k}`, 'expected a finite number');
  return v;
}

function numbers(v: unknown, path: string): number[] {
  if (!Array.isArray(v)) fail(path, 'expected an array of numbers');
  for (let i = 0; i < v.length; i++) {
    const x: unknown = v[i];
    if (typeof x !== 'number' || !Number.isFinite(x)) fail(`${path}[${i}]`, 'expected a finite number');
  }
  return v as number[];
}

function oneOf<T extends string>(o: Obj, k: string, allowed: readonly T[], path: string): T {
  const v = str(o, k, path);
  if (!(allowed as readonly string[]).includes(v)) {
    fail(`${path}.${k}`, `"${v}" is not one of ${allowed.join(', ')}`);
  }
  return v as T;
}

function parsePart(raw: unknown, path: string): Part {
  const o = obj(raw, path);
  const vertices = numbers(o.vertices, `${path}.vertices`);
  const faces = numbers(o.faces, `${path}.faces`);
  if (vertices.length === 0 || vertices.length % 3) fail(`${path}.vertices`, 'length must be a positive multiple of 3');
  if (faces.length % 3) fail(`${path}.faces`, 'length must be a multiple of 3');
  const n = vertices.length / 3;
  for (let i = 0; i < faces.length; i++) {
    const f = faces[i]!;
    if (!Number.isInteger(f) || f < 0 || f >= n) fail(`${path}.faces[${i}]`, `index ${f} outside 0..${n - 1}`);
  }
  const part: Part = {
    name: str(o, 'name', path),
    material: oneOf(o, 'material', MATERIALS, path),
    role: oneOf(o, 'role', ROLES, path),
    vertices,
    faces,
  };
  if (o.poses !== undefined && o.poses !== null) {
    if (!Array.isArray(o.poses)) fail(`${path}.poses`, 'expected an array of rows');
    if (o.poses.length !== POSE_ROWS) fail(`${path}.poses`, `expected ${POSE_ROWS} rows, got ${o.poses.length}`);
    part.poses = o.poses.map((row: unknown, i) => {
      const r = numbers(row, `${path}.poses[${i}]`);
      if (r.length !== 4) fail(`${path}.poses[${i}]`, 'expected [tx, ty, tz, angle_deg]');
      return r;
    });
  }
  if (o.spin !== undefined) {
    const s = obj(o.spin, path + '.spin');
    const axis = numbers(s.axis, path + '.spin.axis');
    const turns = numbers(s.turns, path + '.spin.turns');
    if (axis.length !== 3 || turns.length !== POSE_ROWS || !part.poses) fail(path + '.spin', 'invalid grip table');
    part.spin = {axis: axis as Vec3, turns, radius: num(s, 'radius', path + '.spin')};
  }
  if (o.lift !== undefined) part.lift = num(o, "lift", path);
  return part;
}

function partList(v: unknown, path: string): Part[] {
  if (!Array.isArray(v) || v.length === 0) fail(path, 'expected a non-empty array');
  return v.map((p: unknown, i) => parsePart(p, `${path}[${i}]`));
}

function parseFittings(raw: unknown, path: string): Fitting[] {
  if (!Array.isArray(raw)) fail(path, 'expected an array');
  const byKey = new Map<SizeKey, Fitting>();
  raw.forEach((r: unknown, i) => {
    const p = `${path}[${i}]`;
    const o = obj(r, p);
    const key = oneOf(o, 'key', SIZE_KEYS, p);
    if (byKey.has(key)) fail(path, `duplicate size "${key}"`);
    byKey.set(key, {
      key,
      label: str(o, 'label', p),
      front_u: num(o, 'front_u', p),
      rear_u: num(o, 'rear_u', p),
      front_v: num(o, 'front_v', p),
      rear_v: num(o, 'rear_v', p),
      heel_u: num(o, 'heel_u', p),
      parts: partList(o.parts, `${p}.parts`),
    });
  });
  const missing = SIZE_KEYS.filter((k) => !byKey.has(k));
  if (missing.length) fail(path, `missing size${missing.length > 1 ? 's' : ''} ${missing.join(', ')}`);
  return SIZE_KEYS.map((k) => byKey.get(k)!);
}

function parsePacked(raw: unknown, path: string): Part[] {
  const parts = partList(raw, path);
  parts.forEach((p, i) => {
    if (p.poses || p.spin) fail(`${path}[${i}].poses`, 'a packed part is static');
    if (UNPACKED_ROLES.includes(p.role)) fail(`${path}[${i}].role`, `"${p.role}" is never packed`);
  });
  return parts;
}

function parseVariant(raw: unknown, path: string): Variant {
  const o = obj(raw, path);
  if (!Array.isArray(o.parts) || o.parts.length === 0) fail(`${path}.parts`, 'expected a non-empty array');
  const v: Variant = {
    key: str(o, 'key', path),
    name: str(o, 'name', path),
    mechanism: str(o, 'mechanism', path),
    note: str(o, 'note', path),
    wood_l: num(o, 'wood_l', path),
    saving: num(o, 'saving', path),
    budget: str(o, 'budget', path),
    parts: o.parts.map((p: unknown, i) => parsePart(p, `${path}.parts[${i}]`)),
  };
  if (o.fittings !== undefined && o.fittings !== null) v.fittings = parseFittings(o.fittings, `${path}.fittings`);
  if (o.packed !== undefined && o.packed !== null) v.packed = parsePacked(o.packed, `${path}.packed`);
  if (o.packed_note !== undefined && o.packed_note !== null) v.packed_note = str(o, 'packed_note', path);
  return v;
}

/** Check ``raw`` against the forms schema; throws ``FormsDataError`` naming the bad field. */
export function parseForms(raw: unknown): FormsData {
  const o = obj(raw, 'data');
  if (!Array.isArray(o.variants) || o.variants.length === 0) fail('data.variants', 'expected a non-empty array');
  const variants = o.variants.map((v: unknown, i) => parseVariant(v, `data.variants[${i}]`));
  const seen = new Set<string>();
  for (const v of variants) {
    if (seen.has(v.key)) fail('data.variants', `duplicate key "${v.key}"`);
    seen.add(v.key);
  }
  return { variants };
}

/** The inline export's JSON if the page carries one, else ``url`` fetched. */
export async function loadForms(
  url: string,
  doc: Pick<Document, 'getElementById'> = document,
  fetcher: (url: string) => Promise<Pick<Response, 'ok' | 'status' | 'json'>> = (u) => fetch(u),
): Promise<FormsData> {
  const inline = doc.getElementById('forms-data');
  const text = inline?.textContent?.trim();
  if (text) return parseForms(JSON.parse(text));
  const res = await fetcher(url);
  if (!res.ok) throw new FormsDataError(`${url}: HTTP ${res.status}`);
  return parseForms(await res.json());
}
