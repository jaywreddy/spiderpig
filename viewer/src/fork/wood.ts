// Plywood for the plates: each cut part's faces carry long birch grain along its longest
// in-plane axis, its cut edges the plies (nine to a 12 mm sheet, cross plies darker, thin
// glue lines). No UVs come with the scene, so they are projected here per triangle from
// the part's own axes: the sheet normal (the dominant face normal) and the in-plane
// principal direction. Pure geometry is exported for the tests; textures need a canvas.

import * as THREE from 'three';

export type V3 = [number, number, number];

const dot = (a: V3, b: V3): number => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const cross = (a: V3, b: V3): V3 => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
const norm = (a: V3): V3 => { const n = Math.hypot(...a) || 1; return [a[0] / n, a[1] / n, a[2] / n]; };

/** The dominant eigenvector of a symmetric 3 x 3 (row-major), by power iteration. */
function principal(m: number[], seed: V3): V3 {
  let v = norm(seed);
  for (let k = 0; k < 64; k++) {
    const w: V3 = [
      m[0]! * v[0] + m[1]! * v[1] + m[2]! * v[2],
      m[3]! * v[0] + m[4]! * v[1] + m[5]! * v[2],
      m[6]! * v[0] + m[7]! * v[1] + m[8]! * v[2],
    ];
    const n = Math.hypot(...w);
    if (n < 1e-12) break;
    v = [w[0] / n, w[1] / n, w[2] / n];
  }
  return v;
}

export interface SheetAxes {
  /** The sheet normal (thickness direction). */
  t: V3;
  /** The grain: the longest in-plane direction. */
  g: V3;
  /** ``t x g``. */
  h: V3;
  /** Extent along ``t``, mm, and where it starts. */
  thick: number;
  t0: number;
  /** The veneer thickness the edge stripes repeat at (one sheet). */
  sheet: number;
}

/** Sheets the stripes snap to, first that divides the part's thickness wins. */
export const SHEETS = [12, 18, 6, 9, 15, 24] as const;

export function sheetOf(thick: number): number {
  for (const s of SHEETS) {
    const n = Math.round(thick / s);
    if (n >= 1 && Math.abs(thick - n * s) <= 0.75) return s;
  }
  return 12;
}

export function sheetAxes(vertices: ArrayLike<number>, faces: ArrayLike<number>): SheetAxes {
  const m = [0, 0, 0, 0, 0, 0, 0, 0, 0];
  const p = (i: number): V3 => [vertices[3 * i]!, vertices[3 * i + 1]!, vertices[3 * i + 2]!];
  for (let f = 0; f < faces.length; f += 3) {
    const a = p(faces[f]!), b = p(faces[f + 1]!), c = p(faces[f + 2]!);
    const n = cross([b[0] - a[0], b[1] - a[1], b[2] - a[2]], [c[0] - a[0], c[1] - a[1], c[2] - a[2]]);
    const area2 = Math.hypot(...n);
    if (area2 < 1e-12) continue;
    // area-weighted n nᵀ: |n|² / |n| = area x unit outer product (x2, constant)
    for (let r = 0; r < 3; r++) for (let k = 0; k < 3; k++) m[3 * r + k]! += (n[r]! * n[k]!) / area2;
  }
  const t = principal(m, [0.31, 0.83, 0.47]);
  // in-plane covariance of the vertices
  const nv = vertices.length / 3;
  let cx = 0, cy = 0, cz = 0;
  for (let i = 0; i < nv; i++) { cx += vertices[3 * i]!; cy += vertices[3 * i + 1]!; cz += vertices[3 * i + 2]!; }
  cx /= nv || 1; cy /= nv || 1; cz /= nv || 1;
  const c = [0, 0, 0, 0, 0, 0, 0, 0, 0];
  let lo = Infinity, hi = -Infinity;
  for (let i = 0; i < nv; i++) {
    const v = p(i);
    const d: V3 = [v[0] - cx, v[1] - cy, v[2] - cz];
    const dt = dot(d, t);
    lo = Math.min(lo, dot(v, t)); hi = Math.max(hi, dot(v, t));
    const q: V3 = [d[0] - dt * t[0], d[1] - dt * t[1], d[2] - dt * t[2]];
    for (let r = 0; r < 3; r++) for (let k = 0; k < 3; k++) c[3 * r + k]! += q[r]! * q[k]!;
  }
  const seed = Math.abs(t[0]) < 0.9 ? cross(t, [1, 0, 0]) : cross(t, [0, 1, 0]);
  let g = principal(c, cross(seed, t));
  // keep g in the plane (numerically) and h right-handed
  const gt = dot(g, t);
  g = norm([g[0] - gt * t[0], g[1] - gt * t[1], g[2] - gt * t[2]]);
  const thick = nv ? hi - lo : 0;
  return { t, g, h: cross(t, g), thick, t0: lo, sheet: sheetOf(thick) };
}

/** Face tiles are this many mm; the edge texture repeats along an edge this often. */
export const FACE_TILE_MM = 640;
export const EDGE_TILE_MM = 320;

/**
 * A non-indexed geometry with two groups, 0 the faces (grain) and 1 the cut edges
 * (plies), and UVs for each. ``seed`` shifts the grain so parts don't repeat one figure.
 */
export function plyGeometry(vertices: ArrayLike<number>, faces: ArrayLike<number>, seed = 0): THREE.BufferGeometry {
  const ax = sheetAxes(vertices, faces);
  const face: number[] = [], faceUv: number[] = [], edge: number[] = [], edgeUv: number[] = [];
  const ou = (seed * 0.618) % 1, ov = (seed * 0.382) % 1;
  for (let f = 0; f < faces.length; f += 3) {
    const tri: V3[] = [0, 1, 2].map((k) => {
      const i = faces[f + k]!;
      return [vertices[3 * i]!, vertices[3 * i + 1]!, vertices[3 * i + 2]!] as V3;
    });
    const [a, b, c] = tri as [V3, V3, V3];
    const n = norm(cross([b[0] - a[0], b[1] - a[1], b[2] - a[2]], [c[0] - a[0], c[1] - a[1], c[2] - a[2]]));
    const isFace = Math.abs(dot(n, ax.t)) > 0.6;
    const tan = isFace ? ax.g : norm(cross(ax.t, n));
    for (const v of tri) {
      if (isFace) {
        face.push(...v);
        faceUv.push(dot(v, ax.g) / FACE_TILE_MM + ou, dot(v, ax.h) / (FACE_TILE_MM * 0.5) + ov);
      } else {
        edge.push(...v);
        edgeUv.push(dot(v, tan) / EDGE_TILE_MM + ou, (dot(v, ax.t) - ax.t0) / ax.sheet);
      }
    }
  }
  const g = new THREE.BufferGeometry();
  g.setAttribute('position', new THREE.Float32BufferAttribute([...face, ...edge], 3));
  g.setAttribute('uv', new THREE.Float32BufferAttribute([...faceUv, ...edgeUv], 2));
  g.addGroup(0, face.length / 3, 0);
  g.addGroup(face.length / 3, edge.length / 3, 1);
  return g;
}

// ---- textures ----------------------------------------------------------------------

/** A seeded PRNG (mulberry32), so every plate draws the same grain. */
export function rng(seed: number): () => number {
  let a = seed >>> 0;
  return () => {
    a = (a + 0x6d2b79f5) >>> 0;
    let t = a;
    t = Math.imul(t ^ (t >>> 15), t | 1);
    t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

function canvas(w: number, h: number): [HTMLCanvasElement, CanvasRenderingContext2D] {
  const c = document.createElement('canvas');
  c.width = w; c.height = h;
  const ctx = c.getContext('2d');
  if (!ctx) throw new Error('No 2D canvas for the wood');
  return [c, ctx];
}

/** A tileable streak along x: whole periods across the width, drawn again across the wrap. */
function streak(ctx: CanvasRenderingContext2D, w: number, h: number, y: number, amp: number,
  periods: number, phase: number, width: number, style: string): void {
  for (const dy of [-h, 0, h]) {
    ctx.beginPath();
    for (let x = 0; x <= w; x += 8) {
      const u = (x / w) * Math.PI * 2;
      const yy = y + dy + amp * Math.sin(u * periods + phase) + amp * 0.35 * Math.sin(u * (periods * 3 + 1) + phase * 1.7);
      if (x === 0) ctx.moveTo(x, yy); else ctx.lineTo(x, yy);
    }
    ctx.lineWidth = width;
    ctx.strokeStyle = style;
    ctx.stroke();
  }
}

/** Rotary-cut birch: a pale, quiet figure of long soft streaks. */
export function birchFace(size = 1024): THREE.CanvasTexture {
  const [c, ctx] = canvas(size, size);
  const r = rng(7);
  ctx.fillStyle = '#e9d6b4';
  ctx.fillRect(0, 0, size, size);
  // broad mottling: wide, very faint bands
  for (let i = 0; i < 26; i++) {
    const light = r() < 0.5;
    streak(ctx, size, size, r() * size, 6 + r() * 26, 1 + Math.floor(r() * 2), r() * 6.3,
      18 + r() * 60, light ? 'rgba(248,236,212,0.22)' : 'rgba(196,160,112,0.10)');
  }
  // fine grain lines
  for (let i = 0; i < 300; i++) {
    const dark = r() < 0.72;
    const a = dark ? 0.08 + r() * 0.16 : 0.08 + r() * 0.14;
    streak(ctx, size, size, r() * size, 2 + r() * 10, 1 + Math.floor(r() * 3), r() * 6.3,
      0.6 + r() * 2.2, dark ? `rgba(170,128,78,${a.toFixed(3)})` : `rgba(252,242,222,${a.toFixed(3)})`);
  }
  // the odd pin knot and fleck
  for (let i = 0; i < 40; i++) {
    const x = r() * size, y = r() * size, rx = 1.5 + r() * 4;
    ctx.fillStyle = `rgba(150,108,62,${(0.08 + r() * 0.15).toFixed(3)})`;
    ctx.beginPath();
    ctx.ellipse(x, y, rx * 3, rx * 0.6, 0, 0, Math.PI * 2);
    ctx.fill();
  }
  return texture(c);
}

/** A cut edge across one sheet (v = 0 → 1 is one sheet's thickness), u along the edge. */
export function plyEdge(plies = 9, w = 1024, h = 288): THREE.CanvasTexture {
  const [c, ctx] = canvas(w, h);
  const r = rng(11);
  const band = h / plies;
  for (let k = 0; k < plies; k++) {
    const y0 = k * band;
    const cross = k % 2 === 1;   // the cross plies show end grain: darker, speckled
    ctx.fillStyle = cross ? '#cfb084' : '#e6cfa6';
    ctx.fillRect(0, y0, w, band);
    if (cross) {
      for (let i = 0; i < 900; i++) {
        ctx.fillStyle = `rgba(122,86,48,${(0.10 + r() * 0.22).toFixed(3)})`;
        ctx.fillRect(r() * w, y0 + 2 + r() * (band - 4), 1 + r() * 2.5, 1 + r() * 1.5);
      }
    } else {
      for (let i = 0; i < 26; i++) {
        const y = y0 + 2 + r() * (band - 4);
        ctx.fillStyle = `rgba(160,118,70,${(0.06 + r() * 0.12).toFixed(3)})`;
        ctx.fillRect(0, y, w, 0.6 + r() * 1.2);
      }
    }
    // the glue line under each ply
    ctx.fillStyle = 'rgba(92,64,34,0.55)';
    ctx.fillRect(0, y0, w, Math.max(1, h / 220));
  }
  return texture(c);
}

function texture(c: HTMLCanvasElement): THREE.CanvasTexture {
  const t = new THREE.CanvasTexture(c);
  t.wrapS = t.wrapT = THREE.RepeatWrapping;
  t.colorSpace = THREE.SRGBColorSpace;
  t.anisotropy = 8;
  t.needsUpdate = true;
  return t;
}
