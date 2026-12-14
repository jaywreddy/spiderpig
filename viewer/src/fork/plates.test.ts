import { describe, expect, it } from 'vitest';
import { parseFork, type ForkData, type Frame } from './data';
import { boxAt, CALLOUTS, dimsOf, focusPoints, isPlate, kindOf, kitLines, kitTotals, matches, mm, plateSpec, PLATE_IDS, setupNumber, SETUP_STEPS, tiltText } from './plates';
import { plyGeometry, sheetAxes, sheetOf } from './wood';

const I: Frame = [0, 0, 0, 0, 0, 0, 1, 1];
const HIDDEN: Frame = [0, 0, 0, 0, 0, 0, 1, 0];

const MERGED = ['hero', 'rest', 'pour', 'drive', 'kit', 'packed', ...Array.from({ length: SETUP_STEPS }, (_, i) => `step${i + 1}`)];
const TRAVEL = ['ready', 'level', 'keys', 'lift', 'park', 'wrap', 'drive', 'turn', 'nest', 'lid'];

function steps(names: string[]): Pick<ForkData, 'steps'> {
  return { steps: names.map((name) => ({ name, title: name, body: '' })) };
}

/** A box part, ``sx`` x ``sy`` x ``sz`` mm, centred on the origin. */
function boxMesh(sx: number, sy: number, sz: number): { vertices: number[]; faces: number[] } {
  const vertices: number[] = [];
  for (const x of [-sx / 2, sx / 2]) for (const y of [-sy / 2, sy / 2]) for (const z of [-sz / 2, sz / 2]) vertices.push(x, y, z);
  // corners: index = 4 ix + 2 iy + iz; two triangles per side, outward
  const faces = [
    0, 1, 3, 0, 3, 2, 4, 6, 7, 4, 7, 5, // x-, x+
    0, 4, 5, 0, 5, 1, 2, 3, 7, 2, 7, 6, // y-, y+
    0, 2, 6, 0, 6, 4, 1, 5, 7, 1, 7, 3, // z-, z+
  ];
  return { vertices, faces };
}

describe('plateSpec', () => {
  it('finds every merged step by name, nothing provisional', () => {
    for (const id of PLATE_IDS) {
      const s = plateSpec(id, steps(MERGED));
      expect(s.provisional, id).toBe(false);
      expect(s.missing).toEqual([]);
    }
    const setup = plateSpec('setup', steps(MERGED));
    expect(setup.views.map((v) => v.stepName)).toEqual(MERGED.slice(6));
    expect(new Set(setup.views.map((v) => v.shareKey))).toEqual(new Set(['setup']));
    const swing = plateSpec('swing', steps(MERGED));
    expect(swing.views.map((v) => v.stepName)).toEqual(['rest', 'pour']);
    expect(swing.views[0]!.dir).toEqual(swing.views[1]!.dir);
    expect(plateSpec('drive', steps(MERGED)).views[0]!.focus).toEqual(['drive']);
  });
  it('shows the packed state and only the declared hand operations for Fold', () => {
    const data = { ...steps(['drive', 'limiter', 'packed', 'step1', 'step2']), foldActions: 2 };
    const strip = plateSpec('setup', data);
    expect(strip.views.map(v => v.stepName)).toEqual(['packed', 'step1', 'step2']);
    expect(strip.missing).toEqual([]);
    expect(plateSpec('setup', { ...data, foldActions: 3 }).missing).toEqual(['step3']);
    expect(isPlate('limiter')).toBe(true);
    expect(plateSpec('limiter', data).views[0]!.stepName).toBe('limiter');
  });
  it('falls back on the Travel scene and says so', () => {
    const hero = plateSpec('hero', steps(TRAVEL));
    expect(hero.provisional).toBe(true);
    expect(hero.missing).toEqual(['hero']);
    expect(hero.views[0]!.stepName).toBe('ready');
    expect(plateSpec('packed', steps(TRAVEL)).views[0]!.stepName).toBe('nest');
    expect(plateSpec('drive', steps(TRAVEL)).views[0]!.stepName).toBe('drive');
    expect(plateSpec('drive', steps(TRAVEL)).provisional).toBe(false);
    const setup = plateSpec('setup', steps(TRAVEL));
    expect(setup.provisional).toBe(true);
    expect(setup.views.map((v) => v.stepName)).toEqual(TRAVEL);
    expect(plateSpec('kit', steps(TRAVEL)).missing).toEqual(['kit']);
  });
  it('numbers the plates in order and knows their ids', () => {
    expect(PLATE_IDS.map((id) => plateSpec(id, steps(MERGED)).n)).toEqual([1, 2, 3, 4, 5, 6, 7, 8]);
    expect(isPlate('hero')).toBe(true);
    expect(isPlate('heroes')).toBe(false);
    expect(isPlate(null)).toBe(false);
  });
});

describe('kit', () => {
  const part = (name: string, material: string, extra: Record<string, string> = {}, frames: Frame[] = [I, I]) => ({
    name, role: 'pivot', material, ...boxMesh(10, 10, 10), frames, ...extra,
  });
  const raw = {
    steps: [{ name: 'kit', title: 'Kit', body: '' }, { name: 'packed', title: 'Packed', body: '' }],
    parts: [
      part('Rib', 'birch', { kind: 'wood', label: 'Tray rib', qty_key: 'rib' }),
      part('Rib', 'birch', { kind: 'wood', label: 'Tray rib', qty_key: 'rib' }),
      part('Neck blade', 'walnut', { kind: 'wood' }),
      part('Nut 1', 'steel', { kind: 'hardware', label: '1/2-13 hex nut', qty_key: 'hexnut' }),
      part('Nut 2', 'steel', { kind: 'hardware', label: '1/2-13 hex nut', qty_key: 'hexnut' }),
      part('Washer', 'clear', { kind: 'hardware', finish: 'nylon' }),
      part('Cam strap', 'strap', { kind: 'strap' }),
      part('Bottle', 'green', { kind: 'bottle' }),
      part('Gone', 'steel', { kind: 'hardware' }, [HIDDEN, I]),
    ],
    box: [100, 100, 100],
  };
  it('keeps the merged fields through the parser', () => {
    const d = parseFork(raw);
    expect(d.parts[0]!.label).toBe('Tray rib');
    expect(d.parts[0]!.qty_key).toBe('rib');
    expect(d.parts[5]!.finish).toBe('nylon');
    expect(d.parts[2]!.label).toBeUndefined();
  });
  it('counts lines by qty_key, wood and hardware apart, only what the step shows', () => {
    const d = parseFork(raw);
    const lines = kitLines(d.parts, 0);
    expect(lines.map((l) => [l.label, l.kind, l.qty])).toEqual([
      ['Tray rib', 'wood', 2], ['Neck blade', 'wood', 1], ['1/2-13 hex nut', 'hardware', 2],
      ['Washer', 'hardware', 1], ['Cam strap', 'hardware', 1],
    ]);
    expect(kitTotals(lines)).toEqual({ wood: 3, hardware: 4, woodLines: 2, hardwareLines: 3 });
    expect(kitTotals(kitLines(d.parts, 1)).hardware).toBe(5);
  });
  it('classifies by material when the scene has no kind (Travel)', () => {
    expect(kindOf({ material: 'walnut', role: 'cradle' })).toBe('wood');
    expect(kindOf({ material: 'steel', role: 'pivot' })).toBe('hardware');
    expect(kindOf({ material: 'clear', role: 'guard' })).toBe('other');
    expect(kindOf({ material: 'clear', role: 'pivot', kind: 'hardware' })).toBe('hardware');
    expect(kindOf({ material: 'birch', role: 'receiver', kind: 'receiver' })).toBe('other');
  });
});

describe('measures', () => {
  it('boxes the visible parts at a step and reads L x W x H', () => {
    const a = { name: 'a', role: 'base', material: 'birch' as const, ...boxMesh(600, 12, 100), frames: [I, HIDDEN] };
    const b = { name: 'b', role: 'base', material: 'birch' as const, ...boxMesh(20, 300, 20), frames: [[0, 150, 200, 0, 0, 0, 1, 1] as Frame, I] };
    const box = boxAt([a, b], 0)!;
    expect(box.min).toEqual([-300, -6, -50]);
    expect(box.max).toEqual([300, 300, 210]);
    expect(dimsOf(box)).toMatchObject({ l: 600, w: 260, h: 306 });
    expect(dimsOf(box).litres).toBeCloseTo((600 * 260 * 306) / 1e6, 6);
    expect(boxAt([a], 1)).toBeNull();
    expect(mm(1234.4)).toBe('1,234');
  });
  it('parses step dims and notes, and rejects malformed ones', () => {
    const raw = {
      steps: [{ name: 'packed', title: 'P', body: '', dims: [{ a: [0, 0, 0], b: [10, 0, 0], text: '10 mm' }], notes: [{ text: 'Strap', at: [1, 2, 3] }], camera: { target: [0, 0, 0], dir: [1, 1, 1], radius: 400 } }],
      parts: [{ name: 'p', role: 'base', material: 'birch', ...boxMesh(1, 1, 1), frames: [I] }],
      box: [1, 1, 1],
    };
    const d = parseFork(raw);
    expect(d.steps[0]!.dims).toEqual([{ a: [0, 0, 0], b: [10, 0, 0], text: '10 mm' }]);
    expect(d.steps[0]!.notes![0]!.at).toEqual([1, 2, 3]);
    expect(d.steps[0]!.camera!.radius).toBe(400);
    const bad = structuredClone(raw);
    (bad.steps[0]!.dims[0] as { a: number[] }).a = [0, 0];
    expect(() => parseFork(bad)).toThrow(/dims\[0\]\.a/);
  });
});

describe('plywood', () => {
  it('finds a sheet normal, the long grain and the ply count', () => {
    const { vertices, faces } = boxMesh(400, 36, 120);   // three 12 mm plies, lying flat
    const ax = sheetAxes(vertices, faces);
    expect(Math.abs(ax.t[1])).toBeCloseTo(1, 6);
    expect(Math.abs(ax.g[0])).toBeCloseTo(1, 6);
    expect(ax.thick).toBeCloseTo(36, 6);
    expect(ax.sheet).toBe(12);
    expect(sheetOf(12.2)).toBe(12);
    expect(sheetOf(18)).toBe(18);
    expect(sheetOf(4)).toBe(12);
  });
  it('splits faces from cut edges and maps the edges across one sheet', () => {
    const { vertices, faces } = boxMesh(300, 80, 12);   // standing on edge: normal z
    const g = plyGeometry(vertices, faces);
    expect(g.groups).toEqual([{ start: 0, count: 12, materialIndex: 0 }, { start: 12, count: 24, materialIndex: 1 }]);
    const uv = g.getAttribute('uv');
    let lo = Infinity, hi = -Infinity;
    for (let i = 12; i < 36; i++) { lo = Math.min(lo, uv.getY(i)); hi = Math.max(hi, uv.getY(i)); }
    expect(lo).toBeCloseTo(0, 6);
    expect(hi).toBeCloseTo(1, 6);
  });
});

describe('words', () => {
  it('writes tilts with a true minus', () => {
    expect(tiltText(-50)).toBe('−50°');
    expect(tiltText(30.2)).toBe('+30°');
    expect(tiltText(0)).toBe('0°');
    expect(tiltText(undefined)).toBe('');
  });
  it('matches hero callouts by name, label or the stained cradle wood', () => {
    const [funnel, ring, stain] = CALLOUTS.hero!;
    expect(matches(funnel!, { name: '8 in funnel', material: 'black', role: 'receiver' })).toBe(true);
    expect(matches(ring!, { name: 'w:collar#1', label: 'Shoulder ring', material: 'birch', role: 'cradle' })).toBe(true);
    expect(matches(stain!, { name: 'Neck blade', material: 'walnut', role: 'cradle' })).toBe(true);
    expect(matches(stain!, { name: 'Handwheel', material: 'walnut', role: 'drive' })).toBe(false);
  });
  it('puts the Runner callout on the runners only, never a frame that names them', () => {
    const runner = CALLOUTS.hero!.find((c) => c.text === 'Runner')!;
    expect(matches(runner, { name: 'Drive-side runner, tab slots', key: 'runner-b', material: 'birch', role: 'base' })).toBe(true);
    expect(matches(runner, { name: 'Drive-side frame, solid at A, tabs into the runner', label: 'Drive frame', key: 'frame-b', material: 'birch', role: 'drive' })).toBe(false);
    // Travel parts carry no key: their names decide
    expect(matches(runner, { name: 'Runner', material: 'birch', role: 'base' })).toBe(true);
  });
  it('zooms setup steps 4 to 11 on the scene camera, the first three fit everything', () => {
    const cam = { target: [100, 50, -20] as [number, number, number], dir: [0, 0, 1] as [number, number, number], radius: 200 };
    expect(setupNumber('step11')).toBe(11);
    expect(setupNumber('hero')).toBe(0);
    expect(focusPoints('step3', cam)).toBeNull();
    expect(focusPoints('step4', { target: cam.target })).toBeNull();
    const pts = focusPoints('step4', cam)!;
    expect(pts.length).toBe(14 * 3);
    // round the target, never under the table
    for (let i = 0; i < pts.length; i += 3) {
      expect(pts[i + 1]!).toBeGreaterThanOrEqual(0);
      if (pts[i + 1]! > 0) expect(Math.hypot(pts[i]! - 100, pts[i + 1]! - 50, pts[i + 2]! + 20)).toBeCloseTo(200, 6);
    }
    expect(Math.max(...pts.filter((_, i) => i % 3 === 1))).toBeCloseTo(250, 6);
  });
  it('marks every plate provisional when the scene says its geometry is', () => {
    const raw = {
      source: { provisional: true },
      steps: [{ name: 'hero', title: 'H', body: '', tilt_deg: 16 }],
      parts: [{ name: 'p', role: 'base', material: 'birch', vertices: [0, 0, 0, 1, 0, 0, 0, 1, 0], faces: [0, 1, 2], frames: [I] }],
      box: [1, 1, 1],
    };
    const d = parseFork(raw);
    expect(d.provisional).toBe(true);
    expect(d.steps[0]!.tilt_deg).toBe(16);
    expect(plateSpec('hero', d)).toMatchObject({ provisional: true, missing: [] });
    expect(parseFork({ ...raw, source: { provisional: false } }).provisional).toBeUndefined();
  });
});
