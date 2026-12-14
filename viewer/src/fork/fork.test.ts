import { describe, expect, it } from 'vitest';
import { caseDims, formatDims, loadFork, parseFork, ForkDataError, type Frame } from './data';
import { advance, applyPose, clampStep, ease, nearestStep, parseStep, poseAt, slerp, type Quat } from './timeline';
import { samplesAt, FORK_SPECS } from './stage';

const I: Frame = [0, 0, 0, 0, 0, 0, 1, 1];
const s = Math.SQRT1_2;
// 90° about y
const Y90: Frame = [100, 0, 0, 0, s, 0, s, 1];

function data(frames: Frame[][] = [[I, Y90, [0, 0, 0, 0, 0, 0, 1, 0]]], steps = 3) {
  return {
    steps: Array.from({ length: steps }, (_, i) => ({ name: `s${i}`, title: `Step ${i}`, body: '' })),
    parts: frames.map((f, i) => ({
      name: `p${i}`, role: 'frame', material: 'birch',
      vertices: [0, 0, 0, 10, 0, 0, 0, 10, 0], faces: [0, 1, 2], frames: f,
    })),
    box: [600, 120, 400],
  };
}

describe('parseFork', () => {
  it('accepts well-formed data and normalizes quaternions and visibility', () => {
    const d = parseFork(data([[I, [0, 0, 0, 0, 0, 0, 2, 0.7], I]]));
    expect(d.parts[0]!.frames[1]).toEqual([0, 0, 0, 0, 0, 0, 1, 1]);
    expect(d.box).toEqual([600, 120, 400]);
  });
  it('accepts the case materials', () => {
    for (const m of ['case', 'foam', 'lid']) {
      const raw = data(); raw.parts[0]!.material = m;
      expect(parseFork(raw).parts[0]!.material).toBe(m);
      expect(FORK_SPECS[m as 'case']).toBeDefined();
    }
    expect(FORK_SPECS.lid.opacity).toBeLessThan(0.5);
  });
  it('rejects a frame count other than the steps', () => {
    expect(() => parseFork(data([[I, I]]))).toThrow(/one per step/);
  });
  it('rejects unknown materials, bad faces and bad boxes', () => {
    const a = data(); a.parts[0]!.material = 'plutonium';
    expect(() => parseFork(a)).toThrow(ForkDataError);
    const b = data(); b.parts[0]!.faces = [0, 1, 3];
    expect(() => parseFork(b)).toThrow(/outside/);
    const c = data(); c.box = [1, 2];
    expect(() => parseFork(c)).toThrow(/box/);
  });
  it('prefers the inline script over fetching', async () => {
    const doc = { getElementById: () => ({ textContent: JSON.stringify(data()) }) } as unknown as Document;
    const d = await loadFork('/fork.json', doc, () => { throw new Error('fetched'); });
    expect(d.steps).toHaveLength(3);
    const none = { getElementById: () => null } as unknown as Document;
    await expect(loadFork('/fork.json', none, async () => ({ ok: false, status: 404, json: async () => ({}) })))
      .rejects.toThrow(/404/);
  });
});

describe('case dimensions', () => {
  it('reads L × W × H as x, z, y', () => {
    expect(caseDims([600, 120, 400])).toEqual({ l: 600, w: 400, h: 120 });
    expect(formatDims([1200, 95.5, 400])).toBe('1,200 × 400 × 95.5 mm');
  });
});

describe('timeline', () => {
  it('keeps the linkage on the sampled arc between rest and pour', () => {
    const raw = data([[I, I, Y90]]);
    raw.steps[1]!.name = 'rest';
    raw.steps[2]!.name = 'pour';
    Object.assign(raw.parts[0]!, { sweep: { pour: [I, [50, 35, 0, 0, 0, 0, 1, 1], Y90] } });
    const parts = parseFork(raw).parts;
    expect(samplesAt(parts, 1.5).slice(0, 3)).toEqual([50, 35, 0]);
    expect(samplesAt(parts, 2).slice(0, 3)).toEqual([100, 0, 0]);
  });
  const frames = parseFork(data()).parts[0]!.frames;
  it('hits each step exactly', () => {
    expect(poseAt(frames, 0)).toEqual({ t: [0, 0, 0], q: [0, 0, 0, 1], opacity: 1 });
    const p = poseAt(frames, 1);
    expect(p.t).toEqual([100, 0, 0]);
    expect(p.q[1]).toBeCloseTo(s);
  });
  it('lerps translation and slerps rotation halfway', () => {
    const p = poseAt(frames, 0.5);
    expect(p.t[0]).toBeCloseTo(50);
    // 45° about y
    expect(p.q[1]).toBeCloseTo(Math.sin(Math.PI / 8));
    expect(p.q[3]).toBeCloseTo(Math.cos(Math.PI / 8));
  });
  it('fades a part leaving between steps', () => {
    expect(poseAt(frames, 1.25).opacity).toBeCloseTo(0.75);
    expect(poseAt(frames, 2).opacity).toBe(0);
  });
  it('clamps outside the steps', () => {
    expect(poseAt(frames, -3)).toEqual(poseAt(frames, 0));
    expect(poseAt(frames, 9)).toEqual(poseAt(frames, 2));
    expect(clampStep(5, 3)).toBe(2);
    expect(nearestStep(1.6, 3)).toBe(2);
  });
  it('slerps the short way round', () => {
    const a: Quat = [0, 0, 0, 1];
    const b: Quat = [0, 0, 0, -1];   // the same rotation, the other sign
    const m = slerp(a, b, 0.5);
    expect(Math.abs(m[3])).toBeCloseTo(1);
    const c: Quat = [0, Math.sin(0.9 * Math.PI), 0, -Math.cos(0.1 * Math.PI)];
    const n = Math.hypot(...slerp(a, c, 0.3));
    expect(n).toBeCloseTo(1);
  });
  it('applies R v + t', () => {
    // 90° about y takes +x to -z
    const w = applyPose({ t: [100, 0, 0], q: [0, s, 0, s] }, [10, 0, 0]);
    expect(w[0]).toBeCloseTo(100); expect(w[2]).toBeCloseTo(-10);
  });
  it('samples only the parts shown', () => {
    const d = parseFork(data());
    expect(samplesAt(d.parts, 0)).toHaveLength(9);
    expect(samplesAt(d.parts, 2)).toHaveLength(0);
  });
});

describe('playback', () => {
  it('moves, holds on each step and stops at the last', () => {
    let st = { s: 0, hold: 0 };
    st = advance(st, 0.9, 3, 1.8, 0.5);
    expect(st.s).toBeCloseTo(0.5);
    st = advance(st, 1.0, 3, 1.8, 0.5);   // reaches 1 at 0.9, holds 0.1 of 0.5
    expect(st.s).toBe(1);
    expect(st.hold).toBeCloseTo(0.4);
    const end = advance(st, 100, 3, 1.8, 0.5);
    expect(end.s).toBe(2);
    expect(end.done).toBe(true);
  });
  it('eases and reads ?step', () => {
    expect(ease(0)).toBe(0); expect(ease(1)).toBe(1); expect(ease(0.5)).toBeCloseTo(0.5);
    expect(parseStep('3', 6)).toBe(2);
    expect(parseStep('9', 6)).toBe(0);
    expect(parseStep(null, 6)).toBe(0);
  });
});
