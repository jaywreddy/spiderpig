import { describe, expect, it } from 'vitest';
import { applyPose, gripPose, POSE_ROWS, poseAt, posedSamples, sweep, sweptBounds, THETA_MAX, THETA_MIN, type Pose } from './pose';

/** A table whose row i is [i, 2i, -i, angle(θ)], θ = THETA_MIN + i. */
function table(angle: (theta: number) => number = (t) => t): number[][] {
  return Array.from({ length: POSE_ROWS }, (_, i) => [i, 2 * i, 0 - i, angle(THETA_MIN + i)]);
}

describe('poseAt', () => {
  it('covers θ = -50..30 inclusive in 81 rows', () => {
    expect(POSE_ROWS).toBe(81);
    expect(THETA_MAX - THETA_MIN).toBe(80);
  });

  it('returns the rows exactly at whole degrees', () => {
    const t = table();
    expect(poseAt(t, THETA_MIN)).toEqual([0, 0, 0, -50]);
    expect(poseAt(t, 0)).toEqual([50, 100, -50, 0]);
    expect(poseAt(t, THETA_MAX)).toEqual([80, 160, -80, 30]);
  });

  it('interpolates linearly between rows', () => {
    const p = poseAt(table(), 12.25);
    const i = 62.25;
    expect(p[0]).toBeCloseTo(i);
    expect(p[1]).toBeCloseTo(2 * i);
    expect(p[2]).toBeCloseTo(-i);
    expect(p[3]).toBeCloseTo(12.25);
  });

  it('lerps continuous (unwrapped) angles without wrapping through ±180', () => {
    const t = table((th) => 170 + th * 0.5);   // passes 180 near θ = 20
    expect(poseAt(t, 20.5)[3]).toBeCloseTo(180.25);
    expect(poseAt(t, 29.5)[3]).toBeCloseTo(184.75);
  });

  it('clamps outside the sweep', () => {
    const t = table();
    expect(poseAt(t, -90)).toEqual(poseAt(t, THETA_MIN));
    expect(poseAt(t, 99)).toEqual(poseAt(t, THETA_MAX));
  });

  it('is identity with no table', () => {
    expect(poseAt(undefined, 3)).toEqual([0, 0, 0, 0]);
    expect(poseAt([], 3)).toEqual([0, 0, 0, 0]);
  });
});

describe('applyPose', () => {
  it('rotates about z, then translates', () => {
    const p: Pose = [10, 20, 30, 90];
    const [x, y, z] = applyPose(p, [1, 0, 5]);
    expect(x).toBeCloseTo(10);
    expect(y).toBeCloseTo(21);
    expect(z).toBeCloseTo(35);
  });
});

describe('sweptBounds', () => {
  it('bounds the box over every row', () => {
    const rows = [[0, 0, 0, 0], [100, 0, 0, 90]];
    const padded = Array.from({ length: POSE_ROWS }, (_, i) => (i < 40 ? rows[0]! : rows[1]!));
    const b = sweptBounds([0, 0, 0], [10, 1, 2], padded);
    // row 0: x 0..10, y 0..1; row 1 (90° about z, then +100 x): x 99..100, y 0..10
    expect(b.min[0]).toBeCloseTo(0);
    expect(b.max[0]).toBeCloseTo(100);
    expect(b.min[1]).toBeCloseTo(0);
    expect(b.max[1]).toBeCloseTo(10);
    expect(b.min[2]).toBeCloseTo(0);
    expect(b.max[2]).toBeCloseTo(2);
  });

  it('is the local box with no table', () => {
    expect(sweptBounds([-1, -2, -3], [1, 2, 3], undefined)).toEqual({ min: [-1, -2, -3], max: [1, 2, 3] });
  });
});

describe('sweep', () => {
  it('advances in its direction', () => {
    expect(sweep(0, 1, 0.5, 20)).toEqual({ theta: 10, dir: 1 });
    expect(sweep(0, -1, 0.5, 20)).toEqual({ theta: -10, dir: -1 });
  });

  it('turns back at each end, folding the overshoot', () => {
    expect(sweep(28, 1, 0.25, 20)).toEqual({ theta: 27, dir: -1 });
    expect(sweep(-48, -1, 0.25, 20)).toEqual({ theta: -47, dir: 1 });
  });

  it('never leaves the range on a long frame', () => {
    const s = sweep(0, 1, 100, 20);
    expect(s.theta).toBeGreaterThanOrEqual(THETA_MIN);
    expect(s.theta).toBeLessThanOrEqual(THETA_MAX);
  });
});

describe('posedSamples', () => {
  it('poses each kept vertex at every θ, statics once', () => {
    const turn = Array.from({ length: POSE_ROWS }, (_, i) => [0, 0, 0, THETA_MIN + i]);
    const pts = posedSamples([
      { vertices: [1, 0, 0, 5, 5, 5], poses: turn },
      { vertices: [7, 8, 9, 0, 0, 0, 1, 1, 1] },
    ], [0, 30], 2);
    // moving part: vertex 0 only (stride 2), at two θ; static: vertices 0 and 2
    expect(pts.length).toBe((2 + 2) * 3);
    expect([...pts.slice(0, 3)].map((x) => Math.round(x * 1e4) / 1e4)).toEqual([1, 0, 0]);
    expect(pts[3]).toBeCloseTo(Math.cos(Math.PI / 6));
    expect(pts[4]).toBeCloseTo(0.5);
    expect([...pts.slice(6)]).toEqual([7, 8, 9, 1, 1, 1]);
  });
});

it('keeps a screw grip on the rim across one full turn between rows', () => {
  const turns = Array.from({length: POSE_ROWS}, (_, i) => i);
  const [x, y, z] = gripPose({axis: [240, 430, 245], radius: 36, turns}, 0, -49.5);
  expect(x).toBeCloseTo(240);
  expect(y).toBeCloseTo(394);
  expect(z).toBeCloseTo(245);
});
