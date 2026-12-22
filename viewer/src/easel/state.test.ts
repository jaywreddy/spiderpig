import { describe, expect, it } from 'vitest';
import { highlight, initial, packOffset, present, range, sample, seek, steps } from './state';
import type { Pose, State } from './state';

const frame = (angle: number): Pose => ({ crank: [1, 2, angle] });
const data = {
  rest: -50,
  poses: Array.from({ length: 81 }, (_, i) => frame(-i)),
  fold: Array.from({ length: 91 }, (_, i) => frame(i)),
};

describe('the single Easel slider', () => {
  it.each([-50, -13, 0, 17, 30])('uses the baked crank at %i°', tilt => {
    const s = seek(initial, data, tilt);
    expect(sample(s, data).pose).toBe(data.poses[tilt - data.rest]);
    expect(sample(s, data).loaded).toBe(true);
  });

  it('clamps both ends and preserves the selected bottle and pour on folding', () => {
    const s: State = { ...initial, bottle: 'magnum', mode: 'fold' };
    for (const [value, index] of [[-2, 0], [50, 45], [101, 90]] as const) {
      const moved = seek(s, data, value);
      const result = sample(moved, data);
      expect(result.pose).toBe(data.fold[index]);
      expect(result.loaded).toBe(false);
      expect(moved.bottle).toBe('magnum');
      expect(moved.tilt).toBe(initial.tilt);
    }
    expect(seek(initial, data, 50).tilt).toBe(30);
    expect(seek(initial, data, -99).tilt).toBe(-50);
  });

  it('moves through all the build steps and shows the water test last', () => {
    const s: State = { ...initial, mode: 'build' };
    expect(range(s, data)).toEqual({ min: 1, max: 15, value: 1 });
    expect(seek(s, data, 0).step).toBe(1);
    const final = seek(s, data, 99);
    expect(final.step).toBe(steps.length);
    expect(sample(final, data).loaded).toBe(true);
    expect(sample(final, data).pose).toBe(data.poses[40]);
  });

  it('uses the pad, pour stop and level settings where the guide measures them', () => {
    for (const [step, tilt] of [[6, -50], [8, -50], [9, 30], [12, -50], [13, 0]] as const) {
      const result = sample({ ...initial, mode: 'build', step }, data);
      expect(result.pose).toBe(data.poses[tilt - data.rest]);
      expect(result.loaded).toBe(false);
    }
    expect(steps[10]![1]).toContain('FREE clockwise from the knob');
    expect(steps[12]![1]).toContain('35–42.5 N');
    expect(steps[12]![1]).toContain('27–32.5 N');
    expect(steps[13]![1]).toContain('3 L and both 6 L');
    expect(steps[14]![1]).toContain('50 releases at -10°');
    expect(steps[14]![1]).toContain('25 each way');
  });

  it('distinguishes a pair glued together from the right and left installations', () => {
    for (const side of [-1, 1]) {
      expect(highlight(2, 'boss', side)).toBe(true);
      expect(highlight(4, 'boss', side)).toBe(false);
      for (let step = 2; step <= steps.length; step++) {
        expect(present(step, 'boss', side)).toBe(present(step, 'plate', side));
      }
      expect(highlight(2, 'sickle', side)).toBe(true);
      expect(highlight(8, 'sickle', side)).toBe(side > 0);
      expect(highlight(9, 'sickle', side)).toBe(side < 0);
    }
    for (const part of ['sixv', 'doubler']) {
      expect(highlight(2, part, 0)).toBe(true);
      expect(present(5, part, 0)).toBe(false);
      expect(highlight(6, part, 0)).toBe(true);
      expect(present(8, part, 0)).toBe(true);
    }
    expect(highlight(7, 'dowel', 1)).toBe(true);
    expect(highlight(12, 'disc_BC', 1)).toBe(true);
  });
});

it('keeps later parts out of the way during assembly', () => {
  expect(present(4, 'panel', 0)).toBe(true);
  expect(present(4, 'prop', 1)).toBe(false);
  expect(present(6, 'plate', 1)).toBe(false);
  expect(present(6, 'panel', 0)).toBe(true);
  expect(highlight(6, 'pads', 1)).toBe(true);
  expect(present(8, 'sickle', -1)).toBe(false);
  expect(present(9, 'sickle', -1)).toBe(true);
  expect(present(11, 'reaction', 1)).toBe(true);
  expect(present(11, 'crank', 1)).toBe(false);
  expect(present(12, 'spline', 1)).toBe(true);
  expect(present(12, 'crank', 1)).toBe(true);
  expect(present(3, 'boss', 1)).toBe(true);
  for (const key of ['knob', 'belleville', 'nylock_pack', 'washer_pack', 'bush', 'disc_BC']) {
    expect(present(11, key, 1)).toBe(false);
    expect(highlight(12, key, 1)).toBe(true);
    expect(present(13, key, 1)).toBe(true);
  }
  expect(highlight(13, 'knob', 1)).toBe(true);
  expect(present(13, 'strap', 0)).toBe(false);
  expect(highlight(14, 'strap', 0)).toBe(true);
});

it('keeps the linings with their carriers in the exploded pack', () => {
  expect(present(11, 'plate', 1)).toBe(false);
  expect(present(12, 'rod', 1)).toBe(false);
  expect(present(12, 'reaction', 1)).toBe(true);
  expect(packOffset('reaction', 0)).toBe(packOffset('sprag', 0));
  expect(present(13, 'rod', 1)).toBe(true);
  for (const [face, carrier] of [['carbon', 'sprag'], ['carbon_crank', 'crank']] as const) {
    for (const index of [0, 1]) expect(packOffset(face, index)).toBe(packOffset(carrier, 0));
  }
  const offsets = [
    packOffset('disc_A', 0), packOffset('jam', 0), packOffset('spline', 0),
    packOffset('sprag', 0), packOffset('bush', 0), packOffset('disc_BC', 0),
    packOffset('bush', 1), packOffset('crank', 0), packOffset('disc_BC', 1),
    packOffset('washer_pack', 0), packOffset('belleville', 7), packOffset('washer_pack', 1),
    packOffset('nylock_pack', 0), packOffset('jam', 1),
  ];
  for (let i = 1; i < offsets.length; i++) expect(offsets[i]).toBeGreaterThan(offsets[i - 1]!);
});
