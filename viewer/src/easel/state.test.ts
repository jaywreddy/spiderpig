import { describe, expect, it } from 'vitest';
import { highlight, initial, present, range, sample, seek, steps } from './state';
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

  it('distinguishes a pair glued together from the right and left installations', () => {
    for (const side of [-1, 1]) {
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
  expect(present(8, 'sickle', -1)).toBe(false);
  expect(present(9, 'sickle', -1)).toBe(true);
  expect(present(11, 'reaction', 1)).toBe(true);
  expect(present(11, 'crank', 1)).toBe(false);
  expect(present(12, 'spline', 1)).toBe(true);
  expect(present(12, 'crank', 1)).toBe(true);
  expect(present(13, 'belleville', 1)).toBe(true);
});
