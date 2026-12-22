import { expect, it } from 'vitest';
import { vessel } from './model';

it('joins glass and paper at shared rings without a second surface under the label', () => {
  // One edge lands on a sample. The other lies between samples on a taper.
  const [neck, paper, heel] = vessel({
    profile: [[0, 10], [48, 20], [60, 22], [90, 25], [100, 25]],
  });
  for (const part of [neck, paper, heel]) part.computeBoundingBox();
  expect(neck.boundingBox!.max.y).toBe(paper.boundingBox!.min.y);
  expect(paper.boundingBox!.max.y).toBe(heel.boundingBox!.min.y);
  for (const [before, after] of [[neck, paper], [paper, heel]] as const) {
    const last = before.parameters.points.at(-1)!;
    expect(last).toEqual(after.parameters.points[0]);
    expect(last.y).toBeGreaterThan(before.parameters.points.at(-2)!.y);
    expect(last.y).toBeLessThan(after.parameters.points[1]!.y);
  }
});
