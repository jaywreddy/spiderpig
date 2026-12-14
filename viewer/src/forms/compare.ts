// The comparison figures beside each design: wood in litres against the most any design
// uses, and the saving as the data states it.

import type { Variant } from './data';

/** Each design's wood as a share of the largest (0..1; 0 when none uses any). */
export function woodShares(variants: readonly Pick<Variant, 'key' | 'wood_l'>[]): Map<string, number> {
  const most = Math.max(0, ...variants.map((v) => v.wood_l));
  return new Map(variants.map((v) => [v.key, most > 0 ? Math.max(0, v.wood_l) / most : 0]));
}

export function formatLitres(l: number): string {
  return `${l.toFixed(l < 10 ? 2 : 1)} L`;
}

export function formatSaving(pct: number): string {
  const r = Math.round(pct * 10) / 10;
  if (r === 0) return 'no wood saved';
  return r > 0 ? `${r}% less wood` : `${-r}% more wood`;
}

export function formatTheta(theta: number): string {
  const r = Math.round(theta * 10) / 10;
  return `${r < 0 ? '−' : ''}${Math.abs(r).toFixed(1)}°`;
}
