// Bottle sizes and the packed scene: which parts a design draws for a size or packed, the
// size and mode a design actually shows, and the readout of a size's settings. Pure, so the
// page's choices are tested without a canvas.

import { DEFAULT_SIZE, SIZE_KEYS, type Fitting, type Part, type SizeKey, type Variant } from './data';

export type Mode = 'assembled' | 'packed';

/** The design the page opens on: the URL's, else the first with sizes, else the first. */
export function initialDesign(variants: readonly Variant[], wanted: string | null): Variant {
  return variants.find((v) => v.key === wanted)
    ?? variants.find((v) => v.fittings?.length)
    ?? variants[0]!;
}

export function parseSize(raw: string | null): SizeKey {
  return (SIZE_KEYS as readonly string[]).includes(raw ?? '') ? (raw as SizeKey) : DEFAULT_SIZE;
}

export function parseMode(raw: string | null): Mode {
  return raw === 'packed' ? 'packed' : 'assembled';
}

/** The fitting a design shows at ``size``; ``null`` for a design drawn for 6 L only. */
export function fittingOf(v: Variant, size: SizeKey): Fitting | null {
  return v.fittings?.find((f) => f.key === size) ?? null;
}

/** The mode a design shows: packed only if it has a packed scene. */
export function effectiveMode(v: Variant, wanted: Mode): Mode {
  return wanted === 'packed' && v.packed?.length ? 'packed' : 'assembled';
}

/** Every part drawn: the packed scene alone, or the base parts and the size's own. */
export function sceneParts(v: Variant, size: SizeKey, mode: Mode): Part[] {
  if (effectiveMode(v, mode) === 'packed') return v.packed!;
  const f = fittingOf(v, size);
  return f ? [...v.parts, ...f.parts] : v.parts;
}

/** Every part the assembled camera must hold, over every size. */
export function assembledParts(v: Variant): Part[] {
  return [...v.parts, ...(v.fittings ?? []).flatMap((f) => f.parts)];
}

export function formatSetting(x: number): string {
  const r = Math.round(x * 10) / 10;
  const s = Number.isInteger(r) ? String(r) : r.toFixed(1);
  return r < 0 ? `−${s.slice(1)}` : s;
}

export interface SettingRow { label: string; value: string }

/** The size's settings as the readout lists them. */
export function settingRows(f: Fitting): SettingRow[] {
  return [
    { label: 'Front', value: `${formatSetting(f.front_u)} / ${formatSetting(-f.front_v)}` },
    { label: 'Rear', value: `${formatSetting(f.rear_u)} / ${formatSetting(-f.rear_v)}` },
    { label: 'Heel', value: `${formatSetting(f.heel_u)} mm` },
  ];
}

/** Which scroll arrows a strip needs (a pixel of slack for fractional widths). */
export function scrollArrows(left: number, width: number, total: number): { prev: boolean; next: boolean } {
  return { prev: left > 1, next: left + width < total - 1 };
}
