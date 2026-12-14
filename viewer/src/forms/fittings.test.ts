import { describe, expect, it } from 'vitest';
import { parseForms, SIZE_KEYS, type Variant } from './data';
import {
  assembledParts, effectiveMode, fittingOf, formatSetting, initialDesign, parseMode, parseSize,
  sceneParts, scrollArrows, settingRows,
} from './fittings';
import { POSE_ROWS } from './pose';

function part(name: string, role = 'frame', over: Record<string, unknown> = {}): Record<string, unknown> {
  return { name, material: 'birch', role, vertices: [0, 0, 0, 1, 0, 0, 0, 1, 0], faces: [0, 1, 2], ...over };
}

const poses = Array.from({ length: POSE_ROWS }, () => [0, 0, 0, 0]);

function fitting(key: string, over: Record<string, unknown> = {}): Record<string, unknown> {
  return {
    key, label: key[0]!.toUpperCase() + key.slice(1), front_u: 120, rear_u: 310.25, front_v: -4.5,
    rear_v: 12, heel_u: 402, parts: [part(`${key} bottle`, 'bottle', { poses }), part(`${key} peg`, 'cradle', { poses })],
    ...over,
  };
}

function variant(key: string, over: Record<string, unknown> = {}): Record<string, unknown> {
  return {
    key, name: key, mechanism: 'four-bar', note: 'n', wood_l: 2, saving: 0, budget: '$1',
    parts: [part('side')], ...over,
  };
}

const allSizes = (): Record<string, unknown>[] => SIZE_KEYS.map((k) => fitting(k));

describe('parseForms: fittings and packed', () => {
  it('accepts every size, in any order, and keeps the size order', () => {
    const d = parseForms({ variants: [variant('a', { fittings: [...allSizes()].reverse() })] });
    expect(d.variants[0]!.fittings!.map((f) => f.key)).toEqual([...SIZE_KEYS]);
    expect(d.variants[0]!.fittings![0]!.parts).toHaveLength(2);
  });

  it('leaves a design without fittings or packed as it was', () => {
    const v = parseForms({ variants: [variant('a')] }).variants[0]!;
    expect(v.fittings).toBeUndefined();
    expect(v.packed).toBeUndefined();
    expect(v.packed_note).toBeUndefined();
  });

  it('accepts a static packed scene and its note', () => {
    const v = parseForms({ variants: [variant('a', { packed: [part('flat')], packed_note: 'flat' })] }).variants[0]!;
    expect(v.packed).toHaveLength(1);
    expect(v.packed_note).toBe('flat');
  });

  it.each([
    ['a missing size', { fittings: allSizes().slice(1) }, 'missing size standard'],
    ['an unknown size', { fittings: [...allSizes(), fitting('nebuchadnezzar')] }, '.key'],
    ['a repeated size', { fittings: [...allSizes(), fitting('magnum')] }, 'duplicate size "magnum"'],
    ['a non-numeric setting', { fittings: [fitting('standard', { heel_u: '4' }), ...allSizes().slice(1)] }, '.heel_u'],
    ['a fitting with no parts', { fittings: [fitting('standard', { parts: [] }), ...allSizes().slice(1)] }, 'fittings[0].parts'],
    ['fittings not a list', { fittings: {} }, '.fittings'],
    ['a posed packed part', { packed: [part('flat', 'frame', { poses })] }, 'part is static'],
    ['a packed bottle', { packed: [part('b', 'bottle')] }, 'never packed'],
    ['a packed receiver', { packed: [part('r', 'receiver')] }, 'never packed'],
    ['an empty packed scene', { packed: [] }, '.packed'],
    ['a non-string packed note', { packed_note: 3 }, '.packed_note'],
  ])('rejects %s', (_, over, needle) => {
    expect(() => parseForms({ variants: [variant('a', over)] })).toThrow(needle);
  });
});

describe('fittings', () => {
  const d = parseForms({
    variants: [
      variant('old'),
      variant('new', { fittings: allSizes(), packed: [part('flat')] }),
      variant('newer', { fittings: allSizes() }),
    ],
  });
  const [old, fresh, newer] = d.variants as [Variant, Variant, Variant];

  it('opens on the URL design, else the first with sizes', () => {
    expect(initialDesign(d.variants, 'old').key).toBe('old');
    expect(initialDesign(d.variants, null).key).toBe('new');
    expect(initialDesign(d.variants, 'nope').key).toBe('new');
    expect(initialDesign([old], null).key).toBe('old');
  });

  it('reads the size and mode from the URL, defaulting to 6 L assembled', () => {
    expect(parseSize('magnum')).toBe('magnum');
    expect(parseSize(null)).toBe('methuselah');
    expect(parseSize('jug')).toBe('methuselah');
    expect(parseMode('packed')).toBe('packed');
    expect(parseMode('x')).toBe('assembled');
  });

  it('appends the size parts to the base parts', () => {
    const parts = sceneParts(fresh, 'magnum', 'assembled');
    expect(parts.map((p) => p.name)).toEqual(['side', 'magnum bottle', 'magnum peg']);
    expect(fittingOf(fresh, 'imperial')!.key).toBe('imperial');
  });

  it('draws a 6 L-only design the same at every size', () => {
    expect(fittingOf(old, 'standard')).toBeNull();
    expect(sceneParts(old, 'standard', 'assembled')).toBe(old.parts);
  });

  it('packs only a design with a packed scene', () => {
    expect(effectiveMode(fresh, 'packed')).toBe('packed');
    expect(sceneParts(fresh, 'standard', 'packed').map((p) => p.name)).toEqual(['flat']);
    expect(effectiveMode(newer, 'packed')).toBe('assembled');
    expect(sceneParts(newer, 'standard', 'packed')).toHaveLength(3);
  });

  it('holds every size in the assembled camera', () => {
    expect(assembledParts(fresh)).toHaveLength(1 + 2 * SIZE_KEYS.length);
    expect(assembledParts(old)).toEqual(old.parts);
  });

  it('reads out the settings', () => {
    expect(settingRows(fittingOf(fresh, 'standard')!)).toEqual([
      { label: 'Front', value: '120 / 4.5' },
      { label: 'Rear', value: '310.3 / −12' },
      { label: 'Heel', value: '402 mm' },
    ]);
    expect(formatSetting(-0.04)).toBe('0');
    expect(formatSetting(7.25)).toBe('7.3');
  });

  it('shows the scroll arrows only where the strip overflows', () => {
    expect(scrollArrows(0, 800, 800)).toEqual({ prev: false, next: false });
    expect(scrollArrows(0, 800, 1400)).toEqual({ prev: false, next: true });
    expect(scrollArrows(300, 800, 1400)).toEqual({ prev: true, next: true });
    expect(scrollArrows(599.5, 800, 1400)).toEqual({ prev: true, next: false });
  });
});
