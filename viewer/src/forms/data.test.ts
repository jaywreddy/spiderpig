import { describe, expect, it } from 'vitest';
import { FormsDataError, loadForms, parseForms } from './data';
import { POSE_ROWS } from './pose';
import { formatLitres, formatSaving, formatTheta, woodShares } from './compare';

function part(over: Record<string, unknown> = {}): Record<string, unknown> {
  return {
    name: 'side', material: 'birch', role: 'frame',
    vertices: [0, 0, 0, 1, 0, 0, 0, 1, 0], faces: [0, 1, 2], ...over,
  };
}

function variant(key: string, over: Record<string, unknown> = {}): Record<string, unknown> {
  return {
    key, name: key.toUpperCase(), mechanism: 'four-bar', note: 'n', wood_l: 2.5, saving: 12,
    budget: '$240', parts: [part()], ...over,
  };
}

describe('parseForms', () => {
  it('accepts the schema, poses included', () => {
    const poses = Array.from({ length: POSE_ROWS }, () => [0, 0, 0, 0]);
    const d = parseForms({ variants: [variant('a', { parts: [part({ poses })] }), variant('b')] });
    expect(d.variants.map((v) => v.key)).toEqual(['a', 'b']);
    expect(d.variants[0]!.parts[0]!.poses).toHaveLength(POSE_ROWS);
    expect(d.variants[1]!.parts[0]!.poses).toBeUndefined();
  });

  it.each([
    ['no variants', { variants: [] }, 'data.variants'],
    ['a bad material', { variants: [variant('a', { parts: [part({ material: 'oak' })] })] }, '.material'],
    ['a bad role', { variants: [variant('a', { parts: [part({ role: 'leg' })] })] }, '.role'],
    ['a face out of range', { variants: [variant('a', { parts: [part({ faces: [0, 1, 3] })] })] }, 'faces[2]'],
    ['ragged vertices', { variants: [variant('a', { parts: [part({ vertices: [0, 0] })] })] }, '.vertices'],
    ['a short pose table', { variants: [variant('a', { parts: [part({ poses: [[0, 0, 0, 0]] })] })] }, 'expected 81 rows'],
    ['a bad pose row', { variants: [variant('a', { parts: [part({ poses: Array.from({ length: POSE_ROWS }, () => [0, 0, 0]) })] })] }, 'poses[0]'],
    ['a non-numeric wood', { variants: [variant('a', { wood_l: '3' })] }, '.wood_l'],
    ['duplicate keys', { variants: [variant('a'), variant('a')] }, 'duplicate key'],
  ])('rejects %s', (_, raw, needle) => {
    expect(() => parseForms(raw)).toThrow(FormsDataError);
    expect(() => parseForms(raw)).toThrow(needle);
  });
});

describe('loadForms', () => {
  const json = { variants: [variant('a')] };
  const docWith = (text: string | null) => ({
    getElementById: (id: string) => (id === 'forms-data' && text !== null ? ({ textContent: text } as HTMLElement) : null),
  });

  it('reads the inline #forms-data first, without fetching', async () => {
    let fetched = false;
    const d = await loadForms('/x.json', docWith(JSON.stringify(json)), async () => {
      fetched = true;
      throw new Error('no');
    });
    expect(fetched).toBe(false);
    expect(d.variants[0]!.key).toBe('a');
  });

  it('fetches when there is no inline data', async () => {
    const d = await loadForms('/x.json', docWith(null), async () => ({ ok: true, status: 200, json: async () => json }));
    expect(d.variants).toHaveLength(1);
  });

  it('reports a failed fetch', async () => {
    await expect(loadForms('/x.json', docWith('  '), async () => ({ ok: false, status: 404, json: async () => null })))
      .rejects.toThrow('HTTP 404');
  });
});

describe('compare', () => {
  it('scales wood against the largest', () => {
    const s = woodShares([{ key: 'a', wood_l: 4 }, { key: 'b', wood_l: 1 }]);
    expect(s.get('a')).toBe(1);
    expect(s.get('b')).toBe(0.25);
    expect(woodShares([{ key: 'z', wood_l: 0 }]).get('z')).toBe(0);
  });

  it('formats the figures', () => {
    expect(formatLitres(2.345)).toBe('2.35 L');
    expect(formatLitres(12.34)).toBe('12.3 L');
    expect(formatSaving(18)).toBe('18% less wood');
    expect(formatSaving(-4.04)).toBe('4% more wood');
    expect(formatSaving(0.01)).toBe('no wood saved');
    expect(formatTheta(-12.34)).toBe('−12.3°');
    expect(formatTheta(5)).toBe('5.0°');
  });
});
