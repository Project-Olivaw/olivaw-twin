import { describe, expect, it } from 'vitest';
import { Ring } from './ring';

const fill = (r: Ring, n: number) => {
  for (let i = 0; i < n; i++) r.push(i, 10 * i);
};

describe('Ring', () => {
  it('is empty at first', () => {
    const r = new Ring(4);
    expect(r.length).toBe(0);
    expect(r.all().t.length).toBe(0);
    expect(r.last()).toBeNaN();
  });

  it('keeps what fits, oldest first, wherever it is in the memory', () => {
    for (let n = 1; n <= 13; n++) {
      const r = new Ring(4);
      fill(r, n);
      const expected = Array.from({ length: n }, (_, i) => i).slice(-4);
      expect([...r.all().t]).toEqual(expected);
      expect([...r.all().v]).toEqual(expected.map((i) => 10 * i));
      expect(r.last()).toBe(10 * (n - 1));
    }
  });

  it('knows when a missing value has left the memory', () => {
    const r = new Ring(3);
    r.push(0, NaN);
    expect(r.hasHoles).toBe(true);
    fill(r, 2);
    expect(r.hasHoles).toBe(true);
    fill(r, 1);
    expect(r.hasHoles).toBe(false);
  });

  it('gives one window', () => {
    const r = new Ring(8);
    fill(r, 20);
    expect([...r.since(17.5).t]).toEqual([18, 19]);
    expect([...r.since(17).v]).toEqual([170, 180, 190]);
    expect(r.since(99).t.length).toBe(0);
    expect(r.since(-1).t.length).toBe(8);
  });
});
