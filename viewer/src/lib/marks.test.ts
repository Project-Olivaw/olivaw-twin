import { describe, expect, it } from 'vitest';
import { marksOf } from './marks';
import type { Level } from './types';

const e = (t: number, level: Level = 'info') => ({ t, level, text: `at ${t}` });

describe('marksOf', () => {
  it('joins what is too close to be told apart, and keeps the worst level', () => {
    const m = marksOf([e(1), e(1.1, 'fault'), e(1.2, 'warn'), e(3)], 0.5);
    expect(m.map((x) => [x.t, x.level, x.events.length])).toEqual([[1, 'fault', 3], [3, 'info', 1]]);
  });

  it('sorts, because a late message may be written late', () => {
    expect(marksOf([e(3), e(1)], 0.1).map((x) => x.t)).toEqual([1, 3]);
  });

  it('a constant chatter does not become one endless mark', () => {
    expect(marksOf(Array.from({ length: 100 }, (_, i) => e(i / 10)), 1).length).toBe(10);
  });
});
