import { describe, expect, it } from 'vitest';
import { keepInView, lastBefore, nearest, onB, pan, span, zoom } from './time';

const t = [0, 1, 2, 3];
const whole = { min: 0, max: 10 };

describe('finding a moment', () => {
  it('finds the last sample before', () => {
    const at = (i: number) => t[i] ?? NaN;
    expect(lastBefore(4, at, -0.1)).toBe(-1);
    expect(lastBefore(4, at, 1)).toBe(1);
    expect(lastBefore(4, at, 99)).toBe(3);
    expect(lastBefore(0, at, 1)).toBe(-1);
  });

  it('finds the closest, and nothing when it is too far', () => {
    expect(nearest(t, 1.4)).toBe(1);
    expect(nearest(t, 1.6)).toBe(2);
    expect(nearest(t, -5)).toBe(0);
    expect(nearest(t, 5, 0.5)).toBe(-1);
    expect(nearest([], 1)).toBe(-1);
  });
});

describe('two clocks', () => {
  it('B started 2 s after A: its start is A at 2 s', () => {
    expect(onB(2, 2)).toBe(0);
    expect(span(8, 8, 2)).toEqual({ min: 0, max: 10 });
  });

  it('B started before A: the time line begins before zero', () => {
    expect(span(8, 8, -1.5)).toEqual({ min: -1.5, max: 8 });
    expect(span(8, null, 0)).toEqual({ min: 0, max: 8 });
  });
});

describe('the part on screen', () => {
  it('zooms about a moment that stays put', () => {
    const v = zoom({ min: 2, max: 6 }, whole, 3, 0.5);
    expect(v).toEqual({ min: 2.5, max: 4.5 });
    expect((3 - v.min) / (v.max - v.min)).toBeCloseTo(0.25);
  });

  it('never shows more than the run, nor less than a few samples', () => {
    expect(zoom({ min: 2, max: 6 }, whole, 3, 100)).toEqual(whole);
    const v = zoom(whole, whole, 5, 1e-9);
    expect(v.max - v.min).toBeCloseTo(0.02);
  });

  it('pans to the edge and stops there, with the same size', () => {
    expect(pan({ min: 2, max: 6 }, whole, 50)).toEqual({ min: 6, max: 10 });
    expect(pan({ min: 2, max: 6 }, whole, -50)).toEqual({ min: 0, max: 4 });
  });

  it('turns the page when the cursor leaves', () => {
    const v = { min: 2, max: 4 };
    expect(keepInView(v, whole, 3)).toBe(v);
    expect(keepInView(v, whole, 4.1).min).toBeCloseTo(4);
    expect(keepInView(v, whole, 10)).toEqual({ min: 8, max: 10 });
  });
});
