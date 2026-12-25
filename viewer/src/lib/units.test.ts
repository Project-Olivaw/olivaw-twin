import { describe, expect, it } from 'vitest';
import { decimalsFor, decimalsOfStep, isAngle, num, shown } from './units';

describe('shown', () => {
  it('keeps the units of the file unless degrees are asked for', () => {
    expect(shown('rad', 'rad')).toEqual({ label: 'rad', factor: 1 });
    expect(shown('rad/s', 'deg').label).toBe('°/s');
    expect(shown('rad', 'deg').factor * Math.PI).toBeCloseTo(180);
  });

  it('only touches angles', () => {
    expect(shown('m/s2', 'deg')).toEqual({ label: 'm/s²', factor: 1 });
    expect(shown('degC', 'deg').factor).toBe(1);
    expect(shown('radish', 'deg').factor).toBe(1);
    expect(isAngle('rad/s')).toBe(true);
    expect(isAngle('m')).toBe(false);
  });

  it('always says something, also for a number without a unit', () => {
    expect(shown('1', 'rad').label).toBe('no unit');
    expect(shown('', 'rad').label).toBe('unit not given');
  });
});

describe('num', () => {
  it('keeps the figures that matter', () => {
    expect(decimalsFor(0.02)).toBe(5);
    expect(decimalsFor(9.81)).toBe(3);
    expect(decimalsFor(1234)).toBe(0);
    expect(decimalsFor(0)).toBe(2);
  });

  it('labels an axis with no more decimals than its marks need', () => {
    expect([20, 0.5, 0.25, 0.001, 2e-7].map(decimalsOfStep)).toEqual([0, 1, 2, 3, 7]);
  });

  it('says when there is no number', () => {
    expect(num(null, 2)).toBe('none');
    expect(num(NaN, 2)).toBe('none');
    expect(num(0, 2)).toBe('0.00');
    expect(num(-0.001, 2)).toBe('0.00');
    expect(num(-1.5, 1)).toBe('\u22121.5');
  });
});
