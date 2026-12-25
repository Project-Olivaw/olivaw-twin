import { describe, expect, it } from 'vitest';
import { isWorld, quatXyzw, reach, solidOf } from './geom';

describe('solidOf', () => {
  it('doubles the half-lengths of a box', () => {
    // the lower hull of POTRO: 188 x 70 x 38 mm
    expect(solidOf({ kind: 'box', size: [0.094, 0.035, 0.019] })).toEqual({ kind: 'box', x: 0.188, y: 0.07, z: 0.038 });
  });

  it('keeps the round ends of a capsule out of its length', () => {
    const s = solidOf({ kind: 'capsule', size: [0.004, 0.02, 0] });
    expect(s).toEqual({ kind: 'capsule', radius: 0.004, length: 0.04 });
    expect(s && reach(s)).toBeCloseTo(0.024);
  });

  it('knows the other shapes, and says when it does not', () => {
    expect(solidOf({ kind: 'cylinder', size: [0.004, 0.009, 0] })).toEqual({ kind: 'cylinder', radius: 0.004, length: 0.018 });
    expect(solidOf({ kind: 'sphere', size: [0.01, 0, 0] })).toEqual({ kind: 'ellipsoid', x: 0.01, y: 0.01, z: 0.01 });
    expect(solidOf({ kind: 'ellipsoid', size: [1, 2, 3] })).toEqual({ kind: 'ellipsoid', x: 1, y: 2, z: 3 });
    expect(solidOf({ kind: 'mesh', size: [1, 1, 1] })).toBeNull();
  });

  it('gives a plane without a size an end far away', () => {
    expect(solidOf({ kind: 'plane', size: [6, 3, 0.1] })).toEqual({ kind: 'plane', x: 12, y: 6 });
    expect(solidOf({ kind: 'plane', size: [0, 0, 0.1] })).toEqual({ kind: 'plane', x: 60, y: 60 });
  });
});

describe('quaternions and bodies', () => {
  it('moves w to the end', () => {
    expect(quatXyzw([1, 2, 3, 4])).toEqual([2, 3, 4, 1]);
    expect(quatXyzw([9, 9, 1, 2, 3, 4], 2)).toEqual([2, 3, 4, 1]);
  });

  it('body 0 is the world', () => {
    expect(isWorld({ body: 0 })).toBe(true);
    expect(isWorld({ body: 1 })).toBe(false);
  });
});
