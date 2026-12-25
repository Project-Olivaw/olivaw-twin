import { describe, expect, it } from 'vitest';
import { solidOf } from '@/lib/geom';
import { geometryOf } from './solids';

function size(kind: string, half: number[]): number[] {
  const s = solidOf({ kind, size: half });
  if (!s) throw new Error(kind);
  const g = geometryOf(s);
  g.computeBoundingBox();
  const box = g.boundingBox;
  return box ? [box.max.x - box.min.x, box.max.y - box.min.y, box.max.z - box.min.z] : [];
}

describe('geometryOf', () => {
  it('round shapes stand along z, and a capsule is longer by its two round ends', () => {
    size('cylinder', [0.02, 0.1, 0]).forEach((x, i) => { expect(x).toBeCloseTo([0.04, 0.04, 0.2][i] ?? 0, 3); });
    size('capsule', [0.02, 0.1, 0]).forEach((x, i) => { expect(x).toBeCloseTo([0.04, 0.04, 0.24][i] ?? 0, 3); });
  });

  it('boxes and ellipsoids keep their axes', () => {
    size('box', [0.1, 0.2, 0.3]).forEach((x, i) => { expect(x).toBeCloseTo([0.2, 0.4, 0.6][i] ?? 0, 5); });
    size('ellipsoid', [0.1, 0.2, 0.3]).forEach((x, i) => { expect(x).toBeCloseTo([0.2, 0.4, 0.6][i] ?? 0, 2); });
  });
});
