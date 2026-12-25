import { describe, expect, it } from 'vitest';
import { decodePoses } from './decode';
import { covers, poseAt, stepOf } from './poses';

const h = Math.SQRT1_2;
// one body: it moves 1 m along x and turns 90 degrees about z in half a second
const poses = decodePoses(new Float32Array([0, 0, 0, 0, 1, 0, 0, 0, 0.5, 1, 0, 0, -h, 0, 0, -h]).buffer, 1);
const at = (t: number) => {
  const out = new Float32Array(7);
  poseAt(poses, t, out);
  return [...out];
};

describe('poseAt', () => {
  it('gives the rows themselves', () => {
    expect(at(0)).toEqual([0, 0, 0, 1, 0, 0, 0]);
    expect(at(0.5)[0]).toBe(1);
  });

  it('is half way at half time, and takes the short way round', () => {
    const p = at(0.25);
    expect(p[0]).toBeCloseTo(0.5);
    expect(p[3]).toBeCloseTo(Math.cos(Math.PI / 8));
    expect(p[6]).toBeCloseTo(Math.sin(Math.PI / 8));
    expect(Math.hypot(...p.slice(3))).toBeCloseTo(1);
  });

  it('holds the ends', () => {
    expect(at(-3)).toEqual(at(0));
    expect(at(9)).toEqual(at(0.5));
    expect(covers(poses, 0.4)).toBe(true);
    expect(covers(poses, 0.7)).toBe(false);
  });
});

describe('stepOf', () => {
  it('is the time between rows', () => {
    expect(stepOf(poses)).toBeCloseTo(0.5);
    expect(stepOf(null)).toBe(0.02);
  });
});
