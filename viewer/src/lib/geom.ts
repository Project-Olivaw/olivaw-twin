import type { Geom } from './types';

// MuJoCo's shapes to plain ones. MuJoCo gives half-lengths, and round shapes stand along their own z.

export type Solid =
  | { kind: 'box'; x: number; y: number; z: number }
  | { kind: 'cylinder'; radius: number; length: number }
  /** `length` is the straight part: the round ends come on top of it. */
  | { kind: 'capsule'; radius: number; length: number }
  | { kind: 'ellipsoid'; x: number; y: number; z: number }
  | { kind: 'plane'; x: number; y: number };

/** A plane with size 0 has no end. This is far enough to look like it, in metres. */
const ENDLESS = 60;

export function solidOf(g: Pick<Geom, 'kind' | 'size'>): Solid | null {
  const [a = 0, b = 0, c = 0] = g.size;
  switch (g.kind) {
    case 'box':
      return { kind: 'box', x: 2 * a, y: 2 * b, z: 2 * c };
    case 'cylinder':
      return { kind: 'cylinder', radius: a, length: 2 * b };
    case 'capsule':
      return { kind: 'capsule', radius: a, length: 2 * b };
    case 'sphere':
      return { kind: 'ellipsoid', x: a, y: a, z: a };
    case 'ellipsoid':
      return { kind: 'ellipsoid', x: a, y: b, z: c };
    case 'plane':
      return { kind: 'plane', x: 2 * a || ENDLESS, y: 2 * b || ENDLESS };
    default:
      return null;
  }
}

/** MuJoCo writes w first, three.js last. */
export function quatXyzw(q: ArrayLike<number>, at = 0): [number, number, number, number] {
  return [q[at + 1] ?? 0, q[at + 2] ?? 0, q[at + 3] ?? 0, q[at] ?? 1];
}

/** The world does not move: it is the floor and what stands on it, not the robot. */
export const isWorld = (g: Pick<Geom, 'body'>): boolean => g.body === 0;

/** How far the farthest point of a shape is from its own centre. */
export function reach(s: Solid): number {
  switch (s.kind) {
    case 'box':
      return Math.hypot(s.x, s.y, s.z) / 2;
    case 'cylinder':
      return Math.hypot(s.radius, s.length / 2);
    case 'capsule':
      return s.radius + s.length / 2;
    case 'ellipsoid':
      return Math.max(s.x, s.y, s.z);
    case 'plane':
      return Math.hypot(s.x, s.y) / 2;
  }
}
