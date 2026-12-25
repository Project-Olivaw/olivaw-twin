import { BoxGeometry, CapsuleGeometry, CylinderGeometry, PlaneGeometry, SphereGeometry, type BufferGeometry } from 'three';
import type { Solid } from '@/lib/geom';

/** A shape for three.js, whose round shapes stand along y, turned to stand along z as in MuJoCo. */
export function geometryOf(s: Solid): BufferGeometry {
  switch (s.kind) {
    case 'box':
      return new BoxGeometry(s.x, s.y, s.z);
    case 'cylinder':
      return new CylinderGeometry(s.radius, s.radius, s.length, 32).rotateX(Math.PI / 2);
    case 'capsule':
      return new CapsuleGeometry(s.radius, s.length, 6, 20).rotateX(Math.PI / 2);
    case 'ellipsoid':
      return new SphereGeometry(1, 32, 20).rotateX(Math.PI / 2).scale(s.x, s.y, s.z);
    case 'plane':
      return new PlaneGeometry(s.x, s.y);
  }
}
