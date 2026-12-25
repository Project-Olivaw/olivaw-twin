import {
  Color, Group, Mesh, MeshBasicMaterial, MeshLambertMaterial, MeshStandardMaterial, SRGBColorSpace,
  type BufferGeometry, type Material,
} from 'three';
import { isWorld, quatXyzw, solidOf } from '@/lib/geom';
import { PER_BODY } from '@/lib/decode';
import type { Geom, MeshSet, Scene } from '@/lib/types';
import { partsByBody } from './meshes';
import { geometryOf } from './solids';

export type Look = { kind: 'solid' } | { kind: 'ghost'; color: string };

/** One robot of one run: a group per body, moved by the poses. */
export class Actor {
  readonly root = new Group();
  private readonly bodies: Group[];
  private readonly own: { dispose(): void }[] = [];

  constructor(readonly scene: Scene, mesh: MeshSet | null, private readonly look: Look) {
    this.bodies = scene.bodies.map(() => new Group());
    this.root.add(...this.bodies);
    const real = mesh ? partsByBody(mesh) : null;
    scene.bodies.forEach((name, i) => {
      for (const { part, geometry } of real?.get(name) ?? []) {
        this.add(i, geometry, new Color(part.color)).rotation.y = scene.mesh_turn?.[name] ?? 0;
      }
    });
    for (const g of scene.geoms) {
      // a body with real parts does not need the simple shapes; one without keeps them, so nothing vanishes
      if (isWorld(g) || real?.has(scene.bodies[g.body] ?? '')) continue;
      const solid = solidOf(g);
      if (!solid) continue;
      const geometry = geometryOf(solid);
      this.own.push(geometry);
      place(this.add(g.body, geometry, new Color().setRGB(g.rgba[0] ?? 0.5, g.rgba[1] ?? 0.5, g.rgba[2] ?? 0.5, SRGBColorSpace)), g);
    }
  }

  private add(body: number, geometry: BufferGeometry, color: Color): Group {
    const holder = new Group();
    if (this.look.kind === 'solid') {
      const m = new Mesh(geometry, this.keep(new MeshStandardMaterial({ color, roughness: 0.62, metalness: 0 })));
      m.castShadow = true;
      m.receiveShadow = true;
      holder.add(m);
    } else {
      // Only the front of the ghost is drawn: first its depth, then its colour. Without this every hidden
      // part shines through and the ghost is a stain. The solid robot is already there, so it shows through.
      // It is pushed back by a hair, so that where both robots are at the same place the solid one is seen.
      const behind = { polygonOffset: true, polygonOffsetFactor: 2, polygonOffsetUnits: 8 };
      const depth = new Mesh(geometry, this.keep(new MeshBasicMaterial({ colorWrite: false, ...behind })));
      depth.renderOrder = 1;
      const tint = new Mesh(geometry, this.keep(new MeshLambertMaterial({
        color: this.look.color, transparent: true, opacity: 0.46, depthWrite: false, ...behind,
      })));
      tint.renderOrder = 2;
      holder.add(depth, tint);
    }
    this.bodies[body]?.add(holder);
    return holder;
  }

  private keep<M extends Material>(m: M): M {
    this.own.push(m);
    return m;
  }

  /** `poses` as `poseAt` writes them. */
  pose(poses: Float32Array): void {
    this.bodies.forEach((b, i) => {
      const at = i * PER_BODY;
      b.position.set(poses[at] ?? 0, poses[at + 1] ?? 0, poses[at + 2] ?? 0);
      b.quaternion.set(...quatXyzw(poses, at + 3));
    });
  }

  get followed(): Group | undefined {
    return this.bodies[this.scene.follow];
  }

  dispose(): void {
    this.root.removeFromParent();
    for (const x of this.own) x.dispose();
  }
}

/** Put a shape where the scene says, in the frame of its body. */
export function place(o: Group | Mesh, g: Pick<Geom, 'pos' | 'quat'>): void {
  o.position.set(g.pos[0] ?? 0, g.pos[1] ?? 0, g.pos[2] ?? 0);
  o.quaternion.set(...quatXyzw(g.quat));
}
