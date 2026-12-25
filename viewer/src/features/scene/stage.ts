import {
  Box3, Color, DirectionalLight, Fog, Group, HemisphereLight, Mesh, PCFShadowMap, PerspectiveCamera, Scene as World, Sphere,
  Vector3, WebGLRenderer,
} from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { isWorld, solidOf } from '@/lib/geom';
import type { Scene } from '@/lib/types';
import type { Actor } from './actor';
import { place } from './actor';
import { floorMaterial } from './floor';
import { geometryOf } from './solids';

export interface Colors {
  ground: string;
  floor: string;
  line: string;
}

/** Where the free part of the canvas is, in its pixels: the panels cover the rest. */
export interface Free {
  x: number;
  y: number;
  width: number;
  height: number;
}

/** The camera, the light, the floor and up to two robots. It draws only when something has changed. */
export class Stage {
  private readonly renderer: WebGLRenderer;
  private readonly world = new World();
  private readonly camera = new PerspectiveCamera(32, 1, 0.01, 100);
  private readonly controls: OrbitControls;
  private readonly sun = new DirectionalLight(0xffffff, 1.9);
  private readonly floor = new Group();
  private readonly floorLook;
  private actors: Actor[] = [];
  private leader: Actor | null = null;
  /** The size of the robot decides the distance of the camera, so an insect and a rover both fill the view. */
  private radius = 0;
  private readonly at = new Vector3();
  private waiting = 0;

  constructor(canvas: HTMLCanvasElement, colors: Colors) {
    this.renderer = new WebGLRenderer({ canvas, antialias: true });
    this.renderer.shadowMap.enabled = true;
    this.renderer.shadowMap.type = PCFShadowMap;
    this.world.background = new Color(colors.ground);
    this.world.fog = new Fog(colors.ground, 1, 10);
    this.floorLook = floorMaterial(colors.floor, colors.line);
    this.sun.castShadow = true;
    this.sun.shadow.mapSize.set(2048, 2048);
    this.sun.shadow.radius = 4;
    this.world.add(new HemisphereLight(0xffffff, 0xd8dce2, 2.0), this.sun, this.sun.target, this.floor);
    this.camera.up.set(0, 0, 1);
    this.controls = new OrbitControls(this.camera, canvas);
    this.controls.maxPolarAngle = Math.PI * 0.495; // never from under the floor
    this.controls.addEventListener('change', this.invalidate);
  }

  /** `leader` is the robot the camera follows; its run also gives the floor. Call `follow` after posing. */
  setActors(actors: Actor[], leader: Actor | null): void {
    for (const old of this.actors) if (!actors.includes(old)) old.dispose();
    this.actors = actors;
    for (const a of actors) this.world.add(a.root);
    if (leader?.scene !== this.leader?.scene) this.setFloor(leader?.scene ?? null);
    const same = leader && this.leader && leader.scene.robot === this.leader.scene.robot;
    this.leader = leader;
    if (leader && !same) {
      this.radius = this.around(leader).radius || 0.2;
      this.home();
    }
    this.invalidate();
  }

  private around(actor: Actor): Sphere {
    return new Box3().setFromObject(actor.root).getBoundingSphere(new Sphere());
  }

  private setFloor(scene: Scene | null): void {
    for (const m of this.floor.children) if (m instanceof Mesh) m.geometry.dispose();
    this.floor.clear();
    for (const g of scene?.geoms ?? []) {
      const solid = isWorld(g) ? solidOf(g) : null;
      if (!solid) continue;
      const m = new Mesh(geometryOf(solid), this.floorLook);
      place(m, g);
      m.receiveShadow = true;
      this.floor.add(m);
    }
  }

  /** Look at the robot from the front and its right, a little from above. It walks along x. */
  home = (): void => {
    const r = this.radius;
    this.at.copy(this.leader?.followed?.position ?? this.at.set(0, 0, 0));
    // the body may be at the foot or at the top of the robot: look at the middle of all of it
    this.controls.target.copy(this.leader ? this.around(this.leader).center : this.at);
    // a tall, narrow view needs more distance to show the whole width
    const far = (r * 1.25) / Math.sin((this.camera.fov * Math.PI) / 360) / Math.min(1, this.shape);
    this.camera.position.copy(this.controls.target).add(new Vector3(0.62, -1, 0.42).normalize().multiplyScalar(far));
    this.controls.minDistance = r * 0.8;
    this.controls.maxDistance = r * 40;
    if (this.world.fog instanceof Fog) {
      this.world.fog.near = far * 1.6;
      this.world.fog.far = far * 6;
    }
    this.sun.shadow.camera.left = this.sun.shadow.camera.bottom = -2.2 * r;
    this.sun.shadow.camera.right = this.sun.shadow.camera.top = 2.2 * r;
    this.sun.shadow.camera.near = 0.1 * r;
    this.sun.shadow.camera.far = 12 * r;
    this.sun.shadow.camera.updateProjectionMatrix();
    this.controls.update();
    this.follow();
  };

  /** Width over height of the free part. */
  private shape = 1;

  /** Move the camera with the robot. Its small bobbing stays visible: only a real climb lifts the camera. */
  follow(): void {
    const p = this.leader?.followed?.position;
    if (p) {
      const slack = 0.25 * this.radius;
      const z = Math.min(Math.max(this.at.z, p.z - slack), p.z + slack);
      const by = new Vector3(p.x - this.at.x, p.y - this.at.y, z - this.at.z);
      this.at.add(by);
      this.controls.target.add(by);
      this.camera.position.add(by);
      this.sun.target.position.copy(this.at);
      this.sun.position.copy(this.at).add(new Vector3(1.6, -1.2, 4.2).multiplyScalar(this.radius));
    }
    this.invalidate();
  }

  resize(width: number, height: number, free: Free): void {
    if (width < 1 || height < 1) return;
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    this.renderer.setSize(width, height, false);
    // `fov` is for the free part: the whole canvas sees more, and the robot sits in the middle of what is free
    this.camera.aspect = free.width / free.height;
    this.shape = this.camera.aspect;
    this.camera.setViewOffset(free.width, free.height, -free.x, -free.y, width, height);
    this.invalidate();
  }

  readonly invalidate = (): void => {
    this.waiting ||= requestAnimationFrame(() => {
      this.waiting = 0;
      this.renderer.render(this.world, this.camera);
    });
  };

  dispose(): void {
    cancelAnimationFrame(this.waiting);
    this.setActors([], null);
    this.setFloor(null);
    this.floorLook.dispose();
    this.controls.dispose();
    this.renderer.dispose();
  }
}
