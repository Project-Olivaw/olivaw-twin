import { BufferAttribute, BufferGeometry } from 'three';
import { toCreasedNormals } from 'three/addons/utils/BufferGeometryUtils.js';
import type { MeshPart, MeshSet } from '@/lib/types';

/** Edges sharper than this stay sharp; the rest of a printed part is shaded round. */
const CREASE = 0.6;

const made = new WeakMap<MeshSet, Map<string, { part: MeshPart; geometry: BufferGeometry }[]>>();

/** The real parts of a robot by body name. Made once, however many runs show them. */
export function partsByBody(set: MeshSet): Map<string, { part: MeshPart; geometry: BufferGeometry }[]> {
  const before = made.get(set);
  if (before) return before;
  const out = new Map<string, { part: MeshPart; geometry: BufferGeometry }[]>();
  for (const part of set.parts) {
    const g = new BufferGeometry();
    g.setAttribute('position', new BufferAttribute(new Float32Array(part.v), 3));
    g.setIndex(part.f);
    const list = out.get(part.body) ?? [];
    list.push({ part, geometry: toCreasedNormals(g, CREASE) });
    out.set(part.body, list);
  }
  made.set(set, out);
  return out;
}
