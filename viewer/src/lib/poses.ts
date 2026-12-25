import { PER_BODY, type Poses } from './decode';
import { clamp, lastBefore } from './time';

/** Is this moment inside the poses? Outside, the first or the last one is held. */
export function covers(p: Poses, t: number, slack = 0.05): boolean {
  return p.n > 0 && t >= (p.data[0] ?? 0) - slack && t <= (p.data[(p.n - 1) * p.stride] ?? 0) + slack;
}

/**
 * Where every body is at `t`: 7 numbers each, written into `out`. Between two rows it goes straight from
 * one to the other, so that slow motion is smooth. Only for the picture: no number on screen comes from here.
 */
export function poseAt(p: Poses, t: number, out: Float32Array): void {
  if (p.n === 0) return;
  const time = (i: number) => p.data[i * p.stride] ?? 0;
  const i = clamp(lastBefore(p.n, time, t), 0, p.n - 1);
  const j = Math.min(i + 1, p.n - 1);
  const gap = time(j) - time(i);
  const k = gap > 0 ? clamp((t - time(i)) / gap, 0, 1) : 0;
  for (let b = 0; b < p.bodies; b++) {
    const from = i * p.stride + 1 + b * PER_BODY;
    const to = j * p.stride + 1 + b * PER_BODY;
    const o = b * PER_BODY;
    const get = (at: number, c: number) => p.data[at + c] ?? 0;
    for (let c = 0; c < 3; c++) out[o + c] = get(from, c) * (1 - k) + get(to, c) * k;
    // q and -q are the same rotation: take the near one, then normalise
    let dot = 0;
    for (let c = 3; c < 7; c++) dot += get(from, c) * get(to, c);
    const sign = dot < 0 ? -1 : 1;
    let norm = 0;
    for (let c = 3; c < 7; c++) {
      const q = get(from, c) * (1 - k) + sign * get(to, c) * k;
      out[o + c] = q;
      norm += q * q;
    }
    norm = Math.sqrt(norm) || 1;
    for (let c = 3; c < 7; c++) out[o + c] = (out[o + c] ?? 0) / norm;
  }
}

/** The usual time between two poses, for one step of the arrow keys. */
export function stepOf(p: Poses | null): number {
  if (!p || p.n < 2) return 0.02;
  return ((p.data[(p.n - 1) * p.stride] ?? 0) - (p.data[0] ?? 0)) / (p.n - 1);
}
