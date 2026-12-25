// The two binary answers of the server. Everything is little-endian, as every computer this runs on.

/** One signal: times in seconds and values, both as sent. A missing measurement is NaN. */
export interface Trace {
  t: Float32Array;
  v: Float32Array;
}

/** For each name: the count as int32, its times, its values. */
export function decodeSignals(buf: ArrayBuffer, names: readonly string[]): Map<string, Trace> {
  const out = new Map<string, Trace>();
  const view = new DataView(buf);
  let at = 0;
  for (const name of names) {
    if (at + 4 > buf.byteLength) throw new Error(`the answer ends before ${name}`);
    const n = view.getInt32(at, true);
    at += 4;
    if (n < 0 || at + 8 * n > buf.byteLength) throw new Error(`the answer ends inside ${name}`);
    out.set(name, { t: new Float32Array(buf, at, n), v: new Float32Array(buf, at + 4 * n, n) });
    at += 8 * n;
  }
  if (at !== buf.byteLength) throw new Error('the answer is longer than the signals asked for');
  return out;
}

export const PER_BODY = 7;

/** Rows of: time, then x y z and a quaternion (w first) for every body. */
export interface Poses {
  n: number;
  bodies: number;
  stride: number;
  data: Float32Array;
}

export function decodePoses(buf: ArrayBuffer, bodies: number): Poses {
  const stride = 1 + PER_BODY * bodies;
  const data = new Float32Array(buf);
  if (data.length % stride !== 0) throw new Error(`the poses are not for ${bodies} bodies`);
  return { n: data.length / stride, bodies, stride, data };
}
