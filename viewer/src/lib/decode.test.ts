import { describe, expect, it } from 'vitest';
import { decodePoses, decodeSignals } from './decode';

/** The same layout as `pack` in server.py. */
function pack(...signals: [number[], number[]][]): ArrayBuffer {
  const bytes = signals.reduce((n, [t]) => n + 4 + 8 * t.length, 0);
  const view = new DataView(new ArrayBuffer(bytes));
  let at = 0;
  for (const [t, v] of signals) {
    view.setInt32(at, t.length, true);
    at += 4;
    for (const x of [...t, ...v]) {
      view.setFloat32(at, x, true);
      at += 4;
    }
  }
  return view.buffer;
}

describe('signals', () => {
  it('reads signals of different lengths, and keeps what is missing as NaN', () => {
    const got = decodeSignals(pack([[0, 0.5, 1], [1, NaN, 3]], [[], []], [[2], [-4]]), ['imu.ax', 'cmd.vx', 'battery.v']);
    expect([...(got.get('imu.ax')?.t ?? [])]).toEqual([0, 0.5, 1]);
    expect([...(got.get('imu.ax')?.v ?? [])]).toEqual([1, NaN, 3]);
    expect(got.get('cmd.vx')?.t.length).toBe(0);
    expect(got.get('battery.v')?.v[0]).toBe(-4);
  });

  it('refuses an answer that does not fit the question', () => {
    const buf = pack([[0, 1], [5, 6]]);
    expect(() => decodeSignals(buf.slice(0, 12), ['a.b'])).toThrow('inside a.b');
    expect(() => decodeSignals(buf, ['a.b', 'a.c'])).toThrow('before a.c');
    expect(() => decodeSignals(buf, [])).toThrow('longer');
  });
});

describe('poses', () => {
  it('counts the rows from the number of bodies', () => {
    const p = decodePoses(new Float32Array(2 * 15).buffer, 2);
    expect(p).toMatchObject({ n: 2, stride: 15, bodies: 2 });
    expect(decodePoses(new ArrayBuffer(0), 3).n).toBe(0);
  });

  it('refuses poses of another robot', () => {
    expect(() => decodePoses(new Float32Array(15).buffer, 3)).toThrow('3 bodies');
  });
});
