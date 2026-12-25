import { describe, expect, it } from 'vitest';
import { LiveRun, SILENT_MS } from './live';
import type { LiveMessage } from './types';

const start: LiveMessage = { kind: 'start', robot: 'potro', path: 'a.mcap' };
const imu = (t: number, ax: number | null): LiveMessage => ({ kind: 'sample', g: 'imu', t, v: { ax }, u: { ax: 'm/s2' } });

function open(): LiveRun {
  const r = new LiveRun(8);
  r.setLink('open');
  return r;
}

describe('LiveRun', () => {
  it('says what is going on', () => {
    const r = new LiveRun(8);
    expect(r.state(0)).toBe('connecting');
    r.setLink('open');
    expect(r.state(0)).toBe('nobody yet');
    r.take([start], 0);
    expect(r.state(0)).toBe('nobody yet');
    r.take([imu(0, 1)], 1000);
    expect(r.state(1100)).toBe('receiving');
    expect(r.state(1001 + SILENT_MS)).toBe('silent');
    expect(r.quiet(3000)).toBe(2);
    r.setLink('closed');
    expect(r.state(1100)).toBe('no server');
  });

  it('keeps samples with their unit, and a missing one as a gap', () => {
    const r = open();
    r.take([start, imu(0, 1), imu(0.01, null), imu(0.02, 3)], 0);
    const s = r.signals.get('imu.ax');
    expect(s?.unit).toBe('m/s2');
    expect([...(s?.ring.all().v ?? [])]).toEqual([1, NaN, 3]);
    expect(r.t).toBe(0.02);
    expect(r.latest('imu.ax')).toBe(3);
    expect(r.latest('imu.ay')).toBeNull();
  });

  it('goes on when the browser comes back to the same run, and starts again with another', () => {
    const r = open();
    r.take([start, imu(0, 1), start], 0);
    expect(r.signals.size).toBe(1);
    r.take([{ ...start, path: 'b.mcap' }], 0);
    expect(r.signals.size).toBe(0);
    expect(r.state(0)).toBe('nobody yet');
  });

  it('puts the newest event first and does not keep them for ever', () => {
    const r = open();
    r.take(Array.from({ length: 400 }, (_, i) => ({ kind: 'event', t: i, level: 'info', text: `${i}` }) as const), 0);
    expect(r.events[0]?.text).toBe('399');
    expect(r.events.length).toBe(300);
  });

  it('counts samples a second, and not the numbers about the link', () => {
    const r = open();
    r.rate(1);
    for (let i = 0; i < 500; i++) r.take([imu(i / 500, 0)], 1 + 2 * i);
    r.take([{ kind: 'sample', g: 'link', t: 1, v: { rtt: 0.01, lost: 2 }, u: { rtt: 's', lost: '1' } }], 5000);
    expect(r.rate(1001)).toBeCloseTo(500);
    expect(r.latest('link.lost')).toBe(2);
    expect(r.state(5000)).toBe('silent');
  });

  it('changes its version only when the page has something new to lay out', () => {
    const r = open();
    r.take([start, imu(0, 1)], 0);
    const v = r.version;
    r.take([imu(0.1, 1), imu(0.2, 1)], 0);
    expect(r.version).toBe(v);
    r.take([{ kind: 'event', t: 1, level: 'warn', text: 'low battery' }], 0);
    expect(r.version).toBe(v + 1);
  });
});
