import { describe, expect, it } from 'vitest';
import { Player } from './player';

function player(): Player {
  const p = new Player();
  p.setSpan({ min: 0, max: 2 }, 0.02);
  return p;
}

describe('Player', () => {
  it('follows real time at any rate of pictures, times the speed', () => {
    const p = player();
    p.speed.set(0.5);
    p.toggle();
    for (const now of [100, 116, 250, 300]) p.tick(now);
    expect(p.t.value).toBeCloseTo(0.1);
  });

  it('stops at the end, and starts again from the beginning', () => {
    const p = player();
    p.seek(1.99);
    p.toggle();
    p.tick(0);
    p.tick(100);
    expect(p.t.value).toBe(2);
    expect(p.playing.value).toBe(false);
    p.toggle();
    expect(p.t.value).toBe(0);
    expect(p.playing.value).toBe(true);
  });

  it('does not jump after the tab was hidden', () => {
    const p = player();
    p.toggle();
    p.tick(0);
    p.tick(60_000);
    expect(p.t.value).toBe(0);
    p.tick(60_016);
    expect(p.t.value).toBeCloseTo(0.016);
  });

  it('steps, stops the playback, and stays inside the run', () => {
    const p = player();
    p.toggle();
    p.stepBy(3);
    expect(p.playing.value).toBe(false);
    expect(p.t.value).toBeCloseTo(0.06);
    p.stepBy(-10);
    expect(p.t.value).toBe(0);
    p.seek(1.5);
    p.setSpan({ min: 0, max: 1 }, 0.02);
    expect(p.t.value).toBe(1);
  });

  it('tells who listens only when something changed', () => {
    const p = player();
    let n = 0;
    const leave = p.t.watch(() => n++);
    p.seek(1);
    p.seek(1);
    leave();
    p.seek(0);
    expect(n).toBe(2);
  });
});
