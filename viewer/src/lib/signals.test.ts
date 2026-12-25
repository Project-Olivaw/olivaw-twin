import { describe, expect, it } from 'vitest';
import { both, byGroup, firstChoice, groupOf, toDraw } from './signals';

const info = (name: string) => ({ name, unit: 'm', n: 1, min: 0, max: 1 });

describe('signals', () => {
  it('groups by what is before the dot, in the order of the file', () => {
    expect(groupOf('imu.ax')).toBe('imu');
    expect(byGroup(['imu.ax', 'cmd.duty', 'imu.ay'].map(info)).map(([g, s]) => [g, s.length])).toEqual([['imu', 2], ['cmd', 1]]);
  });

  it('adds what only B has', () => {
    expect(both([info('a.x')], [info('a.x'), info('b.y')]).map((s) => s.name)).toEqual(['a.x', 'b.y']);
  });

  it('keeps what was ticked from run to run, unless the next run has nothing of it', () => {
    expect(toDraw(null, ['imu.ax'])).toEqual(['imu.ax']);
    expect(toDraw(['imu.ax', 'wheel.w_left'], ['imu.ax', 'crank.speed'])).toEqual(['imu.ax', 'wheel.w_left']);
    expect(toDraw(['wheel.w_left'], ['cmd.duty', 'crank.speed'])).toEqual(['cmd.duty', 'crank.speed']);
    expect(toDraw([], ['cmd.duty'])).toEqual([]);
  });

  it('starts with one signal of each kind that the run has', () => {
    expect(firstChoice(['est.pitch', 'imu.ax', 'battery.v'])).toEqual(['est.pitch', 'battery.v']);
    expect(firstChoice(['cmd.duty', 'truth.x', 'est.x', 'truth.pitch', 'battery.a'])).toEqual(['cmd.duty', 'truth.x', 'truth.pitch', 'battery.a']);
    expect(firstChoice(['oven.t'])).toEqual(['oven.t']);
  });
});
