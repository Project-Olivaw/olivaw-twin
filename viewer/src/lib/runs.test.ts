import { describe, expect, it } from 'vitest';
import { ofRobot, robotsOf, titleOf, when } from './runs';

const run = (file: string, robot: string | null = 'potro', scenario = '') => ({
  file, robot, scenario, bytes: 1, source: 'sim', started: null, note: '',
});

describe('runs', () => {
  it('filters by robot', () => {
    const runs = [run('a'), run('b', 'estel'), run('c', null)];
    expect(robotsOf(runs)).toEqual(['estel', 'potro', 'unknown']);
    expect(ofRobot(runs, 'potro').map((r) => r.file)).toEqual(['a']);
    expect(ofRobot(runs, '').length).toBe(3);
  });

  it('calls a run by its scenario, else by what its file says', () => {
    expect(titleOf(run('potro/20261224-234408-sim-start-stop.mcap', 'potro', 'start-stop'))).toBe('start stop');
    expect(titleOf(run('potro/20261224-234408-real-kitchen-floor.mcap'))).toBe('kitchen floor');
    expect(titleOf(run('potro/20261224-234408-real.mcap'))).toBe('real');
    expect(titleOf(run('old.mcap'))).toBe('old');
  });

  it('says when, and does not invent a date', () => {
    const now = new Date('2026-12-24T20:00:00');
    expect(when(new Date('2026-12-24T14:03:07').toISOString(), now)).toBe('Today 14:03:07');
    expect(when(new Date('2026-12-01T14:03:07').toISOString(), now)).toBe('1 Dec, 14:03:07');
    expect(when(new Date('2025-12-01T14:03:07').toISOString(), now)).toBe('1 Dec 2025, 14:03:07');
    expect(when(null, now)).toBe('no date');
    expect(when('soon', now)).toBe('no date');
  });
});
