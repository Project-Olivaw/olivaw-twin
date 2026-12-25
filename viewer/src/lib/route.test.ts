import { describe, expect, it } from 'vitest';
import { parseRoute, writeRoute } from './route';

describe('route', () => {
  it('goes there and back', () => {
    for (const r of [
      { page: 'live' },
      { page: 'runs', a: null, b: null },
      { page: 'runs', a: 'potro/2026 & co?.mcap', b: 'potro/b.mcap' },
    ] as const) {
      expect(parseRoute(writeRoute(r))).toEqual(r);
    }
  });

  it('an unknown address is the list of runs', () => {
    expect(parseRoute('')).toEqual({ page: 'runs', a: null, b: null });
    expect(parseRoute('#nonsense')).toEqual({ page: 'runs', a: null, b: null });
  });
});
