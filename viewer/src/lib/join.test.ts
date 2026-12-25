import { describe, expect, it } from 'vitest';
import { overlay } from './join';

const trace = (t: number[], v: number[]) => ({ t: new Float32Array(t), v: new Float32Array(v) });

describe('overlay', () => {
  it('merges two clocks, moving B by the lag', () => {
    const [x, a, b] = overlay(trace([0, 1, 2], [1, 2, 3]), trace([0, 1], [7, 8]), 0.5, 1);
    expect(x).toEqual([0, 0.5, 1, 1.5, 2]);
    expect(a).toEqual([1, undefined, 2, undefined, 3]);
    expect(b).toEqual([undefined, 7, undefined, 8, undefined]);
  });

  it('keeps samples of the same moment in one row', () => {
    const [x, a, b] = overlay(trace([0, 1], [1, 2]), trace([0, 1], [3, 4]), 0, 2);
    expect([x, a, b]).toEqual([[0, 1], [2, 4], [6, 8]]);
  });

  it('a missing measurement is a gap, a missing run is nothing', () => {
    expect(overlay(trace([0, 1], [NaN, 2]), null, 0, 1)).toEqual([[0, 1], [null, 2], [undefined, undefined]]);
    expect(overlay(null, trace([0], [1]), -1, 1)).toEqual([[-1], [undefined], [1]]);
  });
});
