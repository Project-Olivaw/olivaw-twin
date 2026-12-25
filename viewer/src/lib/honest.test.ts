import { describe, expect, it } from 'vitest';
import { sourceWord, statements, unproven } from './honest';

const run = (over: object) => ({ source: 'sim', meta: {}, end: { ended: 'ok' }, complete: true, ...over });
const texts = (over: object) => statements(run(over)).map((s) => s.text).join(' ');

describe('statements', () => {
  it('counts what a simulation is not sure about', () => {
    const meta = { params: { a: 1, b: 2, c: 3 }, unproven: ['a', 'b'] };
    expect(texts({ meta })).toBe('2 of 3 numbers behind it are not measured.');
    expect(unproven(run({ meta }))).toEqual(['a', 'b']);
  });

  it('does not take silence for proof', () => {
    expect(texts({})).toContain('does not say');
    expect(unproven(run({}))).toBeNull();
    expect(texts({ meta: { unproven: [] } })).toContain('All the numbers');
  });

  it('a real run is not called simulated, and says what was lost', () => {
    const s = texts({ source: 'real', end: { ended: 'ok', lost: '3' } });
    expect(s).toBe('Recorded from the robot. 3 frames lost on the way.');
  });

  it('says when a run was cut or the robot fell', () => {
    expect(texts({ source: 'real', complete: false, end: {} })).toContain('Cut:');
    expect(texts({ end: { ended: 'fell' } })).toContain('fell over');
  });

  it('shows a source it does not know as it is', () => {
    expect(sourceWord('moon')).toBe('moon');
    expect(sourceWord(null)).toBe('Unknown');
  });
});
