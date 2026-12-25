import { describe, expect, it } from 'vitest';
import css from './tokens.css?raw';

const hex = (name: string): string => {
  const found = new RegExp(`--${name}: (#[0-9a-f]{6});`).exec(css)?.[1];
  if (!found) throw new Error(`no colour --${name}`);
  return found;
};

/** WCAG 2 contrast. */
function contrast(x: string, y: string): number {
  const light = (h: string) => {
    const [r = 0, g = 0, b = 0] = [1, 3, 5].map((i) => {
      const c = parseInt(h.slice(i, i + 2), 16) / 255;
      return c <= 0.04045 ? c / 12.92 : ((c + 0.055) / 1.055) ** 2.4;
    });
    return 0.2126 * r + 0.7152 * g + 0.0722 * b;
  };
  const [a, b] = [light(hex(x)), light(hex(y))].sort((p, q) => q - p) as [number, number];
  return (a + 0.05) / (b + 0.05);
}

describe('colours', () => {
  it.each([
    ['ink', 'ground'], ['ink-2', 'ground'], ['ink-3', 'ground'], ['ink-3', 'panel-2'], ['a-ink', 'a-soft'], ['b-ink', 'b-soft'],
    ['ink', 'a'], ['panel', 'b'], ['good', 'panel'], ['warn', 'panel'], ['warn', 'warn-soft'], ['bad', 'panel'], ['bad', 'bad-soft'],
    ['panel', 'ink'], ['ink-2', 'warn-soft'],
  ])('words in %s on %s can be read (4.5:1)', (text, ground) => {
    expect(contrast(text, ground)).toBeGreaterThanOrEqual(4.5);
  });

  it.each(['a', 'b'])('a line in %s can be seen on white (3:1)', (line) => {
    expect(contrast(line, 'panel')).toBeGreaterThanOrEqual(3);
  });
});
