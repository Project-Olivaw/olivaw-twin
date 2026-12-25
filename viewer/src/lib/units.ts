// Units on screen. The files are always SI and radians; degrees are only a way to show them, and say so.

export type Angles = 'rad' | 'deg';

export interface Shown {
  /** What to write next to the number. */
  label: string;
  /** What to multiply the stored number by. */
  factor: number;
}

const NICE: Record<string, string> = {
  '1': 'no unit',
  '': 'unit not given',
  'm/s2': 'm/s²',
  degC: '°C',
};

export function shown(unit: string, angles: Angles): Shown {
  if (angles === 'deg' && /^rad\b/.test(unit)) {
    return { label: unit.replace(/^rad/, '°').replace('s2', 's²'), factor: 180 / Math.PI };
  }
  return { label: NICE[unit] ?? unit, factor: 1 };
}

export const isAngle = (unit: string): boolean => /^rad\b/.test(unit);

/** Decimals that keep about four figures of a signal of this size, so a number does not jump while it plays. */
export function decimalsFor(size: number): number {
  if (!(size > 0) || !Number.isFinite(size)) return 2;
  return Math.min(6, Math.max(0, 3 - Math.floor(Math.log10(size))));
}

/** Decimals for the labels of an axis whose marks are `step` apart: 0.25 needs two, 0.5 one, 20 none. */
export function decimalsOfStep(step: number): number {
  for (let d = 0; d < 9; d++) {
    const whole = step * 10 ** d;
    if (whole > 0.5 && Math.abs(whole - Math.round(whole)) < 1e-6 * whole) return d;
  }
  return 9;
}

/** A number for a table or a label. Nothing to show is said in words, never as 0. */
export function num(x: number | null | undefined, decimals: number): string {
  if (x === null || x === undefined || !Number.isFinite(x)) return 'none';
  const s = x.toFixed(decimals);
  // a true minus sign has the width of a digit; and there is no minus zero
  return Number(s) === 0 ? s.replace('-', '') : s.replace('-', '\u2212');
}

export const seconds = (t: number, decimals = 2): string => `${num(t, decimals)} s`;
