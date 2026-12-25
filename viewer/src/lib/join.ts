import type { Trace } from './decode';

type Value = number | null | undefined;
/** x, then one column per run. */
export type Table = [number[], ...Value[][]];

/**
 * Lay B over A on A's clock. Their samples do not fall on the same moments, so the times are merged and
 * nothing is invented in between: `undefined` means "this run has no sample here, go on with the line",
 * `null` means "the measurement is missing, leave a gap". That is how uPlot tells them apart.
 */
export function overlay(a: Trace | null, b: Trace | null, lag: number, factor: number): Table {
  const value = (v: number | undefined): Value => (v === undefined || Number.isNaN(v) ? null : v * factor);
  const x: number[] = [];
  const ya: Value[] = [];
  const yb: Value[] = [];
  const na = a?.t.length ?? 0;
  const nb = b?.t.length ?? 0;
  let i = 0;
  let j = 0;
  while (i < na || j < nb) {
    const ta = i < na ? (a?.t[i] ?? 0) : Infinity;
    const tb = j < nb ? (b?.t[j] ?? 0) + lag : Infinity;
    const t = Math.min(ta, tb);
    x.push(t);
    ya.push(ta === t ? value(a?.v[i++]) : undefined);
    yb.push(tb === t ? value(b?.v[j++]) : undefined);
  }
  return [x, ya, yb];
}
