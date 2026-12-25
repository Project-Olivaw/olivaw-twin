// Time: finding moments, moving between the clocks of two runs, and the part of a run on screen.

export interface Range {
  min: number;
  max: number;
}

export const clamp = (x: number, lo: number, hi: number): number => Math.min(hi, Math.max(lo, x));

/** Index of the last time that is not after `x`, -1 if they all are. `at` gives the time of an index. */
export function lastBefore(n: number, at: (i: number) => number, x: number): number {
  let lo = 0;
  let hi = n;
  while (lo < hi) {
    const mid = (lo + hi) >> 1;
    if (at(mid) <= x) lo = mid + 1;
    else hi = mid;
  }
  return lo - 1;
}

/** Index of the sample closest to `x`, or -1 when the run has nothing within `reach` seconds of it. */
export function nearest(t: ArrayLike<number>, x: number, reach = Infinity): number {
  const i = lastBefore(t.length, (k) => t[k] ?? NaN, x);
  const before = Math.abs(x - (t[i] ?? -Infinity));
  const after = Math.abs((t[i + 1] ?? Infinity) - x);
  if (Math.min(before, after) > reach) return -1;
  return after < before ? i + 1 : i;
}

/** B is moved by `lag` to lie over A. What A calls `t` was this moment on B's own clock. */
export const onB = (t: number, lag: number): number => t - lag;

/** The time both runs cover, on A's clock. It starts before 0 when B started earlier. */
export function span(durationA: number, durationB: number | null, lag: number): Range {
  if (durationB === null) return { min: 0, max: Math.max(durationA, 1e-3) };
  return { min: Math.min(0, lag), max: Math.max(durationA, durationB + lag, 1e-3) };
}

/** Zoom about a moment that stays where it is on screen. `factor` below 1 shows less time. */
export function zoom(view: Range, whole: Range, about: number, factor: number, least = 0.02): Range {
  const size = clamp((view.max - view.min) * factor, Math.min(least, whole.max - whole.min), whole.max - whole.min);
  const share = (about - view.min) / (view.max - view.min);
  return slide({ min: about - share * size, max: about + (1 - share) * size }, whole);
}

/** Move the view without leaving the run. */
export function pan(view: Range, whole: Range, by: number): Range {
  return slide({ min: view.min + by, max: view.max + by }, whole);
}

function slide(view: Range, whole: Range): Range {
  const size = Math.min(view.max - view.min, whole.max - whole.min);
  const min = clamp(view.min, whole.min, whole.max - size);
  return { min, max: min + size };
}

/** While it plays zoomed in, the view turns the page when the cursor leaves it. */
export function keepInView(view: Range, whole: Range, t: number): Range {
  if (t >= view.min && t <= view.max) return view;
  const size = view.max - view.min;
  return slide({ min: t - 0.05 * size, max: t + 0.95 * size }, whole);
}
