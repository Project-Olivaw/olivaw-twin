import uPlot from 'uplot';
import 'uplot/dist/uPlot.min.css';
import { decimalsOfStep, num } from '@/lib/units';
import { cssColor } from '@/ui/css';

/** Room for the numbers on the left. The same in every plot, so that a moment is at the same place in all. */
export const GUTTER = 56;
export const AXIS = 22;

export interface Line {
  color: `--${string}`;
  width: number;
}

/**
 * A plot as all of ours look: one scale of values that fits what is on screen, hairline grid, time below
 * only when `clock` is set. Who owns it sets the time range. Hovering and dragging are not here.
 */
export function makeChart(el: HTMLElement, width: number, height: number, lines: Line[], clock: boolean, data: uPlot.AlignedData): uPlot {
  const grid = { stroke: cssColor('--line'), width: 1 };
  const axis = { stroke: cssColor('--ink-3'), font: `11px ${cssColor('--mono')}`, ticks: { show: false }, grid };
  return new uPlot(
    {
      width,
      height,
      padding: [8, 16, clock ? 0 : 8, 0],
      legend: { show: false },
      cursor: { show: false },
      scales: {
        x: { time: false, auto: false },
        y: {
          range: (_u, lo: number | null, hi: number | null) => {
            if (lo === null || hi === null) return [0, 1];
            // a signal that does not move is a flat line, not a rounding error under a magnifying glass:
            // 0.1 mm, 0.1 mrad and 0.1 ms are below anything these robots can measure
            const least = Math.max(1e-4, 1e-4 * Math.max(Math.abs(lo), Math.abs(hi)));
            const pad = hi - lo < least ? Math.max(least, Math.abs(hi) * 0.1) : (hi - lo) * 0.08;
            return [lo - pad, hi + pad];
          },
        },
      },
      axes: [
        {
          ...axis, size: clock ? AXIS : 0, gap: 4, space: 70,
          values: (_u, at, _i, _space, step) => at.map((t) => (clock ? `${num(t, decimalsOfStep(step))} s` : '')),
        },
        { ...axis, size: GUTTER, gap: 6, space: 20, values: (_u, at, _i, _space, step) => at.map((v) => num(v, decimalsOfStep(step))) },
      ],
      series: [{}, ...lines.map((l) => ({ stroke: cssColor(l.color), width: l.width, points: { size: 5 } }))],
    },
    data,
    el,
  );
}
