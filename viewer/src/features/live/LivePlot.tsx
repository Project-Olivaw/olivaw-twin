import { useEffect, useRef } from 'react';
import type uPlot from 'uplot';
import { WINDOW, type LiveRun } from '@/lib/live';
import type { Ring } from '@/lib/ring';
import { decimalsFor, num, shown, type Angles } from '@/lib/units';
import { makeChart } from '@/features/signals/chart';
import { useFrame } from '@/ui/useFrame';

interface Props {
  run: LiveRun;
  name: string;
  unit: string;
  ring: Ring;
  angles: Angles;
  width: number;
  height: number;
  clock: boolean;
}

/** The values as they are drawn. In the usual case this is the memory of the ring itself, without a copy. */
function column(v: Float32Array, factor: number, holes: boolean): Float32Array | (number | null)[] {
  if (holes) return Array.from(v, (x) => (Number.isNaN(x) ? null : x * factor));
  return factor === 1 ? v : v.map((x) => x * factor);
}

/** One signal of the last 30 seconds. Draws once per picture at most, and only when something arrived. */
export function LivePlot({ run, name, unit, ring, angles, width, height, clock }: Props) {
  const holder = useRef<HTMLDivElement>(null);
  const value = useRef<HTMLSpanElement>(null);
  const plot = useRef<uPlot | null>(null);
  const drawn = useRef(NaN);
  const { factor, label } = shown(unit, angles);

  useEffect(() => {
    const el = holder.current;
    if (!el || width < 40) return;
    const u = makeChart(el, width, height, [{ color: '--a', width: 1.75 }], clock, [[], []]);
    plot.current = u;
    drawn.current = NaN;
    return () => {
      plot.current = null;
      u.destroy();
    };
  }, [name, factor, width, height, clock]);

  useFrame(() => {
    const u = plot.current;
    if (!u || drawn.current === run.t) return;
    drawn.current = run.t;
    const { t, v } = ring.since(run.t - WINDOW);
    u.batch(() => {
      u.setData([t, column(v, factor, ring.hasHoles)] as unknown as uPlot.AlignedData, false);
      u.setScale('x', { min: run.t - WINDOW, max: run.t });
    });
    const last = ring.last();
    if (value.current) value.current.textContent = Number.isNaN(last) ? 'none' : num(last * factor, decimalsFor(Math.max(1, Math.abs(last * factor))));
  });

  return (
    <section className="plot" aria-label={`${name} in ${label}, live`}>
      <header>
        <h3 className="mono">{name}</h3>
        <span className="unit">{label}</span>
        <span className="meaning" />
        <span className="values mono"><span><span ref={value} /></span></span>
      </header>
      <div ref={holder} className="chart live-chart" style={{ height }} />
    </section>
  );
}
