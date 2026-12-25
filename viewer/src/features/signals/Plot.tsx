import { useEffect, useRef } from 'react';
import type uPlot from 'uplot';
import type { Trace } from '@/lib/decode';
import { overlay } from '@/lib/join';
import type { Observable } from '@/lib/observable';
import type { Player } from '@/lib/player';
import { nearest, onB, type Range } from '@/lib/time';
import { decimalsFor, num, type Shown } from '@/lib/units';
import { Icon } from '@/ui/Icon';
import { makeChart } from './chart';
import { attachGestures } from './gestures';

export interface PlotProps {
  name: string;
  meaning: string;
  shown: Shown;
  a: Trace | null;
  b: Trace | null;
  /** Is there a second run at all? Then the values say which is whose, also when this signal is only in one. */
  two: boolean;
  lag: number;
  width: number;
  height: number;
  clock: boolean;
  player: Player;
  view: Observable<Range>;
  hover: Observable<number | null>;
  onRemove: () => void;
}

const biggest = (t: Trace | null): number => {
  let most = 0;
  for (const v of t?.v ?? []) if (Math.abs(v) > most) most = Math.abs(v);
  return most;
};

/** The value at a moment: the sample closest to it, never a made-up one between two. */
function valueAt(trace: Trace | null, t: number): number | null {
  if (!trace || trace.t.length === 0) return null;
  const length = (trace.t[trace.t.length - 1] ?? 0) - (trace.t[0] ?? 0);
  const i = nearest(trace.t, t, Math.max(0.05, (3 * length) / trace.t.length));
  return trace.v[i] ?? null;
}

/** One signal, of A and of B, with the time cursor that all plots and the 3D view share. */
export function Plot(p: PlotProps) {
  const { a, b, two, lag, width, height, clock, player, view, hover, shown } = p;
  const holder = useRef<HTMLDivElement>(null);
  const valueA = useRef<HTMLSpanElement>(null);
  const valueB = useRef<HTMLSpanElement>(null);
  const factor = shown.factor;

  useEffect(() => {
    const el = holder.current;
    if (!el || width < 40) return;
    const data = overlay(a, b, lag, factor) as uPlot.AlignedData;
    // B lies on A and is thinner: where the two are the same, A still shows on both sides
    const u = makeChart(el, width, height, [{ color: '--a', width: two ? 3 : 1.75 }, { color: '--b', width: 1.5 }], clock, data);
    const head = document.createElement('div');
    head.className = 'playhead';
    const ghost = document.createElement('div');
    ghost.className = 'hoverline';
    u.over.append(ghost, head);

    const decimals = decimalsFor(Math.max(biggest(a), biggest(b)) * factor);
    const write = () => {
      const t = hover.value ?? player.t.value;
      const show = (v: number | null) => (v === null ? 'none' : num(v * factor, decimals));
      if (valueA.current) valueA.current.textContent = show(valueAt(a, t));
      if (valueB.current) valueB.current.textContent = show(valueAt(b, onB(t, lag)));
    };
    const put = (line: HTMLElement, t: number | null) => {
      const { min, max } = view.value;
      line.hidden = t === null || t < min || t > max;
      if (t !== null) line.style.transform = `translateX(${(((t - min) / (max - min)) * u.over.clientWidth).toFixed(2)}px)`;
    };
    const redraw = () => {
      put(head, player.t.value);
      put(ghost, hover.value);
      write();
    };
    const leave = [
      view.watch((v) => {
        u.setScale('x', v);
        redraw();
      }),
      player.t.on(redraw),
      hover.on(redraw),
      attachGestures(u.over, { view, whole: () => player.whole, hover, onSeek: (t) => { player.seek(t); } }),
    ];
    redraw();
    return () => {
      for (const f of leave) f();
      u.destroy();
    };
  }, [a, b, two, lag, factor, width, height, clock, player, view, hover]);

  return (
    <section className="plot" aria-label={`${p.name} in ${shown.label}`}>
      <header>
        <h3 className="mono">{p.name}</h3>
        <span className="unit">{shown.label}</span>
        <span className="meaning" title={p.meaning}>{p.meaning}</span>
        <span className="values mono">
          <span><i className="key" />{two && <b>A</b>}<span ref={valueA} /></span>
          {two && <span><i className="key b" /><b>B</b><span ref={valueB} /></span>}
        </span>
        <button type="button" className="bare" onClick={p.onRemove} aria-label={`Remove the plot of ${p.name}`}>
          <Icon name="close" size={14} />
        </button>
      </header>
      <div ref={holder} className="chart" style={{ height }} />
    </section>
  );
}
