import { useEffect } from 'react';
import type { Observable } from '@/lib/observable';
import type { Player } from '@/lib/player';
import { keepInView, zoom, type Range } from '@/lib/time';
import { num } from '@/lib/units';
import { Icon } from '@/ui/Icon';
import { useObserved } from '@/ui/useObserved';

/** What part of the run the plots show, and the same zoom as the wheel for a keyboard or a finger. */
export function Zoom({ view, whole, player }: { view: Observable<Range>; whole: Range; player: Player }) {
  const v = useObserved(view);
  // while it plays zoomed in, the plots follow the time cursor
  useEffect(() => player.t.on((t) => { if (player.playing.value) view.set(keepInView(view.value, whole, t)); }), [player, view, whole]);
  const by = (factor: number) => {
    const t = player.t.value;
    const about = t >= v.min && t <= v.max ? t : (v.min + v.max) / 2;
    view.set(zoom(v, whole, about, factor));
  };
  const all = v.max - v.min > 0.999 * (whole.max - whole.min);
  return (
    <div className="zoom">
      <span className="mono quiet">{num(v.min, 2)} to {num(v.max, 2)} s</span>
      <button type="button" className="button icon" aria-label="Zoom out" disabled={all} onClick={() => { by(2); }}><Icon name="minus" size={16} /></button>
      <button type="button" className="button icon" aria-label="Zoom in" onClick={() => { by(0.5); }}><Icon name="plus" size={16} /></button>
      <button type="button" className="button" disabled={all} onClick={() => { view.set(whole); }}>All</button>
    </div>
  );
}
