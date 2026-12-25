import { useEffect, useRef } from 'react';
import type { Observable } from '@/lib/observable';
import { SPEEDS, type Player } from '@/lib/player';
import type { Range } from '@/lib/time';
import type { RunEvent } from '@/lib/types';
import { num, seconds } from '@/lib/units';
import { Icon } from '@/ui/Icon';
import { useObserved } from '@/ui/useObserved';
import { useSize } from '@/ui/useSize';
import { Marks } from './Marks';

interface Props {
  player: Player;
  whole: Range;
  view: Observable<Range>;
  eventsA: RunEvent[];
  eventsB: RunEvent[];
  lag: number;
}

/** Play, step, and the whole run on one line. */
export function Timeline({ player, whole, view, eventsA, eventsB, lag }: Props) {
  const playing = useObserved(player.playing);
  const speed = useObserved(player.speed);
  const slider = useRef<HTMLInputElement>(null);
  const clock = useRef<HTMLSpanElement>(null);
  const window_ = useRef<HTMLDivElement>(null);
  const [track, size] = useSize<HTMLDivElement>();

  useEffect(
    () =>
      player.t.watch((t) => {
        if (slider.current) {
          slider.current.value = String(t);
          slider.current.setAttribute('aria-valuetext', seconds(t));
          slider.current.style.setProperty('--at', `${(100 * (t - whole.min)) / (whole.max - whole.min)}%`);
        }
        if (clock.current) clock.current.textContent = num(t, 2);
      }),
    [player, whole],
  );
  useEffect(
    () =>
      view.watch((v) => {
        const el = window_.current;
        if (!el) return;
        const length = whole.max - whole.min;
        el.style.left = `${(100 * (v.min - whole.min)) / length}%`;
        el.style.width = `${(100 * (v.max - v.min)) / length}%`;
        el.hidden = v.max - v.min > 0.999 * length;
      }),
    [view, whole],
  );

  const seek = (t: number) => { player.seek(t); };
  return (
    <section className="panel timeline" aria-label="Playback">
      <div className="transport">
        <button type="button" className="button icon" onClick={() => { player.stepBy(-1); }} aria-label="One step back" title="One step back (left arrow)">
          <Icon name="back" />
        </button>
        <button type="button" className="button icon main" onClick={() => { player.toggle(); }} aria-label={playing ? 'Pause' : 'Play'} title="Play or pause (space)">
          <Icon name={playing ? 'pause' : 'play'} />
        </button>
        <button type="button" className="button icon" onClick={() => { player.stepBy(1); }} aria-label="One step forward" title="One step forward (right arrow)">
          <Icon name="forward" />
        </button>
      </div>
      <p className="mono clock">
        <span ref={clock} />
        <span className="quiet"> / {seconds(whole.max)}</span>
      </p>
      <div ref={track} className="track">
        <div ref={window_} className="window" hidden />
        <input ref={slider} type="range" min={whole.min} max={whole.max} step="any" defaultValue={player.t.value} aria-label="Time"
          onChange={(e) => { seek(e.target.valueAsNumber); }} />
        <Marks run="A" events={eventsA} lag={0} whole={whole} width={size.width} onSeek={seek} />
        <Marks run="B" events={eventsB} lag={lag} whole={whole} width={size.width} onSeek={seek} />
      </div>
      <label className="speed">
        <span className="sr">Speed</span>
        <select className="select mono" value={speed} onChange={(e) => { player.speed.set(Number(e.target.value)); }}>
          {SPEEDS.map((s) => <option key={s} value={s}>{s}x</option>)}
        </select>
      </label>
    </section>
  );
}
