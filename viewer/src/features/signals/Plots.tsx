import type { Trace } from '@/lib/decode';
import type { Observable } from '@/lib/observable';
import type { Player } from '@/lib/player';
import type { Range } from '@/lib/time';
import type { SignalInfo } from '@/lib/types';
import { shown, type Angles } from '@/lib/units';
import { useSize } from '@/ui/useSize';
import { AXIS } from './chart';
import { Plot } from './Plot';

interface Props {
  /** The chosen signals, in the order of the list. */
  signals: SignalInfo[];
  a: Map<string, Trace>;
  b: Map<string, Trace> | null;
  lag: number;
  angles: Angles;
  player: Player;
  view: Observable<Range>;
  hover: Observable<number | null>;
  onRemove: (name: string) => void;
}

const HEAD = 30;
const LEAST = 84;

/** The plots under each other. They share the height there is, down to a size that can still be read. */
export function Plots({ signals, a, b, lag, angles, player, view, hover, onRemove }: Props) {
  const [ref, size] = useSize<HTMLDivElement>();
  const each = Math.floor((size.height - AXIS - 8) / Math.max(1, signals.length)) - HEAD;
  const height = Math.min(300, Math.max(LEAST, each));
  return (
    <div ref={ref} className="plots scroll">
      {signals.length === 0 && (
        <p className="empty">
          <strong>No signal chosen</strong>Tick one in the list of signals.
        </p>
      )}
      {signals.map((s, i) => {
        const last = i === signals.length - 1;
        return (
          <Plot key={s.name} name={s.name} meaning={s.meaning ?? ''} shown={shown(s.unit, angles)} a={a.get(s.name) ?? null}
            b={b?.get(s.name) ?? null} two={b !== null} lag={lag} width={size.width} height={height + (last ? AXIS : 0)} clock={last}
            player={player} view={view} hover={hover} onRemove={() => { onRemove(s.name); }} />
        );
      })}
    </div>
  );
}
