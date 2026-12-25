import { useState } from 'react';
import { Events } from '@/features/about/AboutPanel';
import { AXIS } from '@/features/signals/chart';
import { Picker } from '@/features/signals/Picker';
import { toDraw } from '@/lib/signals';
import type { Angles } from '@/lib/units';
import { useFrame } from '@/ui/useFrame';
import { useSize } from '@/ui/useSize';
import { LivePlot } from './LivePlot';
import { Status } from './Status';
import { useLive } from './useLive';

const HEAD = 30;
const LEAST = 100;

/** What the recorder hears, as it hears it. */
export function LivePage({ angles }: { angles: Angles }) {
  const run = useLive();
  // the numbers go to the plots by themselves; React draws again only for a new signal, an event or a new state
  const [, setVersion] = useState(run.version);
  useFrame(() => { setVersion(run.version); });

  const [chosen, setChosen] = useState<string[] | null>(null);
  const signals = [...run.signals.values()];
  const names = toDraw(chosen, signals.map((s) => s.name));
  const drawn = signals.filter((s) => names.includes(s.name));
  const toggle = (name: string) => { setChosen(names.includes(name) ? names.filter((n) => n !== name) : [...names, name]); };
  const [ref, size] = useSize<HTMLDivElement>();
  const height = Math.min(260, Math.max(LEAST, Math.floor((size.height - AXIS - 8) / Math.max(1, drawn.length)) - HEAD));

  return (
    <>
      <div className="left">
        <Status run={run} />
        {signals.length > 0 && (
          <section className="panel signal-list" aria-label="Signals that arrive">
            <div className="panel-head"><h2>Signals</h2></div>
            <Picker signals={signals} chosen={names} angles={angles} onToggle={toggle} />
          </section>
        )}
      </div>
      <section className="panel live-plots" aria-label="The last 30 seconds">
        <div ref={ref} className="plots scroll">
          {signals.length === 0 ? <Nobody down={run.link === 'closed'} /> : drawn.map((s, i) => {
            const last = i === drawn.length - 1;
            return (
              <LivePlot key={`${run.path} ${s.name}`} run={run} name={s.name} unit={s.unit} ring={s.ring} angles={angles} width={size.width}
                height={height + (last ? AXIS : 0)} clock={last} />
            );
          })}
          {signals.length > 0 && drawn.length === 0 && <p className="empty"><strong>No signal chosen</strong>Tick one in the list of signals.</p>}
        </div>
      </section>
      <section className="panel log" aria-label="Events">
        <div className="panel-head"><h2>Events</h2><span className="quiet">newest first</span></div>
        <div className="scroll">
          {run.events.length === 0 ? <p className="quiet">None yet.</p> : <Events events={run.events} />}
        </div>
      </section>
    </>
  );
}

function Nobody({ down }: { down: boolean }) {
  return (
    <div className="empty">
      <strong>{down ? 'The recorder does not answer' : 'Nobody is sending'}</strong>
      <p>Start the recorder in a terminal, in olivaw-twin/core, then switch the robot on:</p>
      <p><code>uv run twin record</code> with a cable</p>
      <p><code>uv run twin record --udp</code> over Wi-Fi</p>
      <p className="quiet">It prints the address of its own page. A page opened by <code>twin view</code> shows files and hears no robot.</p>
    </div>
  );
}
