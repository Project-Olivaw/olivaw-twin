import { useCallback, useEffect, useMemo, useState } from 'react';
import { AboutPanel } from '@/features/about/AboutPanel';
import { RunCard } from '@/features/about/RunCard';
import { ComparePanel } from '@/features/compare/ComparePanel';
import { RunList } from '@/features/runlist/RunList';
import { SceneView } from '@/features/scene/SceneView';
import { Picker } from '@/features/signals/Picker';
import { Plots } from '@/features/signals/Plots';
import { Zoom } from '@/features/signals/Zoom';
import { Timeline } from '@/features/timeline/Timeline';
import { getComparison, getRuns } from '@/lib/api';
import { Observable } from '@/lib/observable';
import { stepOf } from '@/lib/poses';
import { both, toDraw } from '@/lib/signals';
import { span, type Range } from '@/lib/time';
import type { RunAbout } from '@/lib/types';
import type { Angles } from '@/lib/units';
import { Icon } from '@/ui/Icon';
import { goTo } from './useRoute';
import { useAsync } from './useAsync';
import { usePlayer } from './usePlayer';
import { useRun, useTraces } from './useRun';

type Tab = 'signals' | 'compare' | 'about';

export function RunsPage({ a: picked, b: fileB, angles }: { a: string | null; b: string | null; angles: Angles }) {
  const [asked, setAsked] = useState(0);
  const listing = useAsync(`runs ${asked}`, getRuns);
  const [runs, setRuns] = useState(listing.value);
  if (listing.value && listing.value !== runs) setRuns(listing.value); // the old list stays while a new one is on its way
  const reload = useCallback(() => { setAsked((n) => n + 1); }, []);
  useEffect(() => {
    window.addEventListener('focus', reload);
    return () => { window.removeEventListener('focus', reload); };
  }, [reload]);

  // without a choice, the newest run: that is what somebody who has just recorded one wants to see
  const fileA = picked ?? runs?.[0]?.file ?? null;
  const a = useRun(fileA);
  const b = useRun(fileB);
  const comparison = useAsync(fileA && fileB ? `${fileA}\n${fileB}` : null, () => getComparison(fileA ?? '', fileB ?? ''));
  const lag = comparison.value?.lag ?? 0;

  const [chosen, setChosen] = useState<string[] | null>(null);
  const signals = useMemo(() => both(a.about?.signals ?? [], b.about?.signals ?? []), [a.about, b.about]);
  const names = useMemo(() => toDraw(chosen, signals.map((s) => s.name)), [chosen, signals]);
  const drawn = useMemo(() => signals.filter((s) => names.includes(s.name)), [signals, names]);
  const tracesA = useTraces(a.about, names);
  const tracesB = useTraces(b.about, names);
  const toggle = (name: string) => { setChosen(names.includes(name) ? names.filter((n) => n !== name) : [...names, name]); };

  const player = usePlayer();
  const [hover] = useState(() => new Observable<number | null>(null));
  const [view] = useState(() => new Observable<Range>({ min: 0, max: 1 }));
  const durationA = a.about?.duration ?? 0;
  const durationB = fileB ? (b.about?.duration ?? null) : null;
  const whole = useMemo(() => span(durationA, durationB, lag), [durationA, durationB, lag]);
  const step = stepOf(a.cast?.poses ?? b.cast?.poses ?? null);
  useEffect(() => {
    player.setSpan(whole, step);
    view.set(whole);
  }, [player, view, whole, step]);

  const [tab, setTab] = useState<Tab>('signals');
  const shownTab = tab === 'compare' && !fileB ? 'signals' : tab;
  const [listed, setListed] = useState(true);
  const [home, setHome] = useState<(() => void) | null>(null);
  const ready = useCallback((f: () => void) => { setHome(() => f); }, []);
  const pick = (na: string | null, nb: string | null) => { goTo({ page: 'runs', a: na, b: nb }); };
  const error = a.error ?? b.error ?? tracesA.error ?? tracesB.error;

  return (
    <>
      <SceneView a={a.cast} b={b.cast} lag={lag} player={player} onReady={ready} />
      <div className={listed ? 'left' : 'left folded'}>
        {!listed && (
          <button type="button" className="button" onClick={() => { setListed(true); }}><Icon name="list" size={16} /> Runs and signals</button>
        )}
        {listed && (
          <RunList runs={runs} error={listing.error} a={fileA} b={fileB} onPick={pick} onReload={reload} onHide={() => { setListed(false); }} />
        )}
        {listed && signals.length > 0 && (
          <section className="panel signal-list" aria-label="Signals of the run">
            <div className="panel-head"><h2>Signals</h2></div>
            <Picker chosen={names} angles={angles} onToggle={toggle} signals={signals.map((s) => ({ ...s, remark: remark(a.about, b.about, s.name) }))} />
          </section>
        )}
      </div>
      <div className="scene-slot">
        <div className="panel cards">
          {a.about && <RunCard run={a.about} as="A" />}
          {b.about && <RunCard run={b.about} as="B" />}
          {!a.about && !error && <p className="quiet">{runs?.length === 0 ? 'There is no run to show yet.' : 'Opening'}</p>}
          {error && <p className="notice bad" role="alert">{error}</p>}
        </div>
        {a.about?.poses === 0 && !b.cast && (
          <div className="no-poses">
            <strong>No 3D for this run</strong>
            <p>Lay a simulated run over it, with B in the list, to see the robot move.</p>
          </div>
        )}
        {(a.cast ?? b.cast) && (
          <div className="scene-foot">
            <span className="quiet">Floor squares: 10 cm</span>
            {home && <button type="button" className="button" onClick={home}>Reset view</button>}
          </div>
        )}
      </div>
      <section className="panel right" aria-label="Details">
        <div className="panel-head">
          <div className="choice" role="group" aria-label="Show">
            {([['signals', 'Signals'], ['compare', 'Comparison'], ['about', 'About']] as const).map(([id, word]) => (
              <button key={id} type="button" aria-pressed={shownTab === id} disabled={id === 'compare' && !fileB}
                title={id === 'compare' && !fileB ? 'Lay a run B over A first' : undefined} onClick={() => { setTab(id); }}>{word}</button>
            ))}
          </div>
          {shownTab === 'signals' && <Zoom view={view} whole={whole} player={player} />}
        </div>
        {shownTab === 'signals' && (
          <Plots signals={drawn} a={tracesA.traces} b={fileB ? tracesB.traces : null} lag={lag} angles={angles} player={player} view={view}
            hover={hover} onRemove={toggle} />
        )}
        {shownTab === 'compare' && <ComparePanel comparison={comparison.value} error={comparison.error} angles={angles} />}
        {shownTab === 'about' && (
          <div className="scroll">
            {a.about && <AboutPanel run={a.about} as="A" lag={0} onSeek={(t) => { player.seek(t); }} />}
            {b.about && <AboutPanel run={b.about} as="B" lag={lag} onSeek={(t) => { player.seek(t); }} />}
          </div>
        )}
      </section>
      <Timeline player={player} whole={whole} view={view} eventsA={a.about?.events ?? []} eventsB={b.about?.events ?? []} lag={lag} />
    </>
  );
}

/** With two runs, a signal that only one of them has cannot be compared: say so in the list. */
function remark(a: RunAbout | null, b: RunAbout | null, name: string): string {
  if (!a || !b) return '';
  if (!b.signals.some((s) => s.name === name)) return 'only A';
  return a.signals.some((s) => s.name === name) ? '' : 'only B';
}
