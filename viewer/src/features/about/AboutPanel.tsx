import { unproven } from '@/lib/honest';
import { LEVEL_WORD } from '@/lib/marks';
import { when } from '@/lib/runs';
import type { RunAbout, RunEvent } from '@/lib/types';
import { seconds } from '@/lib/units';
import { RunCard } from './RunCard';

const text = (x: unknown): string => (typeof x === 'string' ? x : JSON.stringify(x));
const entries = (x: unknown): [string, unknown][] => (x && typeof x === 'object' && !Array.isArray(x) ? Object.entries(x) : []);

/** The facts worth a line of their own, when the file has them. */
const FACTS: [string, string][] = [
  ['note', 'Note'], ['firmware', 'Firmware'], ['link', 'Link'], ['twin_of', 'Repeats the run'],
  ['seed', 'Seed'], ['mujoco', 'MuJoCo'], ['digest', 'Digest of its numbers'],
];

export function Events({ events, onSeek }: { events: RunEvent[]; onSeek?: (t: number) => void }) {
  return (
    <ul className="events">
      {events.map((e, i) => (
        <li key={i} className={e.level}>
          {onSeek ? <button type="button" className="mono" onClick={() => { onSeek(e.t); }}>{seconds(e.t)}</button> : <span className="mono">{seconds(e.t)}</span>}
          <span className="level">{LEVEL_WORD[e.level]}</span>
          <span>{e.text}</span>
        </li>
      ))}
    </ul>
  );
}

const MOST = 500;

/** Everything the file says about itself. */
export function AboutPanel({ run, as, lag, onSeek }: { run: RunAbout; as: 'A' | 'B'; lag: number; onSeek: (t: number) => void }) {
  const open = unproven(run);
  const changed = entries(run.meta['changed']);
  const params = new Map(entries(run.meta['params']));
  return (
    <section className="about" aria-label={`About run ${as}`}>
      <RunCard run={run} as={as} />
      <dl>
        <dt>File</dt><dd className="mono">{run.file}</dd>
        <dt>Started</dt><dd>{when(text(run.meta['started'] ?? ''), new Date())}</dd>
        <dt>Length</dt><dd>{seconds(run.duration)}</dd>
        {FACTS.map(([key, word]) => run.meta[key] !== undefined && [<dt key={key}>{word}</dt>, <dd key={`${key}-`}>{text(run.meta[key])}</dd>])}
        {changed.length > 0 && <><dt>Changed for this run</dt><dd className="mono">{changed.map(([k, v]) => `${k} = ${text(v)}`).join(', ')}</dd></>}
      </dl>
      {open !== null && open.length > 0 && (
        <>
          <h3>Not measured yet</h3>
          <p className="quiet">The simulation uses these numbers, and nobody has checked them on the robot. Their sources are in <code>sim.toml</code>.</p>
          <ul className="numbers mono">
            {open.map((n) => <li key={n}><span>{n}</span><span>{params.has(n) ? text(params.get(n)) : ''}</span></li>)}
          </ul>
        </>
      )}
      <h3>Events</h3>
      {run.events.length === 0 ? <p className="quiet">None in this run.</p> : <Events events={run.events.slice(0, MOST)} onSeek={(t) => { onSeek(t + lag); }} />}
      {run.events.length > MOST && <p className="quiet">The first {MOST} of {run.events.length}.</p>}
    </section>
  );
}
