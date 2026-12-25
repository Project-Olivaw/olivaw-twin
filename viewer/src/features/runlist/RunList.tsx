import { useEffect, useRef, useState } from 'react';
import { sourceWord } from '@/lib/honest';
import { ofRobot, robotsOf, titleOf, when } from '@/lib/runs';
import type { RunHead } from '@/lib/types';
import { Icon } from '@/ui/Icon';

interface Props {
  runs: RunHead[] | null;
  error: string | null;
  a: string | null;
  b: string | null;
  onPick: (a: string | null, b: string | null) => void;
  onReload: () => void;
  onHide: () => void;
}

/** The runs on this computer, newest first. A press picks A; the B button lays another one over it. */
export function RunList({ runs, error, a, b, onPick, onReload, onHide }: Props) {
  const [robot, setRobot] = useState('');
  const list = useRef<HTMLUListElement>(null);
  useEffect(() => {
    list.current?.querySelector('.is-a')?.scrollIntoView({ block: 'nearest' });
  }, [a, runs]);
  const now = new Date();
  const robots = robotsOf(runs ?? []);
  return (
    <section className="panel runs" aria-label="Runs">
      <div className="panel-head">
        <h2>Runs</h2>
        <span className="row">
          <label>
            <span className="sr">Robot</span>
            <select className="select" value={robot} onChange={(e) => { setRobot(e.target.value); }}>
              <option value="">Every robot</option>
              {robots.map((r) => <option key={r}>{r}</option>)}
            </select>
          </label>
          <button type="button" className="button icon" onClick={onReload} aria-label="Look for new runs" title="Look for new runs">
            <Icon name="reload" size={16} />
          </button>
          <button type="button" className="button icon hide" onClick={onHide} aria-label="Hide the lists of runs and signals" title="Hide the lists">
            <Icon name="left" size={16} />
          </button>
        </span>
      </div>
      {error && <p className="notice bad" role="alert">{error}</p>}
      {runs?.length === 0 && (
        <p className="empty">
          <strong>No runs yet</strong>Make one in a terminal, in olivaw-twin/core:<code>uv run twin sim potro</code>
        </p>
      )}
      <ul ref={list} className="scroll">
        {ofRobot(runs ?? [], robot).map((r) => {
          const title = `${r.robot ?? 'unknown'}, ${titleOf(r)}`;
          const isA = r.file === a;
          const isB = r.file === b;
          return (
            <li key={r.file} className={isA ? 'is-a' : isB ? 'is-b' : ''}>
              <button type="button" className="run" aria-pressed={isA} title={r.file} onClick={() => { onPick(r.file, isB ? null : b); }}>
                <span className="name">{title}</span>
                <span className="quiet">{when(r.started, now)}</span>
                <span className="line"><span className={`chip from-${r.source ?? 'nowhere'}`}>{sourceWord(r.source)}</span> <span className="note" title={r.note}>{r.note}</span></span>
              </button>
              {isA ? (
                <span className="slot a">A</span>
              ) : (
                <button type="button" className="slot b" aria-pressed={isB} aria-label={isB ? `Take ${title} away` : `Lay ${title} over run A`}
                  title={isB ? 'Take it away' : 'Lay it over run A'} disabled={!a} onClick={() => { onPick(a, isB ? null : r.file); }}>B</button>
              )}
            </li>
          );
        })}
      </ul>
    </section>
  );
}
