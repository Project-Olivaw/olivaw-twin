import { sourceWord, statements, whyNoPoses } from '@/lib/honest';
import { titleOf } from '@/lib/runs';
import type { RunAbout } from '@/lib/types';

const scenarioName = (run: RunAbout): string => {
  const s = run.meta['scenario'];
  return s && typeof s === 'object' && 'name' in s ? String(s.name) : '';
};

/** Which run this is and how far to believe it. Always on screen while its picture is. */
export function RunCard({ run, as }: { run: RunAbout; as: 'A' | 'B' }) {
  return (
    <div className="card">
      <p className="who">
        <i className={as === 'A' ? 'key' : 'key b'} /> <strong>{as}</strong> {run.robot}, {titleOf({ file: run.file, scenario: scenarioName(run) })}{' '}
        <span className={`chip from-${run.source}`}>{sourceWord(run.source)}</span>
      </p>
      {typeof run.meta['note'] === 'string' && <p className="careful">{run.meta['note']}</p>}
      {run.poses === 0 && <p className="careful">Not in 3D. {whyNoPoses(run)}</p>}
      {statements(run).map((s) => <p key={s.text} className={s.careful ? 'careful' : 'quiet'}>{s.text}</p>)}
    </div>
  );
}
