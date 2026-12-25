import { LEVEL_WORD, marksOf } from '@/lib/marks';
import type { Range } from '@/lib/time';
import type { RunEvent } from '@/lib/types';
import { seconds } from '@/lib/units';

interface Props {
  run: 'A' | 'B';
  events: RunEvent[];
  lag: number;
  whole: Range;
  /** Width of the time line in pixels: closer than a finger's width, events share one mark. */
  width: number;
  onSeek: (t: number) => void;
}

/** What happened during a run, as marks on the time line. The shape says the level, not only the colour. */
export function Marks({ run, events, lag, whole, width, onSeek }: Props) {
  if (events.length === 0 || width < 1) return null;
  const length = whole.max - whole.min;
  return (
    <ul className="marks" aria-label={`Events of run ${run}`}>
      {marksOf(events, (18 / width) * length).map((m) => {
        const t = m.t + lag;
        const more = m.events.length > 6 ? `\nand ${m.events.length - 6} more` : '';
        const text = m.events.slice(0, 6).map((e) => `${seconds(e.t)}  ${LEVEL_WORD[e.level]}: ${e.text}`).join('\n') + more;
        return (
          <li key={m.t} style={{ left: `${(100 * (t - whole.min)) / length}%` }}>
            <button type="button" className={`mark ${m.level}`} title={text} aria-label={`Run ${run}, ${text}`} onClick={() => { onSeek(t); }}>
              <svg width="12" height="12" viewBox="0 0 12 12" aria-hidden="true">
                {m.level === 'info' && <circle cx="6" cy="6" r="3.5" />}
                {m.level === 'warn' && <path d="M6 1l5.2 9.5H.8z" />}
                {m.level === 'fault' && <path d="M6 0l6 6-6 6-6-6z" />}
              </svg>
            </button>
          </li>
        );
      })}
    </ul>
  );
}
