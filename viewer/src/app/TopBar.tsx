import type { Route } from '@/lib/route';
import type { Angles } from '@/lib/units';

interface Props {
  page: Route['page'];
  angles: Angles;
  onAngles: (a: Angles) => void;
}

const ANGLES: [Angles, string][] = [['rad', 'rad'], ['deg', 'degrees']];

export function TopBar({ page, angles, onAngles }: Props) {
  return (
    <header className="panel topbar">
      <img src="/olivaw-badge.png" alt="Project Olivaw" width="40" height="40" />
      <h1>Twin</h1>
      <nav className="choice" aria-label="Pages">
        <a href="#runs" aria-current={page === 'runs' ? 'page' : undefined}>Runs</a>
        <a href="#live" aria-current={page === 'live' ? 'page' : undefined}>Live</a>
      </nav>
      <div className="angles" role="group" aria-label="Show angles in">
        <span className="quiet">Angles in</span>
        <span className="choice">
          {ANGLES.map(([a, word]) => (
            <button key={a} type="button" aria-pressed={angles === a} onClick={() => { onAngles(a); }}>{word}</button>
          ))}
        </span>
      </div>
    </header>
  );
}
