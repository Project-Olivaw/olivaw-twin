import { aboutGroup, byGroup } from '@/lib/signals';
import { shown, type Angles } from '@/lib/units';

export interface Choice {
  name: string;
  unit: string;
  meaning?: string;
  /** Said next to the name, for example that only one run has it. */
  remark?: string;
}

interface Props {
  signals: Choice[];
  chosen: readonly string[];
  angles: Angles;
  onToggle: (name: string) => void;
}

/** Every signal of the run by group, with its unit. What is ticked is drawn. */
export function Picker({ signals, chosen, angles, onToggle }: Props) {
  return (
    <div className="picker scroll">
      {byGroup(signals).map(([group, list]) => {
        const on = list.filter((s) => chosen.includes(s.name)).length;
        return (
          <details key={group} open>
            <summary>
              <span className="mono">{group}</span> <span className="quiet">{aboutGroup(group)}</span>
              {on > 0 && <span className="count">{on} on</span>}
            </summary>
            {list.map((s) => (
              <label key={s.name} title={s.meaning}>
                <input type="checkbox" checked={chosen.includes(s.name)} onChange={() => { onToggle(s.name); }} />
                <span className="mono">{s.name.slice(group.length + 1)}</span>
                {s.remark && <span className="quiet">{s.remark}</span>}
                <span className="unit">{shown(s.unit, angles).label}</span>
              </label>
            ))}
          </details>
        );
      })}
    </div>
  );
}
