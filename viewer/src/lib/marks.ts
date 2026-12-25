import type { Level, RunEvent } from './types';

const RANK: Record<Level, number> = { info: 0, warn: 1, fault: 2 };

export interface Mark {
  t: number;
  /** The worst of its events. */
  level: Level;
  events: RunEvent[];
}

/** Events closer than `apart` seconds become one mark, so a robot that talks a lot can still be read. */
export function marksOf(events: readonly RunEvent[], apart: number): Mark[] {
  const out: Mark[] = [];
  for (const e of [...events].sort((x, y) => x.t - y.t)) {
    const last = out[out.length - 1];
    if (last && e.t - last.t < apart) {
      last.events.push(e);
      if (RANK[e.level] > RANK[last.level]) last.level = e.level;
    } else {
      out.push({ t: e.t, level: e.level, events: [e] });
    }
  }
  return out;
}

export const LEVEL_WORD: Record<Level, string> = { info: 'note', warn: 'warning', fault: 'fault' };
