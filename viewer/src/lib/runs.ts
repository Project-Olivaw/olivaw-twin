import type { RunHead } from './types';

export function robotsOf(runs: readonly RunHead[]): string[] {
  return [...new Set(runs.map((r) => r.robot ?? 'unknown'))].sort();
}

export const ofRobot = (runs: readonly RunHead[], robot: string): RunHead[] =>
  robot ? runs.filter((r) => (r.robot ?? 'unknown') === robot) : [...runs];

/** The file without its folder, date and ending: what is left is what the owner called it. */
export function titleOf(r: Pick<RunHead, 'file' | 'scenario'>): string {
  const base = r.file.split('/').pop()?.replace(/\.mcap$/, '') ?? r.file;
  const rest = base.replace(/^\d{8}-\d{6}-?/, '').replace(/^(sim|real)-(?=.)/, '');
  return (r.scenario || rest || base).replace(/-/g, ' ');
}

/** "Today 14:03:07" or "24 Dec, 14:03:07", in the time of this computer. Seconds, because runs come in series. */
export function when(started: string | null, now: Date): string {
  const d = started ? new Date(started) : null;
  if (!d || Number.isNaN(d.getTime())) return 'no date';
  const time = d.toLocaleTimeString('en-GB');
  if (d.toDateString() === now.toDateString()) return `Today ${time}`;
  const day = d.toLocaleDateString('en-GB', { day: 'numeric', month: 'short', ...(d.getFullYear() === now.getFullYear() ? {} : { year: 'numeric' }) });
  return `${day}, ${time}`;
}
