import type { RunAbout } from './types';

// What a run is, and how far to believe it. These sentences are the point of the viewer, not a footnote.

export const SOURCE: Record<string, { word: string; long: string }> = {
  sim: { word: 'Simulated', long: 'Simulated' },
  real: { word: 'Real', long: 'Recorded from the robot' },
  bench: { word: 'Bench', long: 'Recorded on the bench' },
  track: { word: 'Camera', long: 'Seen by a camera' },
};

export const sourceWord = (source: string | null): string => SOURCE[source ?? '']?.word ?? source ?? 'Unknown';

const list = (x: unknown): string[] => (Array.isArray(x) ? x.map(String) : []);
const size = (x: unknown): number => (x && typeof x === 'object' ? Object.keys(x).length : 0);

/** The numbers behind a simulation that nobody has measured; null when the file does not say. */
export function unproven(run: Pick<RunAbout, 'source' | 'meta'>): string[] | null {
  if (run.source !== 'sim' || !Array.isArray(run.meta['unproven'])) return null;
  return list(run.meta['unproven']);
}

export interface Statement {
  text: string;
  /** Something to keep in mind while reading the plots. */
  careful: boolean;
}

export function statements(run: Pick<RunAbout, 'source' | 'meta' | 'end' | 'complete'>): Statement[] {
  const out: Statement[] = [];
  if (run.source === 'sim') {
    const missing = unproven(run);
    const of = size(run.meta['params']);
    if (missing === null) out.push({ text: 'The file does not say how many of its numbers are measured.', careful: true });
    else if (missing.length === 0) out.push({ text: 'All the numbers behind it are measured.', careful: false });
    else out.push({ text: `${missing.length}${of ? ` of ${of}` : ''} numbers behind it are not measured.`, careful: true });
  } else {
    out.push({ text: `${SOURCE[run.source]?.long ?? run.source}.`, careful: false });
  }
  if (!run.complete) out.push({ text: 'Cut: the recording did not end properly. This is what was saved before.', careful: true });
  else if (run.end['ended'] === 'fell') out.push({ text: 'The robot fell over, and the run ends there.', careful: true });
  else if (run.end['ended'] === 'error') out.push({ text: 'The program that wrote it stopped with an error.', careful: true });
  const lost = Number(run.end['lost'] ?? 0);
  if (lost > 0) out.push({ text: `${lost} ${lost === 1 ? 'frame' : 'frames'} lost on the way.`, careful: true });
  return out;
}

/** Why there is no robot in the 3D view. */
export function whyNoPoses(run: Pick<RunAbout, 'source'>): string {
  if (run.source === 'sim') return 'This simulated run was written without poses.';
  if (run.source === 'track') return 'A camera followed two points of the robot, not all of its parts.';
  return 'The robot sent its signals. It does not know where each of its parts is.';
}
