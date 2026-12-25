import { decodePoses, decodeSignals, type Poses, type Trace } from './decode';
import type { Comparison, MeshSet, RunAbout, RunHead } from './types';

// Every question to the server. They only read: there is nothing here that could move a robot.

export class ApiError extends Error {}

const path = (file: string): string => file.split('/').map(encodeURIComponent).join('/');

async function get(url: string): Promise<Response> {
  let r: Response;
  try {
    r = await fetch(url);
  } catch {
    throw new ApiError('The server does not answer. Is `twin view` still running?');
  }
  if (!r.ok) throw new ApiError((await r.text()).slice(0, 300) || `the server answered ${r.status}`);
  return r;
}

export const getRuns = async (): Promise<RunHead[]> => (await get('/api/runs')).json() as Promise<RunHead[]>;

export const getRun = async (file: string): Promise<RunAbout> => (await get(`/api/run/${path(file)}`)).json() as Promise<RunAbout>;

export async function getSignals(file: string, names: readonly string[]): Promise<Map<string, Trace>> {
  if (names.length === 0) return new Map();
  const r = await get(`/api/run/${path(file)}/signals?s=${names.map(encodeURIComponent).join(',')}`);
  return decodeSignals(await r.arrayBuffer(), names);
}

export async function getPoses(file: string, bodies: number): Promise<Poses> {
  return decodePoses(await (await get(`/api/run/${path(file)}/poses`)).arrayBuffer(), bodies);
}

export const getComparison = async (a: string, b: string): Promise<Comparison> =>
  (await get(`/api/compare?a=${encodeURIComponent(a)}&b=${encodeURIComponent(b)}`)).json() as Promise<Comparison>;

/** The robot's real shapes, or null when nobody has made them: the simple shapes of the run do as well. */
export async function getMesh(name: string): Promise<MeshSet | null> {
  try {
    const set = (await (await get(`/api/mesh/${encodeURIComponent(name)}`)).json()) as MeshSet;
    return set.unit === 'm' && Array.isArray(set.parts) ? set : null;
  } catch {
    return null;
  }
}
