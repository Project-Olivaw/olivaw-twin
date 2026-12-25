// What the server sends. It mirrors core/src/olivaw_twin/server.py; change them together.

export type Level = 'info' | 'warn' | 'fault';

export interface RunHead {
  file: string;
  bytes: number;
  robot: string | null;
  source: string | null;
  started: string | null;
  scenario: string;
  note: string;
}

export interface SignalInfo {
  name: string;
  unit: string;
  n: number;
  min: number | null;
  max: number | null;
  /** What it means, from the contract. Empty for a signal the contract does not know. */
  meaning?: string;
}

export interface RunEvent {
  t: number;
  level: Level;
  text: string;
}

export interface Geom {
  body: number;
  kind: string;
  name: string;
  size: number[];
  pos: number[];
  quat: number[];
  rgba: number[];
}

export interface Scene {
  robot: string;
  bodies: string[];
  geoms: Geom[];
  follow: number;
  mesh: string | null;
  /** Bodies whose mesh was drawn in another pose of the mechanism: turn it this far about y (radians). Older runs have none. */
  mesh_turn?: Record<string, number>;
}

export interface RunAbout {
  file: string;
  robot: string;
  source: string;
  duration: number;
  complete: boolean;
  meta: Record<string, unknown>;
  end: Record<string, unknown>;
  signals: SignalInfo[];
  events: RunEvent[];
  scene: Scene | null;
  /** How many moments have poses. */
  poses: number;
}

export interface Features {
  mean: number | null;
  swing: number | null;
  low: number | null;
  high: number | null;
  rhythm: number | null;
  slope: number | null;
}

export interface CompareRow {
  signal: string;
  unit: string;
  rmse: number | null;
  bias: number | null;
  off: number | null;
  match: number | null;
  a: Features;
  b: Features;
}

export interface Comparison {
  /** Seconds to add to B's clock so that it matches A. */
  lag: number;
  aligned_by: string;
  correlation: number | null;
  score: number | null;
  warnings: string[];
  rows: CompareRow[];
}

export interface MeshPart {
  name: string;
  body: string;
  color: string;
  v: number[];
  f: number[];
}

export interface MeshSet {
  unit: string;
  parts: MeshPart[];
}

export type LiveMessage =
  | { kind: 'start'; robot: string; path: string }
  | { kind: 'sample'; g: string; t: number; v: Record<string, number | null>; u: Record<string, string> }
  | { kind: 'event'; t: number; level: Level; text: string };
