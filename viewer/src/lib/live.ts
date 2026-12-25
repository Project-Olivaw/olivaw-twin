import { Ring } from './ring';
import type { LiveMessage, RunEvent } from './types';

/** Seconds of the robot's clock on screen. */
export const WINDOW = 30;
/** Enough for 30 s at 500 samples a second in one group, with room to spare. */
const CAPACITY = 16384;
const EVENTS = 300;
/** Without a sample for this long, the robot counts as silent. */
export const SILENT_MS = 1500;

export interface LiveSignal {
  name: string;
  unit: string;
  ring: Ring;
}

export type LiveState = 'connecting' | 'no server' | 'nobody yet' | 'receiving' | 'silent';

/**
 * Everything the live page knows, outside React: it takes thousands of numbers a second, and the page
 * looks at it at most once per picture. `version` moves when the list of signals or the log changes.
 */
export class LiveRun {
  robot = '';
  path = '';
  readonly signals = new Map<string, LiveSignal>();
  events: RunEvent[] = [];
  /** The newest time on the robot's clock. */
  t = 0;
  version = 0;
  link: 'connecting' | 'open' | 'closed' = 'connecting';
  private lastAt = -Infinity;
  private seen = 0;
  private counted: { at: number; seen: number; rate: number } | null = null;

  constructor(private readonly capacity = CAPACITY) {}

  take(batch: readonly LiveMessage[], nowMs: number): void {
    for (const m of batch) {
      if (m.kind === 'start') this.start(m.robot, m.path);
      else if (m.kind === 'event') this.log(m);
      else this.sample(m.g, m.t, m.v, m.u, nowMs);
    }
  }

  setLink(link: LiveRun['link']): void {
    if (link !== this.link) this.version++;
    this.link = link;
  }

  /** The server repeats the start to a browser that comes back: only another file is another run. */
  private start(robot: string, path: string): void {
    if (path === this.path && robot === this.robot) return;
    this.robot = robot;
    this.path = path;
    this.signals.clear();
    this.events = [];
    this.t = 0;
    this.lastAt = -Infinity;
    this.version++;
  }

  private sample(group: string, t: number, v: Record<string, number | null>, u: Record<string, string>, nowMs: number): void {
    for (const [field, value] of Object.entries(v)) {
      const name = `${group}.${field}`;
      let s = this.signals.get(name);
      if (!s) {
        s = { name, unit: u[field] ?? '', ring: new Ring(this.capacity) };
        this.signals.set(name, s);
        this.version++;
      }
      s.ring.push(t, value ?? NaN);
    }
    this.t = Math.max(this.t, t);
    // the link's own numbers come from this computer: they do not prove that the robot is talking
    if (group === 'link') return;
    this.seen++;
    this.lastAt = nowMs;
  }

  private log(e: RunEvent): void {
    this.events = [{ t: e.t, level: e.level, text: e.text }, ...this.events].slice(0, EVENTS);
    this.version++;
  }

  state(nowMs: number): LiveState {
    if (this.link === 'connecting') return 'connecting';
    if (this.link === 'closed') return 'no server';
    if (this.lastAt === -Infinity) return 'nobody yet';
    return nowMs - this.lastAt > SILENT_MS ? 'silent' : 'receiving';
  }

  /** Seconds since the last sample, on this computer's clock. */
  quiet(nowMs: number): number {
    return (nowMs - this.lastAt) / 1000;
  }

  /** Samples per second, counted again once a second. */
  rate(nowMs: number): number {
    const c = (this.counted ??= { at: nowMs, seen: this.seen, rate: 0 });
    if (nowMs - c.at >= 1000) {
      this.counted = { at: nowMs, seen: this.seen, rate: ((this.seen - c.seen) * 1000) / (nowMs - c.at) };
    }
    return this.counted.rate;
  }

  /** The last value of a signal, or null when it has never arrived. */
  latest(name: string): number | null {
    const v = this.signals.get(name)?.ring.last();
    return v === undefined || Number.isNaN(v) ? null : v;
  }
}
