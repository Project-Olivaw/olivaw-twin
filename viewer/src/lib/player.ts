import { Observable } from './observable';
import { clamp, type Range } from './time';

export const SPEEDS = [0.1, 0.25, 0.5, 1, 2, 4] as const;

/** The one clock that the 3D view, the plots and the time line share. Time is A's clock, in seconds. */
export class Player {
  readonly t = new Observable(0);
  readonly playing = new Observable(false);
  readonly speed = new Observable(1);
  whole: Range = { min: 0, max: 1 };
  /** One press of an arrow key. */
  step = 0.02;
  private last: number | null = null;

  setSpan(whole: Range, step: number): void {
    this.whole = whole;
    this.step = step;
    this.seek(this.t.value);
  }

  seek(t: number): void {
    this.t.set(clamp(t, this.whole.min, this.whole.max));
  }

  toggle(): void {
    if (!this.playing.value && this.t.value >= this.whole.max) this.seek(this.whole.min);
    this.last = null;
    this.playing.set(!this.playing.value);
  }

  stop(): void {
    this.playing.set(false);
  }

  /** Stepping stops the playback: otherwise the step is lost in the next picture. */
  stepBy(steps: number): void {
    this.stop();
    this.seek(this.t.value + steps * this.step);
  }

  /** Called once per picture while it plays. The clock follows real time, not the number of pictures. */
  tick(nowMs: number): void {
    if (!this.playing.value) return;
    const dt = this.last === null ? 0 : (nowMs - this.last) / 1000;
    this.last = nowMs;
    // after a pause of the whole page (another tab), go on from where it was
    if (dt < 0.5) this.seek(this.t.value + dt * this.speed.value);
    if (this.t.value >= this.whole.max) this.stop();
  }
}
