/**
 * The last samples of one live signal, in fixed memory. Every sample is written twice, one capacity
 * apart, so the window is always one piece of the array: it goes to the plot without a copy.
 */
export class Ring {
  private readonly times: Float64Array;
  private readonly values: Float32Array;
  private next = 0;
  private held = 0;
  /** Counts down from the last missing value until it has left the memory. */
  private hole = 0;

  constructor(readonly capacity: number) {
    this.times = new Float64Array(2 * capacity);
    this.values = new Float32Array(2 * capacity);
  }

  get length(): number {
    return this.held;
  }

  push(t: number, v: number): void {
    const i = this.next;
    this.times[i] = this.times[i + this.capacity] = t;
    this.values[i] = this.values[i + this.capacity] = v;
    this.next = (i + 1) % this.capacity;
    this.held = Math.min(this.held + 1, this.capacity);
    this.hole = Number.isNaN(v) ? this.capacity : Math.max(0, this.hole - 1);
  }

  /** Is a missing measurement among what is held? Then the plot needs a gap. */
  get hasHoles(): boolean {
    return this.hole > 0;
  }

  /** Oldest first. A view, not a copy: valid until the next `push`. */
  all(): { t: Float64Array; v: Float32Array } {
    const from = this.next - this.held + this.capacity;
    return { t: this.times.subarray(from, from + this.held), v: this.values.subarray(from, from + this.held) };
  }

  /** What is not older than `t0`. */
  since(t0: number): { t: Float64Array; v: Float32Array } {
    const { t, v } = this.all();
    let lo = 0;
    let hi = t.length;
    while (lo < hi) {
      const mid = (lo + hi) >> 1;
      if ((t[mid] ?? 0) < t0) lo = mid + 1;
      else hi = mid;
    }
    return { t: t.subarray(lo), v: v.subarray(lo) };
  }

  last(): number {
    return this.held ? (this.values[this.next - 1 + this.capacity] ?? NaN) : NaN;
  }
}
