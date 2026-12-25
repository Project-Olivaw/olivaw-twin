/** One value that changes many times a second: the parts that show it listen, React does not draw again. */
export class Observable<T> {
  private readonly listeners = new Set<(value: T) => void>();

  constructor(private current: T) {}

  get value(): T {
    return this.current;
  }

  set(next: T): void {
    if (Object.is(next, this.current)) return;
    this.current = next;
    for (const f of this.listeners) f(next);
  }

  /** Calls `f` now and at every change. Returns the way out. */
  watch(f: (value: T) => void): () => void {
    f(this.current);
    return this.on(f);
  }

  on(f: (value: T) => void): () => void {
    this.listeners.add(f);
    return () => {
      this.listeners.delete(f);
    };
  }
}
