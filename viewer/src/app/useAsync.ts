import { useEffect, useState } from 'react';

export interface Loaded<T> {
  value: T | null;
  error: string | null;
}

const NOTHING = { value: null, error: null };

/**
 * Asks once for every `key`, and forgets the answer when the key has moved on. While a new answer is on
 * its way there is nothing, not the old one under a new name. `ask` must depend on nothing but the key.
 */
export function useAsync<T>(key: string | null, ask: () => Promise<T>): Loaded<T> {
  const [state, setState] = useState<Loaded<T> & { key: string | null }>({ ...NOTHING, key: null });
  useEffect(() => {
    if (key === null) return;
    let wanted = true;
    ask().then(
      (value) => { if (wanted) setState({ key, value, error: null }); },
      (e: unknown) => { if (wanted) setState({ key, value: null, error: e instanceof Error ? e.message : String(e) }); },
    );
    return () => {
      wanted = false;
    };
    // `ask` is a new function at every drawing, and the key says everything it depends on
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [key]);
  return state.key === key ? state : NOTHING;
}
