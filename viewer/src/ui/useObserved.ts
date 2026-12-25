import { useCallback, useSyncExternalStore } from 'react';
import type { Observable } from '@/lib/observable';

/** Draws the component again when the value changes. Not for time: that changes with every picture. */
export function useObserved<T>(o: Observable<T>): T {
  return useSyncExternalStore(useCallback((f) => o.on(f), [o]), () => o.value);
}
