import { useMemo, useSyncExternalStore } from 'react';
import { parseRoute, writeRoute, type Route } from '@/lib/route';

const listen = (f: () => void) => {
  window.addEventListener('hashchange', f);
  return () => {
    window.removeEventListener('hashchange', f);
  };
};

export function useRoute(): Route {
  const hash = useSyncExternalStore(listen, () => window.location.hash);
  return useMemo(() => parseRoute(hash), [hash]);
}

export function goTo(route: Route): void {
  window.location.hash = writeRoute(route);
}
