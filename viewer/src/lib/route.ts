/** The page is in the address, so that a reload or a bookmark comes back to the same runs. */
export type Route = { page: 'live' } | { page: 'runs'; a: string | null; b: string | null };

export function parseRoute(hash: string): Route {
  const [page, query = ''] = hash.replace(/^#/, '').split('?', 2);
  if (page === 'live') return { page: 'live' };
  const q = new URLSearchParams(query);
  return { page: 'runs', a: q.get('a'), b: q.get('b') };
}

export function writeRoute(r: Route): string {
  if (r.page === 'live') return '#live';
  const q = new URLSearchParams();
  if (r.a) q.set('a', r.a);
  if (r.b) q.set('b', r.b);
  const s = q.toString();
  return s ? `#runs?${s}` : '#runs';
}
