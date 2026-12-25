import { useEffect, useState } from 'react';
import { LiveRun } from '@/lib/live';
import type { LiveMessage } from '@/lib/types';

/** Listens to the recorder. The browser itself tries again when the connection drops. */
export function useLive(): LiveRun {
  const [run] = useState(() => new LiveRun());
  useEffect(() => {
    const source = new EventSource('/api/live');
    source.onopen = () => { run.setLink('open'); };
    source.onerror = () => { run.setLink('closed'); };
    source.onmessage = (e: MessageEvent<string>) => {
      run.take(JSON.parse(e.data) as LiveMessage[], performance.now());
    };
    return () => {
      source.close();
      run.setLink('connecting');
    };
  }, [run]);
  return run;
}
