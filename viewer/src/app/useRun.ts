import { useEffect, useMemo, useState } from 'react';
import type { Cast } from '@/features/scene/SceneView';
import { getMesh, getPoses, getRun, getSignals } from '@/lib/api';
import type { Trace } from '@/lib/decode';
import type { RunAbout } from '@/lib/types';
import { useAsync } from './useAsync';

export interface OpenRun {
  about: RunAbout | null;
  cast: Cast | null;
  error: string | null;
}

/** One run: what it is, and what the 3D view needs when it has poses. */
export function useRun(file: string | null): OpenRun {
  const about = useAsync(file, () => getRun(file ?? ''));
  const run = about.value;
  const scene = run && run.poses > 0 ? run.scene : null;
  const cast = useAsync(scene ? file : null, async (): Promise<Cast> => {
    if (!scene || !file) throw new Error('no poses');
    const [poses, mesh] = await Promise.all([getPoses(file, scene.bodies.length), scene.mesh ? getMesh(scene.mesh) : null]);
    return { file, scene, poses, mesh };
  });
  return { about: run, cast: cast.value, error: about.error ?? cast.error };
}

const EMPTY = new Map<string, Trace>();

/** The samples of the chosen signals. Asks only for what it does not have yet. */
export function useTraces(run: RunAbout | null, chosen: readonly string[]): { traces: Map<string, Trace>; error: string | null } {
  const file = run?.file ?? null;
  const [have, setHave] = useState<{ file: string | null; traces: Map<string, Trace>; error: string | null }>({ file: null, traces: EMPTY, error: null });
  const traces = have.file === file ? have.traces : EMPTY;
  const missing = useMemo(
    () => chosen.filter((s) => !traces.has(s) && run?.signals.some((x) => x.name === s)).join(','),
    [chosen, traces, run],
  );
  useEffect(() => {
    if (!file || !missing) return;
    let wanted = true;
    getSignals(file, missing.split(',')).then(
      (got) => {
        if (wanted) setHave((old) => ({ file, traces: new Map([...(old.file === file ? old.traces : EMPTY), ...got]), error: null }));
      },
      (e: unknown) => { if (wanted) setHave({ file, traces: EMPTY, error: e instanceof Error ? e.message : String(e) }); },
    );
    return () => {
      wanted = false;
    };
  }, [file, missing]);
  return { traces, error: have.file === file ? have.error : null };
}
