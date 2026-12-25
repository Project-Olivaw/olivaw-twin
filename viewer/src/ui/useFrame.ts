import { useEffect, useEffectEvent } from 'react';

/** Calls `draw` once per picture of the screen, as long as the component is there. */
export function useFrame(draw: (now: number) => void): void {
  const latest = useEffectEvent(draw);
  useEffect(() => {
    let frame = requestAnimationFrame(function next(now) {
      latest(now);
      frame = requestAnimationFrame(next);
    });
    return () => {
      cancelAnimationFrame(frame);
    };
  }, []);
}
