import { useEffect, useRef, useState, type RefObject } from 'react';

/** The inner size of an element, whole pixels, kept up to date. */
export function useSize<T extends HTMLElement>(): [RefObject<T | null>, { width: number; height: number }] {
  const ref = useRef<T>(null);
  const [size, setSize] = useState({ width: 0, height: 0 });
  useEffect(() => {
    const el = ref.current;
    if (!el) return;
    const watch = new ResizeObserver(() => {
      const next = { width: el.clientWidth, height: el.clientHeight };
      setSize((old) => (old.width === next.width && old.height === next.height ? old : next));
    });
    watch.observe(el);
    return () => {
      watch.disconnect();
    };
  }, []);
  return [ref, size];
}
