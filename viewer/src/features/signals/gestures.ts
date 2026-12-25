import { pan, zoom, type Range } from '@/lib/time';
import type { Observable } from '@/lib/observable';

interface Hands {
  view: Observable<Range>;
  whole: () => Range;
  hover: Observable<number | null>;
  onSeek: (t: number) => void;
}

/** Drag moves the plot in time, the wheel zooms about the pointer, a click puts the time cursor there. */
export function attachGestures(over: HTMLElement, { view, whole, hover, onSeek }: Hands): () => void {
  const timeAt = (clientX: number): number => {
    const box = over.getBoundingClientRect();
    return view.value.min + ((clientX - box.left) / box.width) * (view.value.max - view.value.min);
  };
  // where the mouse is, so that its time stays right when the plot moves under it
  let mouse: number | null = null;
  const unwatch = view.on(() => {
    if (mouse !== null) hover.set(timeAt(mouse));
  });
  let down: { x: number; from: Range; moved: boolean } | null = null;

  const press = (e: PointerEvent) => {
    if (e.button !== 0) return;
    down = { x: e.clientX, from: view.value, moved: false };
    over.setPointerCapture(e.pointerId);
  };
  const move = (e: PointerEvent) => {
    if (down) {
      const px = e.clientX - down.x;
      if (Math.abs(px) > 4) down.moved = true;
      if (down.moved) {
        const perPx = (down.from.max - down.from.min) / over.clientWidth;
        view.set(pan(down.from, whole(), -px * perPx));
      }
    }
    if (e.pointerType === 'mouse') {
      mouse = e.clientX;
      hover.set(timeAt(mouse));
    }
  };
  const release = (e: PointerEvent) => {
    if (down && !down.moved) onSeek(timeAt(e.clientX));
    down = null;
  };
  // the browser took the finger over to scroll the page: that was no click
  const cancel = () => {
    down = null;
  };
  const leave = () => {
    mouse = null;
    hover.set(null);
  };
  const wheel = (e: WheelEvent) => {
    e.preventDefault();
    const v = view.value;
    if (Math.abs(e.deltaX) > Math.abs(e.deltaY)) {
      view.set(pan(v, whole(), (e.deltaX / over.clientWidth) * (v.max - v.min)));
    } else {
      const lines = e.deltaMode === 1 ? 16 : 1;
      // a pinch on the trackpad arrives as a wheel with ctrl, in smaller numbers
      view.set(zoom(v, whole(), timeAt(e.clientX), Math.exp(e.deltaY * lines * (e.ctrlKey ? 0.01 : 0.002))));
    }
  };
  over.addEventListener('pointerdown', press);
  over.addEventListener('pointermove', move);
  over.addEventListener('pointerup', release);
  over.addEventListener('pointercancel', cancel);
  over.addEventListener('pointerleave', leave);
  over.addEventListener('wheel', wheel, { passive: false });
  return () => {
    unwatch();
    if (mouse !== null) hover.set(null);
    over.removeEventListener('pointerdown', press);
    over.removeEventListener('pointermove', move);
    over.removeEventListener('pointerup', release);
    over.removeEventListener('pointercancel', cancel);
    over.removeEventListener('pointerleave', leave);
    over.removeEventListener('wheel', wheel);
  };
}
