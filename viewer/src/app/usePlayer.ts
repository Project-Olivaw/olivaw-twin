import { useEffect, useState } from 'react';
import { Player } from '@/lib/player';

/** The clock of the page, running with the pictures while it plays, and its keys: space and the arrows. */
export function usePlayer(): Player {
  const [player] = useState(() => new Player());

  useEffect(() => {
    let frame = 0;
    const run = (now: number) => {
      player.tick(now);
      frame = player.playing.value ? requestAnimationFrame(run) : 0;
    };
    const leave = player.playing.on((on) => {
      cancelAnimationFrame(frame);
      frame = on ? requestAnimationFrame(run) : 0;
    });
    return () => {
      leave();
      cancelAnimationFrame(frame);
    };
  }, [player]);

  useEffect(() => {
    // Whoever walks through the page with Tab presses its buttons with space. After a click with the mouse,
    // space plays, although the button that was clicked still has the focus. `:focus-visible` cannot tell:
    // the browser turns it on with the very key that is being handled here.
    let walking = false;
    const point = () => {
      walking = false;
    };
    const key = (e: KeyboardEvent) => {
      if (e.key === 'Tab') walking = true;
      if (e.metaKey || e.ctrlKey || e.altKey) return;
      const el = e.target instanceof HTMLElement ? e.target : null;
      if (el?.closest('select, textarea, input:not([type=range]):not([type=checkbox])')) return;
      if (e.key === 'ArrowLeft' || e.key === 'ArrowRight') {
        player.stepBy((e.key === 'ArrowLeft' ? -1 : 1) * (e.shiftKey ? 10 : 1));
      } else if (e.key === ' ') {
        if (walking && el?.closest('button, summary, a, input:not([type=range])')) return;
        el?.blur();
        player.toggle();
      } else {
        return;
      }
      e.preventDefault();
    };
    window.addEventListener('keydown', key);
    window.addEventListener('pointerdown', point, true);
    return () => {
      window.removeEventListener('pointerdown', point, true);
      window.removeEventListener('keydown', key);
    };
  }, [player]);

  return player;
}
