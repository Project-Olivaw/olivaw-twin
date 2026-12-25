import { useEffect, useRef, useState } from 'react';
import type { Poses } from '@/lib/decode';
import type { Player } from '@/lib/player';
import { covers, poseAt } from '@/lib/poses';
import { onB } from '@/lib/time';
import type { MeshSet, Scene } from '@/lib/types';
import { cssColor } from '@/ui/css';
import { Actor, type Look } from './actor';
import { Stage } from './stage';

/** One run with something to draw. */
export interface Cast {
  file: string;
  scene: Scene;
  poses: Poses;
  mesh: MeshSet | null;
}

interface Props {
  a: Cast | null;
  b: Cast | null;
  lag: number;
  player: Player;
  /** Gives the page a way to put the camera back. */
  onReady: (home: () => void) => void;
}

/** The robot in 3D. A is solid; B is a see-through ghost in its own colour, also when it is alone. */
export function SceneView({ a, b, lag, player, onReady }: Props) {
  const canvas = useRef<HTMLCanvasElement>(null);
  const stage = useRef<Stage | null>(null);
  const [failed, setFailed] = useState(false);

  useEffect(() => {
    const el = canvas.current;
    const box = el?.parentElement;
    if (!el || !box) return;
    let s: Stage;
    try {
      s = new Stage(el, { ground: cssColor('--ground'), floor: cssColor('--floor'), line: cssColor('--floor-line') });
    } catch {
      // no WebGL: said in the page, and the signals go on without it
      const later = setTimeout(() => { setFailed(true); });
      return () => { clearTimeout(later); };
    }
    stage.current = s;
    onReady(s.home);
    // the panels lie over the canvas; `.scene-slot` is the part they leave free
    const slot = box.parentElement?.querySelector('.scene-slot');
    const fit = () => {
      const whole = box.getBoundingClientRect();
      const free = slot?.getBoundingClientRect();
      const inside = free && free.width > 0 ? free : whole;
      s.resize(whole.width, whole.height, {
        x: inside.left - whole.left, y: inside.top - whole.top, width: inside.width, height: inside.height,
      });
    };
    const watch = new ResizeObserver(fit);
    watch.observe(box);
    if (slot) watch.observe(slot);
    fit();
    return () => {
      watch.disconnect();
      s.dispose();
      stage.current = null;
    };
  }, [onReady]);

  useEffect(() => {
    const s = stage.current;
    if (!s) return;
    const make = (cast: Cast | null, look: Look) =>
      cast && { actor: new Actor(cast.scene, cast.mesh, look), poses: cast.poses, out: new Float32Array(cast.poses.bodies * 7) };
    const one = make(a, { kind: 'solid' });
    const two = make(b, { kind: 'ghost', color: cssColor('--b') });
    const pose = (t: number) => {
      if (one) {
        poseAt(one.poses, t, one.out);
        one.actor.pose(one.out);
      }
      if (two) {
        const at = onB(t, lag);
        poseAt(two.poses, at, two.out);
        two.actor.pose(two.out);
        // beside A, a ghost without a pose for this moment is not shown standing around; alone, it waits
        two.actor.root.visible = one === null || covers(two.poses, at);
      }
    };
    pose(player.t.value);
    const cast = [one, two].filter((x) => x !== null).map((x) => x.actor);
    s.setActors(cast, cast[0] ?? null);
    return player.t.watch((t) => {
      pose(t);
      s.follow();
    });
  }, [a, b, lag, player]);

  const names = [a && `${a.scene.robot}, run A`, b && `${b.scene.robot}, run B, see-through`].filter(Boolean).join(' and ');
  return (
    <div className="stage">
      <canvas ref={canvas} role="img" aria-label={names ? `3D view of ${names}` : '3D view, empty'} />
      {failed && <p className="empty">This browser cannot draw in 3D (WebGL is off). The signals work without it.</p>}
    </div>
  );
}
