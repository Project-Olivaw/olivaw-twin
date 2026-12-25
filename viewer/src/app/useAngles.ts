import { useState } from 'react';
import type { Angles } from '@/lib/units';

const KEY = 'olivaw-twin.angles';

/** Radians, as in the files, until the owner asks for degrees. Remembered on this computer. */
export function useAngles(): [Angles, (a: Angles) => void] {
  const [angles, set] = useState<Angles>(() => (localStorage.getItem(KEY) === 'deg' ? 'deg' : 'rad'));
  return [
    angles,
    (a) => {
      localStorage.setItem(KEY, a);
      set(a);
    },
  ];
}
