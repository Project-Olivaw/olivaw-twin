const PATHS = {
  play: 'M7 4.5v15l12.5-7.5z',
  pause: 'M7 5h3.5v14H7zM13.5 5H17v14h-3.5z',
  back: 'M18 5v14L8 12zM5.5 5H8v14H5.5z',
  forward: 'M6 5v14l10-7zM16 5h2.5v14H16z',
} as const;

const STROKES = {
  close: 'M6 6l12 12M18 6L6 18',
  plus: 'M12 5v14M5 12h14',
  minus: 'M5 12h14',
  reload: 'M19 12a7 7 0 1 1-2.2-5.1M19 4v4.5h-4.5',
  left: 'M14 6l-6 6 6 6',
  list: 'M5 7h14M5 12h14M5 17h14',
} as const;

export type IconName = keyof typeof PATHS | keyof typeof STROKES;

/** The few signs the page needs. Always decoration: the button says in words what it does. */
export function Icon({ name, size = 18 }: { name: IconName; size?: number }) {
  const filled = name in PATHS;
  const d = filled ? PATHS[name as keyof typeof PATHS] : STROKES[name as keyof typeof STROKES];
  return (
    <svg width={size} height={size} viewBox="0 0 24 24" aria-hidden="true" fill={filled ? 'currentColor' : 'none'}
      stroke={filled ? 'none' : 'currentColor'} strokeWidth={2} strokeLinecap="round" strokeLinejoin="round">
      <path d={d} />
    </svg>
  );
}
