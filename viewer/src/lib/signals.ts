import type { SignalInfo } from './types';

/** `group.field`: the part before the dot. */
export const groupOf = (name: string): string => name.slice(0, Math.max(0, name.indexOf('.')));

const GROUPS: Record<string, string> = {
  cmd: 'asked for',
  imu: 'motion sensor',
  est: 'what the robot believes',
  truth: 'what really happened',
  battery: 'voltage and current',
  motor: 'speed, current, torque',
  wheel: 'speed and angle',
  joint: 'angle, speed, torque',
  contact: 'force on each foot or wheel',
  push: 'force put on the body',
  link: 'robot to computer',
};

/** What a group is about, or nothing when it is a robot's own. */
export const aboutGroup = (group: string): string => GROUPS[group] ?? '';

export function byGroup<T extends { name: string }>(signals: readonly T[]): [string, T[]][] {
  const out = new Map<string, T[]>();
  for (const s of signals) {
    const g = groupOf(s.name);
    const list = out.get(g);
    if (list) list.push(s);
    else out.set(g, [s]);
  }
  return [...out];
}

/** The signals of A, then those only B has. */
export function both(a: readonly SignalInfo[], b: readonly SignalInfo[]): SignalInfo[] {
  const names = new Set(a.map((s) => s.name));
  return [...a, ...b.filter((s) => !names.has(s.name))];
}

// What to show of a run nobody has looked at yet: what was asked, how it moved, what it cost.
const FIRST = [
  ['cmd.duty', 'cmd.vx', 'cmd.duty_left', 'cmd.throttle', 'cmd.pitch'],
  ['truth.x', 'est.x', 'truth.vx', 'est.vx', 'crank.speed', 'wheel.w_left'],
  ['truth.pitch', 'est.pitch', 'imu.gy', 'imu.ax'],
  ['battery.a', 'battery.v'],
];

/** What the owner has ticked, or a first choice when this run has nothing of it: another robot, for example. */
export function toDraw(chosen: readonly string[] | null, names: readonly string[]): string[] {
  if (chosen && (chosen.length === 0 || chosen.some((c) => names.includes(c)))) return [...chosen];
  return firstChoice(names);
}

export function firstChoice(names: readonly string[]): string[] {
  const picked = FIRST.map((options) => options.find((o) => names.includes(o))).filter((s) => s !== undefined);
  return picked.length ? picked : names.slice(0, 3);
}
