"""A stepper with its driver: it follows an angle, not a torque, and it slips when it is asked for too much.

The coils make a magnetic field that points where the step count says. The rotor hangs on that field
as on a spring: torque = T sin(50 x (field - rotor)), 50 being the pole pairs of a 200-step motor. Past a
quarter of a turn of the field the spring lets go and the rotor falls into a later notch, 7.2 degrees
away: those steps are lost, and nothing in the robot knows it.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

POLE_PAIRS = 50
NOTCH = 2 * math.pi / POLE_PAIRS
LONGEST_S = 0.02            # the driver smooths a step over the time since the last one, up to a limit


@dataclass
class Stepper:
    """One motor. Angles and speeds are the rotor's against the stator, positive forward."""

    hold_nm: float              # at this run current, standing still
    speed_share: float          # what is left of it at `fast`
    fast: float                 # rad/s
    damping: float              # Nm per rad/s of difference between rotor and field
    usteps_per_rev: int
    enabled: bool = False
    goal: float = 0.0           # where the pulses so far point, rad
    angle: float = 0.0          # where the field is: the driver smooths each step (256 microsteps)
    speed: float = 0.0
    _burst: tuple[int, int, float, float] = field(default=(0, 0, 0.0, 0.0))     # sign, count, first s, period s
    _sent: int = 0
    _last: float = LONGEST_S

    def play(self, burst: dict[str, int | bool], direction: int) -> None:
        """The pulses of the coming control period. `direction` is the sign of the wiring."""
        sign = direction if burst["forward"] else -direction
        self._burst = (sign, int(burst["count"]), burst["first_ns"] * 1e-9, burst["period_ns"] * 1e-9)
        self._sent = 0

    def switch(self, on: bool, rotor: float) -> None:
        """Drivers on or off. Switched on, the field takes the notch the rotor is in."""
        if on and not self.enabled:
            self.goal = self.angle = rotor
            self.speed, self._last, self._sent = 0.0, LONGEST_S, 0
            self._burst = (0, 0, 0.0, 0.0)
        self.enabled = on

    def step(self, into: float, dt: float, rotor: float, w: float) -> float:
        """Torque on the wheel for the next `dt`, `into` seconds after the start of the control period.

        The pulses due before the end of `dt` count: without them the last ones of every period are lost.
        """
        sign, count, first, period = self._burst
        late = into + dt - first + 1e-9
        due = 0 if not count or late < 0 else min(count, int(late / period) + 1)
        self._last += dt
        if due > self._sent:        # a new step: the driver walks to it in the time the last one took
            since = min(LONGEST_S, self._last if due == self._sent + 1 else period)
            self._last = 0.0
            self.goal += sign * (due - self._sent) * 2 * math.pi / self.usteps_per_rev
            self.speed = (self.goal - self.angle) / max(since, dt)
            self._sent = due
        left, walk = self.goal - self.angle, self.speed * dt
        moved = left if abs(left) <= abs(walk) else walk
        self.angle += moved
        if not self.enabled:
            return 0.0
        top = self.hold_nm * (1 - (1 - self.speed_share) * min(1.0, abs(w) / self.fast))
        return top * math.sin(POLE_PAIRS * (self.angle - rotor)) + self.damping * (moved / dt - w)

    def notches_lost(self, rotor: float) -> int:
        """How many times the rotor has let go: 4 full steps, 7.2 degrees each."""
        return round((self.angle - rotor) / NOTCH)
