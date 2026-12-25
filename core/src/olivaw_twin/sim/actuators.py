"""Motors, servos and the battery, as the robots' own parts behave. SI units, output shaft side."""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass, field

import numpy as np


@dataclass
class GearMotor:
    """A brushed motor with a gearbox: a straight line from stall torque to no-load speed.

    Both ends move with the voltage. `efficiency` is what the drivetrain after the motor lets
    through. The rest is friction: it always works against the motion and it can hold a stopped
    shaft, but it never pushes. So it is not taken off the torque here; `friction` gives it, and the
    robot adds it to the joint's dry friction, where the physics engine treats it as friction.
    """

    stall_nm: float
    no_load_rad_s: float
    stall_a: float
    at_v: float
    efficiency: float = 1.0

    def step(self, volts: float, w: float) -> tuple[float, float]:
        """(torque before the losses, current) at a voltage and a speed."""
        x = volts / self.at_v - w / self.no_load_rad_s      # share of the stall torque, with its sign
        return self.stall_nm * x, self.stall_a * abs(x)

    def friction(self, tau: float) -> float:
        """Dry friction the drivetrain adds when it carries this torque."""
        return (1.0 - self.efficiency) * abs(tau)


@dataclass
class Battery:
    """A pack with an internal resistance. The current of one step sets the voltage of the next."""

    open_v: float
    ohm: float
    amps: float = 0.0

    @property
    def volts(self) -> float:
        return max(0.0, self.open_v - self.ohm * self.amps)


@dataclass
class Ramp:
    """The slew limit of `olivaw-drive`: the duty moves at most `step` per tick, and never past `limit`."""

    step: float
    limit: float
    now: float = 0.0

    def tick(self, target: float) -> float:
        target = min(self.limit, max(-self.limit, target))
        self.now += min(self.step, max(-self.step, target - self.now))
        return self.now


@dataclass
class PositionServo:
    """A servo that holds an angle: a proportional loop inside, driving a motor like the one above.

    `deadband` is the error it ignores. `latency` is the time from the command to the first
    movement. `limit` is the largest duty it may use, and `duty` the one it used last. Works on
    arrays, one entry per servo; `kp`, `stall_nm`, `no_load_rad_s` and `deadband` may be arrays too.
    """

    kp: float | np.ndarray                  # Nm per rad
    stall_nm: float | np.ndarray
    no_load_rad_s: float | np.ndarray
    deadband: float | np.ndarray = 0.0
    latency: float = 0.0
    limit: float = 1.0
    duty: np.ndarray = field(default_factory=lambda: np.zeros(1))
    _queue: deque[tuple[float, np.ndarray | None]] = field(default_factory=deque)
    _goal: np.ndarray | None = None

    def command(self, t: float, goal: np.ndarray | None) -> None:
        """A new goal, which the servo starts to follow after its latency. None: let go."""
        self._queue.append((t + self.latency, None if goal is None else np.asarray(goal, dtype=float).copy()))

    def torque(self, t: float, q: np.ndarray, w: np.ndarray) -> np.ndarray:
        while self._queue and self._queue[0][0] <= t + 1e-9:
            self._goal = self._queue.popleft()[1]
        if self._goal is None:
            self.duty = np.zeros_like(q)
            return self.duty.copy()
        err = self._goal - q
        err = np.sign(err) * np.maximum(np.abs(err) - self.deadband, 0.0)
        self.duty = np.clip(self.kp * err / self.stall_nm, -self.limit, self.limit)
        return np.clip(self.stall_nm * (self.duty - w / self.no_load_rad_s), -self.stall_nm, self.stall_nm)


def rpm(v: float) -> float:
    """Revolutions per minute to rad/s."""
    return v * 2 * math.pi / 60
