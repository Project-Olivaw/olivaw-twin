"""What a flight needs besides physics: scenarios with a tether, a dying motor or a tired pack, somebody
to hold the height, and the radio link to the flight controller's own code.

`olivaw-drone` and `olivaw-minidrone` speak the same frames with another first byte, so one class serves both.
"""

from __future__ import annotations

import struct
from collections.abc import Mapping
from dataclasses import dataclass
from typing import Any, ClassVar

import numpy as np

from ..wire import crc16
from .scenario import Push, Scenario
from .sitl import Sitl

# docs/protocol.md of both repos. The minidrone's list of answers is the longer one, and starts the same.
SETPOINT, ARM, STOP, THROTTLE_CAP = 0x01, 0x02, 0x03, 0x05
ARM_KEY = 0xA55A
STATES = ("calibrating", "disarmed", "armed", "failsafe", "motor_test")
REASONS = ("boot", "command", "link_loss", "tilt", "imu_fault", "battery")
ACKS = ("ok", "calibrating", "throttle_high", "not_level", "moving", "imu_fault", "battery_low", "no_setpoint",
        "busy", "bad_value", "props_not_confirmed", "armed")


@dataclass(frozen=True)
class Flight(Scenario):
    """A scenario for something that flies. Commands are `height` (m) or `throttle` (share of full thrust),
    with `roll`, `pitch` (rad) and `yaw_rate` (rad/s)."""

    noise: bool = True
    tether: bool = False                    # strapped to the one-axis rig of the repo: it can roll, and nothing else
    cap: float | None = None                # throttle cap sent before arming, share of full thrust
    volts: float | None = None              # a bench supply instead of the battery
    charge: float = 1.0                     # of the battery, at the start
    faults: tuple[tuple[float, int, float], ...] = ()       # (from t, motor 1 to 4, share of its thrust that is left)
    knocks: tuple[tuple[float, float, tuple[float, float, float]], ...] = ()    # (t, seconds, torque in Nm, body axes)
    silent_from: float | None = None        # the ground station goes quiet
    PLACE: ClassVar[tuple[str, ...]] = (*Scenario.PLACE, "payload_mm", "tether", "cap", "volts", "charge")

    def health(self, t: float) -> np.ndarray:
        """What is left of each motor's thrust."""
        out = np.ones(4)
        for start, motor, left in self.faults:
            if t >= start:
                out[motor - 1] = left
        return out

    def knock(self, t: float) -> np.ndarray:
        """The torque a hand or a wall puts on the body now."""
        now = [torque for start, seconds, torque in self.knocks if start <= t < start + seconds]
        return np.sum(now, axis=0) if now else np.zeros(3)


def flights(rig_steps_deg: float = 10.0, payload_g: float = 20.0) -> dict[str, Scenario]:
    """The flights every small quadcopter here is judged by. A robot adds its own to them."""
    up: Mapping[str, float] = {"height": 1.0}
    level: Mapping[str, float] = {"throttle": 1.0}
    step = float(np.radians(rig_steps_deg))
    return {s.name: s for s in (
        Flight("hover", 8.0, ((0.3, up),)),
        Flight("flat", 6.0, ((0.3, up), (3.0, up | {"pitch": float(np.radians(5))}))),
        Flight("climb", 7.0, ((0.3, {"height": 0.5}), (3.0, {"height": 2.0}))),
        Flight("roll-step", 5.0, ((0.3, up), (4.0, up | {"roll": float(np.radians(10))}))),
        Flight("yaw", 6.0, ((0.3, up), (4.0, up | {"yaw_rate": 1.0}))),
        Flight("push", 7.0, ((0.3, up),), pushes=(Push(4.0, 0.1, (0.0, 0.4, 0.0)),), knocks=((4.0, 0.1, (3e-3, 0.0, 0.0)),)),
        Flight("load", 8.0, ((0.3, up),), payload_g=payload_g, payload_mm=(0.0, 0.0, -20.0)),
        Flight("motor-weak", 8.0, ((0.3, up),), faults=((4.0, 1, 0.85),)),
        Flight("motor-dead", 8.0, ((0.3, up),), faults=((4.0, 1, 0.0),)),
        Flight("link-lost", 9.0, ((0.3, up),), silent_from=4.0),
        Flight("low-pack", 6.0, ((0.3, up),), charge=0.15),
        # lost while it climbs: a failsafe is only as good as the worst moment it can begin in
        Flight("link-lost-climbing", 12.0, ((0.3, {"height": 0.5}), (3.5, {"height": 2.5})), silent_from=4.0),
        # armed and waiting on the floor just under the hover throttle, where an integrator learns only errors
        Flight("wait", 9.0, ((0.3, {"throttle": 0.45}), (5.3, up))),
        # the bench: throttle capped at 30 %, stick wide open, exactly what `gcs rig --step 10` does
        Flight("tether", 5.0, ((0.3, level), (2.0, level | {"roll": step}), (3.0, level)), tether=True, cap=0.3,
               knocks=((4.0, 0.1, (2e-3, 0.0, 0.0)),)),
    )}


@dataclass
class Pilot:
    """Somebody holding a height by eye with the throttle stick. Neither drone can measure its height, so
    this is not part of the firmware and never a thing to compare with a real run. The first two gains are the
    ones of the repos' own `scenarios.py`; the slow third one finds the hover stick as the pack empties."""

    hover: float                    # share of full thrust, the first guess
    per_m: float = 0.40
    per_m_s: float = 0.25
    per_m_and_s: float = 0.15
    _sum: float = 0.0

    def throttle(self, height: float, z: float, vz: float, dt: float) -> float:
        err = height - z
        if z > 0.02:                # on the floor nobody learns anything
            self._sum = min(0.35, max(-0.35, self._sum + self.per_m_and_s * min(0.3, max(-0.3, err)) * dt))
        return min(1.0, max(0.0, self.hover + self._sum + self.per_m * err - self.per_m_s * vz))


class Autopilot:
    """The flight controller's own code (`drone-sitl`, `mini-sitl`): raw IMU counts and radio frames in, duties out."""

    def __init__(self, repo: str, crate: str, magic: int) -> None:
        self._fw = Sitl(repo, crate)
        self.magic = magic
        self.ms = 0
        self._seq = 0
        self.state = self.reason = self.flags = 0
        self.rpy = (0.0, 0.0, 0.0)          # what it believes, rad

    def close(self) -> None:
        self._fw.close()

    def frame(self, kind: int, payload: bytes = b"") -> bytes:
        """One command, as it goes over the air."""
        self._seq = self._seq % 0xFFFF + 1
        body = struct.pack("<BBH", self.magic, kind, self._seq) + payload
        return body + struct.pack("<H", crc16(body))

    def send(self, kind: int, payload: bytes = b"") -> str:
        """Send a command to the simulated drone. The answer, or nothing for a setpoint."""
        reply = bytes.fromhex(self._fw.ask({"t": "udp", "hex": self.frame(kind, payload).hex()})["hex"])
        return ACKS[reply[7]] if len(reply) == 10 else ""

    def setpoint(self, throttle: float, roll: float, pitch: float, yaw_rate: float) -> dict[str, float]:
        """The sticks. Returns them as the wire rounds them: that is what the drone was told."""
        raw = (round(1000 * min(1.0, max(0.0, throttle))), round(np.degrees(roll) * 100), round(np.degrees(pitch) * 100),
               round(np.degrees(yaw_rate) * 10))
        self.send(SETPOINT, struct.pack("<Hhhh", *raw))
        return {"throttle": raw[0] / 1000, "roll": float(np.radians(raw[1] / 100)), "pitch": float(np.radians(raw[2] / 100)),
                "yaw_rate": float(np.radians(raw[3] / 10))}

    def arm(self) -> str:
        return self.send(ARM, struct.pack("<H", ARM_KEY))

    def cap(self, share: float) -> str:
        return self.send(THROTTLE_CAP, struct.pack("<H", round(1000 * share)))

    def tick(self, step_ms: int, accel: list[int], gyro: list[int], volts: float) -> np.ndarray:
        """One control period. The duty of M1 to M4, 0 to 1."""
        self.ms += step_ms
        out: dict[str, Any] = self._fw.ask({"t": "sim", "ms": self.ms, "acc": accel, "gyr": gyro, "vbat": round(1000 * volts)})
        self.state, self.reason, self.flags = out["state"], out["reason"], out["flags"]
        r, p, y = (float(np.radians(v / 100)) for v in out["rpy"])
        self.rpy = (r, p, y)
        return np.array(out["duty"], dtype=float) / 1000
