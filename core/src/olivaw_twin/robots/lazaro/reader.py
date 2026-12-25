"""Lazaro's own JSON lines, as signals. Its firmware speaks them over USB already (lazaro/docs/protocol.md):

    uv run twin record --robot lazaro --text

It sends `state` five times a second without being asked. For fifty samples a second type `stream on` in
its console first, then close the console: a serial port has room for one program.

Its frame has x to the side the arm swings to, y along the servo shafts and z up; pitch is positive when
it tips towards +x, as in the simulator. `sample` is what the policy sees, so the accelerometer stops
at 2 g and the gyro at 12 rad/s there. `state` has both without that limit.
"""

from __future__ import annotations

import json
import math
from typing import Any

from ...wire import Sample

G = 9.80665
Q12 = 4096.0
GYRO = 8.0 / Q12                # the firmware sends rad/s divided by 8, times 4096
CDEG = math.pi / 18000
LIMP = ("limp", "fault")        # the modes without pulses
LEVELS = {"fault": "fault", "getup_failed": "warn", "fell": "warn"}
FAULTS = {1: "imu", 2: "getup_failed", 3: "brownout", 4: "link"}
IMU = {"ax": "m/s2", "ay": "m/s2", "az": "m/s2", "gx": "rad/s", "gy": "rad/s", "gz": "rad/s"}
CMD = {"goal_j1": "rad", "goal_j2": "rad", "enable": "1"}
STREAM_S = 0.1                  # a `state` this close to a `sample` says nothing new about the IMU


class Reader:
    """One connection. It remembers whether `sample` lines are coming and whether the servos had pulses."""

    def __init__(self) -> None:
        self._sample_t = -math.inf
        self._on = False

    def __call__(self, text: str) -> list[Sample] | None:
        """The samples in a line. None: not a message, just something the firmware prints."""
        try:
            m = json.loads(text)
        except ValueError:
            return None
        if not isinstance(m, dict) or "t" not in m:
            return None
        try:
            return self._read(m)
        except (KeyError, TypeError, ValueError, IndexError):       # cut short, or a protocol newer than this
            return None

    def _read(self, m: dict[str, Any]) -> list[Sample]:
        kind, t = m["t"], float(m.get("ms", 0)) / 1000
        if kind == "sample":
            self._sample_t = t
            f = m["f"]
            return [_imu(t, f[0:3], f[3:6]), self._cmd(t, m)]
        if kind == "state":
            est = Sample("group", t, "est", {"pitch": m["pitch_cdeg"] * CDEG}, {"pitch": "rad"})
            if 0 <= t - self._sample_t < STREAM_S:
                return [est]
            return [_imu(t, m["acc"], m["gyr"]), est, self._cmd(t, m)]
        if kind == "event":
            return self._event(t, m["kind"], m["a"])
        if kind == "hello":
            return [Sample("hello", text=f"{m['name']} {m['fw']}")]
        return []               # ack, pong

    def _cmd(self, t: float, m: dict[str, Any]) -> Sample:
        if m["mode"] != "calibrating":      # at boot that is without pulses, later it keeps what there was
            self._on = m["mode"] not in LIMP
        j1, j2 = m["tgt"]
        return Sample("group", t, "cmd", {"goal_j1": j1 * CDEG, "goal_j2": j2 * CDEG, "enable": float(self._on)}, dict(CMD))

    def _event(self, t: float, kind: str, a: int) -> list[Sample]:
        said = f"{kind} {FAULTS.get(a, a) if kind == 'fault' else a}"
        event = Sample("event", t, text=said, level=LEVELS.get(kind, "info"))
        if kind != "boot":
            return [event]
        self._sample_t, self._on = -math.inf, False
        return [Sample("hello", text="rebooted"), event]


def _imu(t: float, acc: list[int], gyr: list[int]) -> Sample:
    values = [float(v) / Q12 * G for v in acc] + [float(v) * GYRO for v in gyr]
    return Sample("group", t, "imu", dict(zip(IMU, values, strict=True)), dict(IMU))


read_line = Reader()
