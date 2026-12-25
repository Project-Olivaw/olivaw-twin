"""The telemetry of `olivaw-drone` and `olivaw-minidrone` (docs/protocol.md in each repo), read only.

The only frame that can leave this file is Ping, type 0x06, without contents. It is needed because both drones
send telemetry to whoever spoke last. Neither firmware takes a Ping for a setpoint, so it does not hide a lost
link: tests/test_flight_link.py asks the firmware itself.

What a recording cannot give: neither drone sends back the sticks it was told, only the duties it applied.
"""

from __future__ import annotations

import math
import struct
import time

from ..wire import Sample, crc16

PING, TELEMETRY = 0x06, 0x81
TOKEN_HELD = 16                 # flag of the minidrone: somebody has said that the propellers are off
QUIET_S = 1.5
CDEG, DDPS, MG = math.radians(0.01), math.radians(0.1), 9.80665e-3


class FlightLink:
    """One drone. The minidrone's telemetry is the longer one: `accel` says that it has the accelerometer, the raw
    counts of the chip and, at the end, the longest gap between two ticks."""

    host = "192.168.4.1"

    def __init__(self, magic: int, port: int, accel: bool) -> None:
        self.magic, self.port, self.accel = magic, port, accel
        self.lost = 0
        self._layout = struct.Struct("<IBBB3h3h" + ("3h3h3h" if accel else "") + "4HHHH" + ("H" if accel else ""))
        self._seq: int | None = None
        self._ask = 0
        self._ms = 0
        self._flags = 0
        self._heard = -math.inf

    def poll(self) -> bytes | None:
        """A Ping, except while somebody holds the minidrone's "the propellers are off". That permission must die
        ten seconds after the last frame of the person who gave it, and a Ping from here would keep it alive. Over USB
        the telemetry stops at the same moment, so silence means that it is over."""
        if self._flags & TOKEN_HELD and time.monotonic() - self._heard < QUIET_S:
            return None
        self._ask = self._ask % 0xFFFF + 1
        body = struct.pack("<BBH", self.magic, PING, self._ask)
        return body + struct.pack("<H", crc16(body))

    def read_frame(self, frame: bytes) -> list[Sample]:
        """The state of the drone, from one Telemetry frame. The other answers only count as heard."""
        kind, seq = frame[1], int.from_bytes(frame[2:4], "little")
        if not kind & 0x80:
            return []                                       # a command of a ground station
        reboot: list[Sample] = []
        payload = frame[4:-2]
        telemetry = kind == TELEMETRY and len(payload) == self._layout.size
        if telemetry:
            ms = int.from_bytes(payload[:4], "little")
            if ms < self._ms - 1000:
                reboot, self._seq = [Sample("hello", text="rebooted")], None
            elif ms < self._ms:
                return []                                   # a datagram that took the long way
            self._ms = ms
        if self._seq is not None:
            gap = (seq - self._seq) & 0xFFFF
            self.lost += max(0, gap - 1) if gap < 0x8000 else 0
        self._seq = seq
        return reboot + self._telemetry(payload) if telemetry else reboot

    def _telemetry(self, payload: bytes) -> list[Sample]:
        ms, state, reason, self._flags, *v = self._layout.unpack(payload)
        self._heard = time.monotonic()
        t = ms / 1000
        imu = {k: x * DDPS for k, x in zip(("gx", "gy", "gz"), v[3:6], strict=True)}
        units = dict.fromkeys(imu, "rad/s")
        if self.accel:
            imu |= {k: x * MG for k, x in zip(("ax", "ay", "az"), v[6:9], strict=True)}
            units |= dict.fromkeys(("ax", "ay", "az"), "m/s2")
        *duty, vbat = v[15:20] if self.accel else v[6:11]
        out = [
            Sample("group", t, "est", {k: x * CDEG for k, x in zip(("roll", "pitch", "yaw"), v[:3], strict=True)},
                   dict.fromkeys(("roll", "pitch", "yaw"), "rad")),
            Sample("group", t, "imu", imu, units),
            Sample("group", t, "cmd", {f"duty_m{i}": d / 1000 for i, d in enumerate(duty, 1)},
                   {f"duty_m{i}": "1" for i in range(1, 5)}),
            Sample("group", t, "fc", {"state": state, "reason": reason, "flags": self._flags},
                   dict.fromkeys(("state", "reason", "flags"), "1")),
        ]
        if vbat:                                            # 0: not measured
            out.append(Sample("group", t, "battery", {"v": vbat / 1000}, {"v": "V"}))
        return out
