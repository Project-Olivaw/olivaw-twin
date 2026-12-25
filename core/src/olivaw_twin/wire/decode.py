"""Frames to numbers: what one robot said about itself, and its clock."""

from __future__ import annotations

import struct
from dataclasses import dataclass, field

from .frames import DATA, EVENT, FIELD, HELLO, PONG

_TYPES = {1: "B", 2: "H", 3: "h", 4: "i"}
_LEVELS = ("info", "warn", "fault")
WRAP = 2**32


@dataclass(frozen=True)
class Item:
    """One number: `value = raw * scale`."""

    group: str
    name: str
    unit: str
    fmt: str
    scale: float
    count: int


@dataclass(frozen=True)
class Sample:
    """One decoded frame. `kind` is hello, group, event or pong."""

    kind: str
    t: float = 0.0                                   # robot clock, seconds since its boot, unwrapped
    group: str = ""
    values: dict[str, float] = field(default_factory=dict)
    units: dict[str, str] = field(default_factory=dict)
    text: str = ""
    level: str = "info"
    token: int = 0


def _text(b: bytes, at: int) -> tuple[str, int]:
    n = b[at]
    return b[at + 1:at + 1 + n].decode(errors="replace"), at + 1 + n


class Device:
    """Everything known about one robot on one link."""

    def __init__(self) -> None:
        self.name = ""
        self.firmware = ""
        self.boot: int | None = None
        self.items: dict[int, dict[int, Item]] = {}
        self.frames = 0
        self.lost = 0
        self.unknown = 0        # data that came before its description
        self._seq: int | None = None
        self._base = 0          # microseconds of the wraps already seen
        self._last_us: int | None = None

    def described(self) -> bool:
        """The hello and every field of every group seen so far have arrived."""
        return bool(self.name) and bool(self.items) and all(
            len(g) == next(iter(g.values())).count for g in self.items.values())

    def _time(self, us: int) -> float:
        """The 32-bit microsecond clock wraps every 71.6 minutes. Samples may arrive a little out of order."""
        if self._last_us is not None:
            step = (us - self._last_us) % WRAP
            if step < WRAP // 2:
                if us < self._last_us:
                    self._base += WRAP
                self._last_us = us
            elif us > self._last_us:        # late, from before the last wrap
                return (self._base - WRAP + us) / 1e6
        else:
            self._last_us = us
        return (self._base + us) / 1e6

    def decode(self, frame: bytes) -> Sample | None:
        """One checked frame. None for a kind this version does not know, or data not yet described."""
        kind, seq, body = frame[1], frame[2], frame[3:-2]
        self.frames += 1
        rebooted = False
        if kind == HELLO:
            boot = struct.unpack_from("<H", body, 1)[0]
            rebooted = self.boot is not None and boot != self.boot
        if self._seq is not None and not rebooted:
            self.lost += (seq - self._seq - 1) % 256
        self._seq = seq
        if kind == HELLO:
            return self._hello(body, rebooted)
        if kind == FIELD:
            return self._field(body)
        if kind == DATA:
            return self._data(body)
        if kind == EVENT:
            us, level = struct.unpack_from("<IB", body)
            return Sample("event", self._time(us), text=_text(body, 5)[0], level=_LEVELS[min(level, 2)])
        if kind == PONG:
            token, us = struct.unpack("<II", body)
            return Sample("pong", self._time(us), token=token)
        return None

    def _hello(self, body: bytes, rebooted: bool) -> Sample:
        self.boot = struct.unpack_from("<H", body, 1)[0]
        self.name, at = _text(body, 3)
        self.firmware, _ = _text(body, at)
        if rebooted:
            self._base, self._last_us = 0, None
        return Sample("hello", text="rebooted" if rebooted else "")

    def _field(self, body: bytes) -> None:
        group, index, count, ty, num, exp = struct.unpack_from("<BBBBib", body)
        gname, at = _text(body, 9)
        name, at = _text(body, at)
        unit, _ = _text(body, at)
        if ty in _TYPES:
            # 10**-exp is exact where 10**exp is not: divide, so 16384 * 598550e-9 has no extra error
            scale = num / 10**-exp if exp < 0 else float(num * 10**exp)
            self.items.setdefault(group, {})[index] = Item(gname, name, unit, _TYPES[ty], scale, count)

    def _data(self, body: bytes) -> Sample | None:
        fields = self.items.get(body[0], {})
        if not fields or len(fields) != next(iter(fields.values())).count:
            self.unknown += 1
            return None
        items = [fields[i] for i in range(len(fields))]
        layout = struct.Struct("<" + "".join(i.fmt for i in items))
        if layout.size != len(body) - 5:
            self.unknown += 1
            return None
        us = struct.unpack_from("<I", body, 1)[0]
        raw = layout.unpack_from(body, 5)
        return Sample("group", self._time(us), items[0].group,
                      {i.name: v * i.scale for i, v in zip(items, raw, strict=True)},
                      {i.name: i.unit for i in items})
