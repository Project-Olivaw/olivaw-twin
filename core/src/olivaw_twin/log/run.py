"""A run on disk: one MCAP file, written the same way by the simulator and by the recorder.

Layout of the file:
  metadata "olivaw"    who, what, when: robot, source, software, parameters
  metadata "end"       written at close: duration, frames lost. Missing means the run was cut.
  attachment "scene"   the robot's shapes, so a viewer needs nothing but this file
  topic /<group>       {"t": s, "<field>": number, ...} with a JSON schema that carries the units
  topic /events        {"t": s, "level": "info|warn|fault", "text": "..."}
  topic /poses         {"t": s, "p": [x y z qw qx qy qz, ...]}, one block per body of the scene

`t` is the robot's own clock in seconds from the start of the run. MCAP's log time is the moment the
data reached this computer, and its publish time is `t`, so the delay of the link is in the file.
"""

from __future__ import annotations

import json
import math
import struct
import time
from collections.abc import Iterable, Mapping
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import numpy as np
import zstandard
from mcap.exceptions import McapError
from mcap.records import Attachment, Channel, Message, Metadata, Schema
from mcap.stream_reader import StreamReader
from mcap.writer import CompressionType, Writer

from .signals import SOURCES, unit_of

FORMAT = "1"
LEVELS = ("info", "warn", "fault")
# A chunk is lost whole if the program dies while it is open, so chunks are small and closed often.
CHUNK_BYTES = 64 * 1024
_EVENTS = {"type": "object", "properties": {"t": {"type": "number", "unit": "s"}, "level": {"type": "string"},
                                            "text": {"type": "string"}}}
_POSES = {"type": "object", "properties": {"t": {"type": "number", "unit": "s"},
                                           "p": {"type": "array", "items": {"type": "number"}}}}


def _num(v: float) -> float | None:
    """JSON has no NaN: a missing measurement is null."""
    v = float(v)
    return v if math.isfinite(v) else None


class RunWriter:
    """Writes one run. Use it as a context manager, so that the file is closed even after an error."""

    def __init__(self, path: Path | str, robot: str, source: str, *, scene: dict[str, Any] | None = None,
                 started: float | None = None, meta: Mapping[str, Any] | None = None) -> None:
        if source not in SOURCES:
            raise ValueError(f"source must be one of {SOURCES}, not {source!r}")
        self.path = Path(path)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self.started = time.time() if started is None else started
        self._file = self.path.open("wb")
        self._out = Writer(self._file, chunk_size=CHUNK_BYTES, compression=CompressionType.ZSTD)
        self._out.start(profile="olivaw", library="olivaw-twin")
        self._channels: dict[str, int] = {}
        self._fields: dict[str, tuple[str, ...]] = {}
        self._seq: dict[str, int] = {}
        self._last = 0.0
        self._open = True
        head = {"format": FORMAT, "robot": robot, "source": source,
                "started": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime(self.started))}
        head |= {k: v if isinstance(v, str) else json.dumps(v, sort_keys=True) for k, v in (meta or {}).items()}
        self._out.add_metadata("olivaw", head)
        if scene is not None:
            self._out.add_attachment(self._ns(0), self._ns(0), "scene", "application/json",
                                     json.dumps(scene, separators=(",", ":")).encode())

    def __enter__(self) -> RunWriter:
        return self

    def __exit__(self, kind: object, *_: object) -> None:
        self.close(ended="error" if kind else "ok")

    def _ns(self, t: float) -> int:
        return round((self.started + t) * 1e9)

    def _channel(self, topic: str, schema: dict[str, Any]) -> int:
        if topic not in self._channels:
            sid = self._out.register_schema(topic.strip("/"), "jsonschema", json.dumps(schema).encode())
            self._channels[topic] = self._out.register_channel(topic, "json", sid)
            self._seq[topic] = 0
        return self._channels[topic]

    def _add(self, topic: str, schema: dict[str, Any], t: float, body: dict[str, Any], arrived: float | None) -> None:
        cid = self._channel(topic, schema)
        self._out.add_message(cid, self._ns(t if arrived is None else arrived),
                              json.dumps(body, separators=(",", ":")).encode(), self._ns(t), self._seq[topic])
        self._seq[topic] += 1
        self._last = max(self._last, t)

    def declare(self, group: str, units: Mapping[str, str | None]) -> None:
        """Fix the fields of a group and their units. `write` does it by itself for contract signals."""
        if group in ("events", "poses"):
            raise ValueError(f"{group} is a reserved name")
        props: dict[str, Any] = {"t": {"type": "number", "unit": "s"}}
        for name, unit in units.items():
            props[name] = {"type": ["number", "null"], "unit": unit_of(f"{group}.{name}", unit)}
        self._fields[group] = tuple(units)
        self._channel(f"/{group}", {"type": "object", "properties": props})

    def write(self, group: str, t: float, values: Mapping[str, float], arrived: float | None = None) -> None:
        """One sample of a group at robot time `t`. `arrived` is when this computer got it, same origin."""
        if group not in self._fields:
            self.declare(group, dict.fromkeys(values))
        fields = self._fields[group]
        if len(values) != len(fields) or any(k not in values for k in fields):
            raise ValueError(f"{group} has the fields {fields}, got {tuple(values)}")
        self._add(f"/{group}", {}, t, {"t": round(t, 6)} | {k: _num(values[k]) for k in fields}, arrived)

    def event(self, t: float, text: str, level: str = "info", arrived: float | None = None) -> None:
        """Something that happened: a mode change, a push, a fault, a line of the robot's own log."""
        if level not in LEVELS:
            raise ValueError(f"level must be one of {LEVELS}")
        self._add("/events", _EVENTS, t, {"t": round(t, 6), "level": level, "text": text}, arrived)

    def poses(self, t: float, flat: Iterable[float]) -> None:
        """Where every body of the scene is: 7 numbers each, metres and a unit quaternion (w first)."""
        self._add("/poses", _POSES, t, {"t": round(t, 6), "p": [round(float(v), 5) for v in flat]}, None)

    def flush(self) -> None:
        """Push everything to the disk. The recorder calls it every second or so."""
        self._out.flush()
        self._file.flush()

    def close(self, ended: str = "ok", **meta: Any) -> None:
        """Write the end record and the index. Safe to call twice."""
        if not self._open:
            return
        self._open = False
        tail = {"ended": ended, "duration_s": f"{self._last:.3f}"}
        self._out.add_metadata("end", tail | {k: str(v) for k, v in meta.items()})
        self._out.finish()
        self._file.close()


@dataclass
class Group:
    """One topic as arrays. `t` is the robot's clock, `arrived` this computer's, both from the start."""

    t: np.ndarray
    arrived: np.ndarray
    data: dict[str, np.ndarray]
    units: dict[str, str]


@dataclass
class Run:
    """A run read back into memory."""

    path: Path
    meta: dict[str, str]
    end: dict[str, str]
    groups: dict[str, Group]
    events: list[dict[str, Any]] = field(default_factory=list)
    scene: dict[str, Any] | None = None
    poses_t: np.ndarray = field(default_factory=lambda: np.zeros(0))
    poses: np.ndarray = field(default_factory=lambda: np.zeros((0, 0)))
    complete: bool = True   # False: the file has no end, the recording was cut

    @property
    def robot(self) -> str:
        return self.meta["robot"]

    @property
    def source(self) -> str:
        return self.meta["source"]

    @property
    def duration(self) -> float:
        ends = [g.t[-1] for g in self.groups.values() if len(g.t)]
        return float(max(ends)) if ends else 0.0

    def signals(self) -> list[str]:
        """Every `group.field` of the run."""
        return [f"{g}.{f}" for g, grp in self.groups.items() for f in grp.data]

    def has(self, signal: str) -> bool:
        group, _, name = signal.partition(".")
        return group in self.groups and name in self.groups[group].data

    def get(self, signal: str) -> tuple[np.ndarray, np.ndarray]:
        """(t, values) of one signal."""
        group, _, name = signal.partition(".")
        try:
            return self.groups[group].t, self.groups[group].data[name]
        except KeyError:
            raise KeyError(f"{self.path.name} has no signal {signal}; it has {', '.join(self.signals())}") from None

    def unit(self, signal: str) -> str:
        group, _, name = signal.partition(".")
        return self.groups[group].units[name]

    def at(self, signal: str, times: np.ndarray) -> np.ndarray:
        """The signal at other times, linear between samples, NaN outside the run."""
        t, v = self.get(signal)
        good = np.isfinite(v)
        if good.sum() < 2:
            return np.full(len(times), np.nan)
        return np.interp(times, t[good], v[good], left=np.nan, right=np.nan)


def read(path: Path | str) -> Run:
    """Load a run. A file that was cut (power lost, program killed) gives everything up to the cut."""
    path = Path(path)
    schemas: dict[int, Schema] = {}
    channels: dict[int, Channel] = {}
    rows: dict[str, list[tuple[int, dict[str, Any]]]] = {}
    units: dict[str, dict[str, str]] = {}
    meta: dict[str, str] = {}
    end: dict[str, str] = {}
    scene = None
    complete = True
    with path.open("rb") as f:
        try:
            for r in StreamReader(f).records:
                if isinstance(r, Message):
                    topic = channels[r.channel_id].topic
                    rows.setdefault(topic, []).append((r.log_time, json.loads(r.data)))
                elif isinstance(r, Channel):
                    channels[r.id] = r
                    props = json.loads(schemas[r.schema_id].data)["properties"]
                    units[r.topic] = {k: str(p.get("unit", "")) for k, p in props.items() if k != "t"}
                    rows.setdefault(r.topic, [])
                elif isinstance(r, Schema):
                    schemas[r.id] = r
                elif isinstance(r, Metadata):
                    (meta if r.name == "olivaw" else end).update(r.metadata)
                elif isinstance(r, Attachment) and r.name == "scene":
                    scene = json.loads(r.data)
        except (McapError, struct.error, zstandard.ZstdError, EOFError, ValueError, OSError):
            complete = False
    if "robot" not in meta:
        raise ValueError(f"{path} is not an Olivaw run")
    run = Run(path, meta, end, {}, scene=scene, complete=complete and bool(end))
    t0 = _epoch(rows)
    for topic, items in rows.items():
        name = topic.strip("/")
        if name == "events":
            run.events = [b for _, b in items]
        elif name == "poses":
            run.poses_t = np.array([b["t"] for _, b in items])
            run.poses = np.array([b["p"] for _, b in items])
        else:
            data = {k: np.array([np.nan if b[k] is None else b[k] for _, b in items], dtype=float)
                    for k in units[topic]}
            run.groups[name] = Group(np.array([b["t"] for _, b in items], dtype=float),
                                     np.array([(ns - t0) / 1e9 for ns, _ in items]), data, units[topic])
    return run


def _epoch(rows: dict[str, list[tuple[int, dict[str, Any]]]]) -> int:
    """The run's zero on this computer's clock: the smallest (arrival - robot time) seen."""
    gaps = [ns - round(b["t"] * 1e9) for items in rows.values() for ns, b in items]
    return min(gaps) if gaps else 0
