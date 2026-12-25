"""Turns what arrives into a run on disk, and tells whoever is watching live."""

from __future__ import annotations

import itertools
import time
from collections.abc import Callable
from pathlib import Path
from typing import Any

import numpy as np

from ..log import RunWriter, unit_of
from ..sim.scenario import Scenario
from ..sim.sensors import Tilt
from ..wire import Device, Sample, describe, ping
from .dialect import Dialect
from .source import Source

# A line of text from firmware that does not speak the wire yet, to samples (or None: it is just a log line).
Adapter = Callable[[str], "list[Sample] | None"]
Listener = Callable[[dict[str, Any]], None]


class Recorder:
    """One robot, one file. The file is opened when the robot has said who it is."""

    def __init__(self, source: Source, out: Path | str, robot: str | None = None, adapter: Adapter | None = None,
                 listener: Listener | None = None, note: str = "", scene: dict[str, Any] | None = None,
                 dialect: Dialect | None = None, scenario: Scenario | None = None) -> None:
        self.source, self.out, self.adapter, self.listener = source, Path(out), adapter, listener
        self.dialect = dialect                  # a firmware with binary frames of its own
        self.device = Device()
        self.robot = robot
        self.note = note
        self.scenario = scenario                # which of the robot's tests this is, for a later replay
        self.scene = scene
        self.writer: RunWriter | None = None
        self.samples = 0
        self.refused: dict[str, str] = {}       # groups whose units are wrong: said once, never written
        self.rtt: float | None = None
        self._tilt: Tilt | None = None          # only for a robot that sends its IMU and no estimate of its own
        self._tilt_t = 0.0
        self._t0: float | None = None           # robot clock at the start of the run
        self._host0 = 0.0
        self._last = 0.0
        self._resume = 0.0                      # run time at which the robot's clock last started
        self._tokens = itertools.count(1)
        self._sent: dict[int, float] = {}
        self._next_ping = self._next_flush = 0.0

    # ---- the loop

    def step(self) -> int:
        """Take what has arrived. Returns how many samples were written."""
        before = self.samples
        for now, kind, data in self.source.read():
            if kind == "frame":
                assert isinstance(data, bytes)
                if self.dialect:
                    for s in self.dialect.read_frame(data):
                        self._take(s, now)
                    self.device.lost = self.dialect.lost
                    continue
                got = self.device.decode(data)
                if got:
                    self._take(got, now)
            else:
                assert isinstance(data, str)
                self._line(data, now)
        now = time.monotonic()
        if now >= self._next_ping:
            self._next_ping = now + 1.0
            if self.dialect:
                question = self.dialect.poll()
                if question:
                    self.source.send(question)
            elif self.adapter is None:      # firmware that prints text would take a frame for typed rubbish
                token = next(self._tokens)
                self._sent = {token: now} | dict(itertools.islice(self._sent.items(), 4))
                self.source.send(ping(token))
                if not self.device.described():
                    self.source.send(describe())
        if self.writer and now >= self._next_flush:
            self._next_flush = now + 1.0
            self.writer.flush()
        return self.samples - before

    def _ready(self) -> bool:
        if self.writer is None:
            name = self.robot or self.device.name
            if not name:
                return False
            meta: dict[str, Any] = {k: v for k, v in (("note", self.note), ("firmware", self.device.firmware)) if v}
            meta["link"] = self.source.where.split("/")[-1]
            if self.scenario:
                meta["scenario"] = {"name": self.scenario.name} | {k: getattr(self.scenario, k) for k in self.scenario.PLACE}
            self.writer = RunWriter(self.out, name, "real", scene=self.scene, meta=meta)
            self._tell({"kind": "start", "robot": name, "path": self.out.name})
        return True

    def _line(self, text: str, now: float) -> None:
        samples = self.adapter(text) if self.adapter else None
        if samples is not None:
            for s in samples:
                self._take(s, now)
        elif self._ready() and self.writer:
            t = max(self._last, now - self._host0) if self._t0 is not None else 0.0
            self.writer.event(t, text)
            self._tell({"kind": "event", "t": t, "level": "info", "text": text})

    def _take(self, s: Sample, now: float) -> None:
        if s.kind == "hello":
            if s.text == "rebooted" and self._t0 is not None and self.writer:
                # the robot's clock went back to zero: carry on from the time that has really passed
                elapsed = max(now - self._host0, self._last + 1e-3)
                self._t0, self._resume = None, elapsed
                self.writer.event(elapsed, "the robot restarted", "fault")
                self._tell({"kind": "event", "t": elapsed, "level": "fault", "text": "the robot restarted"})
            self._ready()
            return
        if not self._ready() or self.writer is None:
            return
        if s.kind == "pong":
            sent = self._sent.pop(s.token, None)
            if sent is not None and self._t0 is not None:
                self.rtt = now - sent
                at, link = max(0.0, now - self._host0), {"rtt": self.rtt, "lost": self.device.lost}
                self.writer.write("link", at, link)
                self._tell({"kind": "sample", "g": "link", "t": at, "v": link, "u": {n: unit_of(f"link.{n}") for n in link}})
            return
        if self._t0 is None:
            self._t0, self._host0 = s.t - self._resume, now - self._resume
        t, arrived = s.t - self._t0, now - self._host0
        if t < 0:
            return
        self._last = max(self._last, t)
        if s.kind == "event":
            self.writer.event(t, s.text, s.level, arrived)
            self._tell({"kind": "event", "t": t, "level": s.level, "text": s.text})
            return
        if s.group in self.refused:
            return
        try:
            for name, unit in s.units.items():
                unit_of(f"{s.group}.{name}", unit)
            if s.group not in self.writer._fields:
                self.writer.declare(s.group, s.units)
            self.writer.write(s.group, t, s.values, arrived)
        except ValueError as e:
            self.refused[s.group] = str(e)
            self.writer.event(t, f"group {s.group} is not recorded: {e}", "warn")
            self._tell({"kind": "event", "t": t, "level": "warn", "text": str(e)})
            return
        if s.group == "imu":
            self._estimate(t, s.values, arrived)
        self.samples += 1
        self._tell({"kind": "sample", "g": s.group, "t": t, "v": s.values, "u": s.units})

    def _estimate(self, t: float, v: dict[str, float], arrived: float) -> None:
        """Roll and pitch for a robot that does not work them out: the filter the simulator uses, so both compare."""
        names = ("ax", "ay", "az", "gx", "gy", "gz")
        if self.writer is None or self.adapter or self.dialect or not all(n in v for n in names):
            return
        if any(i.group == "est" for g in self.device.items.values() for i in g.values()):
            return
        gap = t - self._tilt_t
        if self._tilt is None or not 0 < gap < 0.2:     # the first one, a restart or a hole: begin from gravity
            self._tilt, gap = Tilt(), 0.01
        self._tilt_t = t
        roll, pitch = self._tilt.update(np.array([v[n] for n in names]), gap)
        self.writer.write("est", t, {"roll": roll, "pitch": pitch}, arrived)
        self._tell({"kind": "sample", "g": "est", "t": t, "v": {"roll": roll, "pitch": pitch},
                    "u": {"roll": "rad", "pitch": "rad"}})

    def _tell(self, message: dict[str, Any]) -> None:
        if self.listener:
            self.listener(message)

    def close(self) -> None:
        """Finish the file. Without a single frame there is no file, and the caller should say so."""
        self.source.close()
        if self.writer:
            ours = {"est": "worked out by the recorder from the imu"} if self._tilt else {}
            self.writer.close("ok", lost=self.device.lost, undescribed=self.device.unknown, **ours)
