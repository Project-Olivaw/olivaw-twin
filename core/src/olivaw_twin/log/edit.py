"""Cutting, filtering and joining runs. The originals are never changed: every edit is a new file."""

from __future__ import annotations

import csv
import json
from collections.abc import Callable, Iterable
from pathlib import Path

import numpy as np

from .run import Run, RunWriter

_OWN = ("format", "robot", "source", "started")


def write(run: Run, out: Path | str, keep: Callable[[str], bool] = lambda _: True, start: float = 0.0,
          end: float = float("inf"), source: str | None = None, **meta: str) -> Path:
    """A copy of a run with some signals, between two times. Time starts at zero again."""
    rest = {k: v for k, v in run.meta.items() if k not in _OWN}
    inside = lambda t: (t >= start) & (t <= end)        # noqa: E731
    with RunWriter(out, run.robot, source or run.source, scene=run.scene, meta=rest | {"made_from": run.path.name} | meta) as w:
        rows: list[tuple[float, Callable[[], None]]] = []
        for name, g in run.groups.items():
            fields = [f for f in g.data if keep(f"{name}.{f}")]
            if not fields:
                continue
            w.declare(name, {f: g.units[f] for f in fields})
            for i in np.nonzero(inside(g.t))[0]:
                t = float(g.t[i]) - start
                rows.append((t, lambda n=name, t=t, i=i, g=g, fs=fields:
                             w.write(n, t, {f: g.data[f][i] for f in fs}, arrived=float(g.arrived[i]) - start)))
        for e in run.events:
            if inside(e["t"]):
                rows.append((e["t"] - start, lambda e=e: w.event(e["t"] - start, e["text"], e["level"])))
        for i in np.nonzero(inside(run.poses_t))[0]:
            rows.append((float(run.poses_t[i]) - start, lambda i=i: w.poses(run.poses_t[i] - start, run.poses[i])))
        for _, go in sorted(rows, key=lambda r: r[0]):
            go()
    return Path(out)


def merge(main: Run, other: Run, lag: float, out: Path | str) -> Path:
    """Add to `main` the groups that only `other` has, moved by `lag` seconds: a camera track, a power meter."""
    rest = {k: v for k, v in main.meta.items() if k not in _OWN}
    with RunWriter(out, main.robot, main.source, scene=main.scene or other.scene,
                   meta=rest | {"made_from": f"{main.path.name} + {other.path.name}", "merge_lag_s": f"{lag:.3f}"}) as w:
        rows = []
        for run, shift, names in ((main, 0.0, list(main.groups)), (other, lag, [g for g in other.groups if g not in main.groups])):
            for name in names:
                g = run.groups[name]
                w.declare(name, g.units)
                rows += [(float(t) + shift, name, g, i) for i, t in enumerate(g.t) if t + shift >= 0]
        for t, name, g, i in sorted(rows, key=lambda r: r[0]):
            w.write(name, t, {f: g.data[f][i] for f in g.data})
        for e in main.events:
            w.event(e["t"], e["text"], e["level"])
    return Path(out)


def to_csv(run: Run, out: Path | str, hz: float = 100.0, signals: Iterable[str] | None = None) -> Path:
    """One table with a common clock, for a spreadsheet."""
    names = list(signals or run.signals())
    t = np.arange(0.0, run.duration, 1 / hz)
    cols = [run.at(s, t) for s in names]
    with Path(out).open("w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t [s]"] + [f"{s} [{run.unit(s)}]" for s in names])
        for i, ti in enumerate(t):
            w.writerow([f"{ti:.4f}"] + ["" if np.isnan(c[i]) else f"{c[i]:.6g}" for c in cols])
    return Path(out)


def from_lines(path: Path | str, out: Path | str) -> Path:
    """Read the text form of a run: a program that cannot write MCAP prints these lines instead.

    First line: {"olivaw": 1, "robot": "...", "source": "sim", "units": {"group": {"field": "unit or null"}},
    "scene": {...}, "meta": {...}} (scene, meta and units of contract signals are optional). Then one line per
    sample, {"g": "imu", "t": 0.01, "v": {"ax": 0.1}}, per event, {"e": "text", "t": 1.0, "level": "warn"}, or
    per pose, {"p": [...], "t": 0.02}.
    """
    with Path(path).open() as f:
        head = json.loads(f.readline())
        if head.get("olivaw") != 1:
            raise ValueError(f"{path} does not start with an Olivaw header line")
        with RunWriter(out, head["robot"], head["source"], scene=head.get("scene"), meta=head.get("meta")) as w:
            for group, units in head.get("units", {}).items():
                w.declare(group, units)
            for n, line in enumerate(f, 2):
                if not line.strip():
                    continue
                try:
                    r = json.loads(line)
                    if "g" in r:
                        w.write(r["g"], r["t"], {k: np.nan if v is None else v for k, v in r["v"].items()})
                    elif "e" in r:
                        w.event(r["t"], r["e"], r.get("level", "info"))
                    else:
                        w.poses(r["t"], r["p"])
                except (KeyError, ValueError) as err:
                    raise ValueError(f"{path}, line {n}: {err}") from None
    return Path(out)
