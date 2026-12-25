"""Every number of a robot, with where it comes from.

`hardware.toml` is a copy of the robot repo's hardware/params.toml, so that one clone of this repo
can run every simulation. `twin sync` refreshes it, and a test fails when it has gone stale.
`sim.toml` holds what only the simulation needs. Each entry says if it was measured or guessed, and
a calibration may only touch entries that have a range.
"""

from __future__ import annotations

import hashlib
import json
import tomllib
from collections.abc import Mapping
from dataclasses import dataclass, field, replace
from functools import cache
from pathlib import Path
from typing import Any

ROBOTS = Path(__file__).resolve().parents[1] / "robots"
STATUS = ("measured", "fitted", "datasheet", "quoted", "estimated")


@dataclass(frozen=True)
class Param:
    """One number and its history."""

    value: float
    unit: str
    status: str
    source: str
    range: tuple[float, float] | None = None


def robots() -> list[str]:
    """Every robot with a model here."""
    return sorted(p.parent.name for p in ROBOTS.glob("*/sim.toml"))


@cache
def _load(robot: str) -> tuple[dict[str, Any], dict[str, Param]]:
    folder = ROBOTS / robot
    if not (folder / "sim.toml").exists():
        raise SystemExit(f"no robot called {robot}; there is: {', '.join(robots())}")
    hardware = tomllib.loads((folder / "hardware.toml").read_text()) if (folder / "hardware.toml").exists() else {}
    table: dict[str, Param] = {}
    for name, e in tomllib.loads((folder / "sim.toml").read_text()).items():
        lo_hi = e.get("range")
        p = Param(float(e["value"]), e["unit"], e["status"], e["source"], tuple(lo_hi) if lo_hi else None)
        if p.status not in STATUS or not p.source:
            raise ValueError(f"{robot}/sim.toml: {name} needs a status ({', '.join(STATUS)}) and a source")
        if p.range and not p.range[0] <= p.value <= p.range[1]:
            raise ValueError(f"{robot}/sim.toml: {name} = {p.value} is outside its own range {p.range}")
        table[name] = p
    return hardware, table


@dataclass(frozen=True)
class Params:
    """The numbers one simulation runs with."""

    robot: str
    hardware: dict[str, Any]
    table: dict[str, Param]
    changed: dict[str, float] = field(default_factory=dict)

    @classmethod
    def load(cls, robot: str, changes: Mapping[str, float] | None = None) -> Params:
        hardware, table = _load(robot)
        return cls(robot, hardware, table).change(changes or {})

    def change(self, changes: Mapping[str, float]) -> Params:
        """The same robot with some numbers changed, for a what-if or a calibration."""
        unknown = [k for k in changes if k not in self.table]
        if unknown:
            raise KeyError(f"{self.robot} has no parameter {', '.join(unknown)}; it has {', '.join(self.table)}")
        return replace(self, changed=self.changed | {k: float(v) for k, v in changes.items()})

    def __getitem__(self, name: str) -> float:
        return self.changed.get(name, self.table[name].value)

    def tunable(self) -> dict[str, tuple[float, float]]:
        """What a calibration may change."""
        return {k: p.range for k, p in self.table.items() if p.range}

    def unproven(self) -> list[str]:
        """Numbers nobody has measured on this robot."""
        return [k for k, p in self.table.items() if p.status not in ("measured", "fitted")]

    def values(self) -> dict[str, float]:
        """Everything in sim.toml, with the changes applied."""
        return {k: self[k] for k in self.table}

    def digest(self) -> str:
        """A short name for this exact set of numbers. Two runs with the same digest used the same robot."""
        text = json.dumps([self.hardware, self.values()], sort_keys=True, default=str)
        return hashlib.sha256(text.encode()).hexdigest()[:12]
