"""What happens to the robot: the floor, the commands, the pushes. The same description serves the
bench: a scenario that cannot be repeated with a board, some books and a tape measure is of no use
for a comparison."""

from __future__ import annotations

import math
from collections.abc import Mapping
from dataclasses import asdict, dataclass, replace
from typing import Any, ClassVar

import numpy as np


@dataclass(frozen=True)
class Push:
    """A force on the body for a moment, world axes, newtons and seconds."""

    t: float
    seconds: float
    force: tuple[float, float, float]
    at_mm: tuple[float, float, float] | None = None     # where it touches, from the body's origin; None: its centre of mass


@dataclass(frozen=True)
class Scenario:
    """One test."""

    name: str
    seconds: float = 8.0
    commands: tuple[tuple[float, Mapping[str, float]], ...] = ()    # (from t, command)
    ground: str = "flat"                    # flat, ramp, step or rough
    ramp_deg: float = 0.0
    step_mm: float = 0.0
    rough_mm: float = 0.0
    start_m: float = 0.25                   # where the ramp, the step or the rough part starts
    friction: float | None = None           # None: the robot's own number
    pushes: tuple[Push, ...] = ()
    payload_g: float = 0.0
    payload_mm: tuple[float, float, float] = (0.0, 0.0, 40.0)
    noise: bool = True
    # what stays when a run is repeated with its own commands: where it was, not what was done to it
    PLACE: ClassVar[tuple[str, ...]] = ("ground", "ramp_deg", "step_mm", "rough_mm", "start_m", "friction", "payload_g")

    def command(self, t: float) -> dict[str, float]:
        """The command in force at `t`."""
        now: Mapping[str, float] = {}
        for start, cmd in self.commands:
            if t + 1e-9 >= start:
                now = cmd
        return dict(now)

    def with_(self, **changes: Any) -> Scenario:
        """A copy with some fields changed."""
        return replace(self, **changes)

    def describe(self) -> dict[str, Any]:
        """For the run's metadata."""
        return asdict(self)

    def floor(self, friction: float, seed: int = 0) -> str:
        """The floor as MJCF geoms. Everything the robot walks on is a geom called floor*."""
        mu = f'friction="{friction if self.friction is None else self.friction:.4f} 0.005 0.0001"'
        tail = f'{mu} contype="1" conaffinity="2" group="0" material="floor"'
        out = [f'<geom name="floor" type="plane" size="6 3 0.1" {tail}/>']
        if self.ground == "ramp":
            a, length = math.radians(self.ramp_deg), 1.5
            x = self.start_m + math.cos(a) * length / 2 + math.sin(a) * 0.01
            z = math.sin(a) * length / 2 - math.cos(a) * 0.01
            out.append(f'<geom name="floor_ramp" type="box" size="{length / 2} 0.4 0.01" pos="{x:.5f} 0 {z:.5f}" '
                       f'euler="0 {-a:.6f} 0" {tail}/>')
        elif self.ground == "step":
            h = self.step_mm / 1000
            out.append(f'<geom name="floor_step" type="box" size="1 0.4 {h / 2:.5f}" '
                       f'pos="{self.start_m + 1:.4f} 0 {h / 2:.5f}" {tail}/>')
        elif self.ground == "rough":
            rng, tile, i = np.random.default_rng(seed), 0.04, 0
            for ix in range(30):
                for iy in range(-6, 6):
                    h = float(rng.uniform(0.0, self.rough_mm)) / 1000 + 1e-4
                    out.append(f'<geom name="floor_tile{i}" type="box" size="{tile / 2} {tile / 2} {h / 2:.5f}" '
                               f'pos="{self.start_m + (ix + 0.5) * tile:.4f} {(iy + 0.5) * tile:.4f} {h / 2:.5f}" {tail}/>')
                    i += 1
        elif self.ground != "flat":
            raise ValueError(f"ground must be flat, ramp, step or rough, not {self.ground}")
        return "\n    ".join(out)


def _go(**cmd: float) -> tuple[tuple[float, Mapping[str, float]], ...]:
    return ((0.5, cmd),)


# Commands are in fractions of full stick here; each robot turns `drive` and `turn` into its own command.
LIBRARY: dict[str, Scenario] = {s.name: s for s in (
    Scenario("stand", 3.0),
    Scenario("flat", 8.0, _go(drive=1.0)),
    Scenario("start-stop", 8.0, ((0.5, {"drive": 1.0}), (3.0, {"drive": 0.0}), (4.5, {"drive": -1.0}), (7.0, {"drive": 0.0}))),
    Scenario("turn", 8.0, _go(drive=0.5, turn=0.5)),
    Scenario("ramp", 8.0, _go(drive=1.0), ground="ramp", ramp_deg=5.0),
    Scenario("step", 8.0, _go(drive=1.0), ground="step", step_mm=5.0),
    Scenario("rough", 8.0, _go(drive=1.0), ground="rough", rough_mm=5.0),
    Scenario("slippery", 8.0, _go(drive=1.0), friction=0.25),
    Scenario("push", 6.0, _go(drive=1.0), pushes=(Push(3.0, 0.1, (0.0, 3.0, 0.0)),)),
    Scenario("load", 8.0, _go(drive=1.0), payload_g=200.0),
)}
