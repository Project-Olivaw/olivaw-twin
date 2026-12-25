"""One folder per robot: `hardware.toml` (copied from its repo), `sim.toml` and `model.py` with class Model."""

from __future__ import annotations

import importlib
import importlib.util
import subprocess
from collections.abc import Callable
from dataclasses import dataclass
from pathlib import Path
from typing import TYPE_CHECKING, Any

if TYPE_CHECKING:
    from ..links.dialect import Dialect
    from ..sim.robot import Robot
    from ..sim.scenario import Scenario

# where each robot's numbers live, next to this repo. `twin sync` copies them.
SOURCES = {
    "potro": "potro/hardware/params.toml",
    "zancudo": "zancudo/hardware/params.toml",
    "lazaro": "lazaro/hardware/params.toml",
    "drone": "olivaw-drone/hardware/params.toml",
    "minidrone": "olivaw-minidrone/hardware/params.toml",
    "estel": "estel/hardware/params.toml",
    "rover": "olivaw-rover/hardware/params.toml",
}


@dataclass(frozen=True)
class Printed:
    """A file that a robot's own repo prints: `command`, run in `folder`, which is next to this repo."""

    folder: str
    command: tuple[str, ...]


# What else a robot takes from its repo, by the name of the copy: a path, or a program that prints it.
MORE: dict[str, dict[str, str | Printed]] = {
    "zancudo": {"model.xml": Printed("zancudo/sim", ("uv", "run", "zancudo", "model", "--print"))},
    "lazaro": {"model.xml": Printed("lazaro/sim", (
        "uv", "run", "python", "-c", "from lazaro_sim.model import build_mjcf; print(build_mjcf(), end='')"))},
    "drone": {f"{n}.json": f"olivaw-drone/fixtures/{n}.json" for n in ("mixer", "proto")},
    "minidrone": {f"{n}.json": f"olivaw-minidrone/fixtures/{n}.json" for n in ("mixer", "proto")},
}


def copies() -> dict[str, dict[str, str | Printed]]:
    """Every file `twin sync` keeps fresh, by robot and name."""
    names = [*SOURCES, *(n for n in MORE if n not in SOURCES)]
    return {n: ({"hardware.toml": SOURCES[n]} if n in SOURCES else {}) | MORE.get(n, {}) for n in names}


def fetch(source: str | Printed, root: Path) -> bytes | None:
    """The file as the robot's repo has it now, or None if that repo is not in `root`."""
    if isinstance(source, str):
        path = root / source
        return path.read_bytes() if path.is_file() else None
    if not (root / source.folder).is_dir():
        return None
    done = subprocess.run(source.command, cwd=root / source.folder, capture_output=True)
    if done.returncode or not done.stdout:
        last = done.stderr.decode(errors="replace").strip().split("\n")[-1]
        raise ValueError(f"`{' '.join(source.command)}` failed in {source.folder}: {last}")
    return done.stdout


def scenarios(name: str) -> dict[str, Scenario]:
    """The scenarios a robot can run: the shared ones, and its own if it has a `scenarios.py`."""
    from ..sim.scenario import LIBRARY

    if not (Path(__file__).parent / name / "scenarios.py").is_file():
        return LIBRARY
    return LIBRARY | importlib.import_module(f"olivaw_twin.robots.{name}.scenarios").OWN


def load(name: str) -> type[Robot]:
    """The model class of a robot."""
    return importlib.import_module(f"olivaw_twin.robots.{name}.model").Model


def dialect(name: str) -> Dialect | None:
    """How to read a robot whose firmware sends binary frames of its own, or None: it speaks the wire."""
    if importlib.util.find_spec(f"olivaw_twin.robots.{name}.reader") is None:
        return None
    make = getattr(importlib.import_module(f"olivaw_twin.robots.{name}.reader"), "frames", None)
    return make() if make else None


def adapter(name: str) -> Callable[[str], Any]:
    """The reader of a robot whose firmware prints text instead of frames."""
    if importlib.util.find_spec(f"olivaw_twin.robots.{name}.reader") is None:
        raise ValueError(f"{name} has no text reader: leave out --text")
    return importlib.import_module(f"olivaw_twin.robots.{name}.reader").read_line
