"""One folder per robot: `hardware.toml` (copied from its repo), `sim.toml` and `model.py` with class Model."""

from __future__ import annotations

import importlib
import importlib.util
from collections.abc import Callable
from typing import TYPE_CHECKING, Any

if TYPE_CHECKING:
    from ..sim.robot import Robot

# where each robot's numbers live, next to this repo. `twin sync` copies them.
SOURCES = {
    "potro": "potro/hardware/params.toml",
}


def load(name: str) -> type[Robot]:
    """The model class of a robot."""
    return importlib.import_module(f"olivaw_twin.robots.{name}.model").Model


def adapter(name: str) -> Callable[[str], Any]:
    """The reader of a robot whose firmware prints text instead of frames."""
    if importlib.util.find_spec(f"olivaw_twin.robots.{name}.reader") is None:
        raise ValueError(f"{name} has no text reader: leave out --text")
    return importlib.import_module(f"olivaw_twin.robots.{name}.reader").read_line
