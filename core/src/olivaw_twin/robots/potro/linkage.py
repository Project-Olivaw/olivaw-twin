"""One Jansen leg on paper: where its joints are for a crank angle. Same solution as potro/sim/linkage.py,
in metres, kept here so that the physics can be checked against it."""

from __future__ import annotations

import math
from typing import Any

Point = tuple[float, float]


def _meet(p0: Point, r0: float, p1: Point, r1: float, side: int) -> Point:
    dx, dz = p1[0] - p0[0], p1[1] - p0[1]
    dist = math.hypot(dx, dz)
    if dist > r0 + r1 or dist < abs(r0 - r1):
        raise ValueError("the linkage cannot close")
    along = (r0 * r0 - r1 * r1 + dist * dist) / (2 * dist)
    off = math.sqrt(max(r0 * r0 - along * along, 0.0))
    ux, uz = dx / dist, dz / dist
    return p0[0] + along * ux - side * off * uz, p0[1] + along * uz + side * off * ux


def solve(linkage: dict[str, Any], angle: float) -> dict[str, Point]:
    """Joints O A B C D E F G in the leg frame (fixed pivot at -x, z up), metres. `angle` in rad."""
    k = {n: linkage[n] * linkage["scale_mm_per_unit"] / 1000 for n in "almjkbdecfgih"}
    a = (k["m"] * math.cos(angle), k["m"] * math.sin(angle))
    b = (-k["a"], -k["l"])
    c = _meet(a, k["j"], b, k["b"], -1)
    e = _meet(a, k["k"], b, k["c"], +1)
    d = _meet(b, k["d"], c, k["e"], +1)
    f = _meet(d, k["f"], e, k["g"], -1)
    g = _meet(e, k["i"], f, k["h"], +1)
    return {"O": (0.0, 0.0), "A": a, "B": b, "C": c, "D": d, "E": e, "F": f, "G": g}
