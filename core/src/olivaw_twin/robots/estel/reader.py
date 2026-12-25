"""ESTEL's serial log, `log on` in its console, to samples: `twin record estel --text`.

    t_ms,complementary_rad,kalman_rad,ekf_rad,rate_rad_s,wheel_m_s,accel_m_s2,mode
    12345,-0.00571,-0.00566,-0.00570,0.0012,0.0004,0.012,balancing

The signals have the names the simulation gives them, so both runs can be laid on each other. The
filters' tilt is what the robot believes: only a camera says what it really was.
"""

from __future__ import annotations

from functools import cache

from ...sim.params import Params
from ...wire import Sample

COLUMNS = 8
EST = {"pitch": "rad", "pitch_rate": "rad/s", "vx": "m/s", "pitch_complementary": "rad", "pitch_kalman": "rad"}


@cache
def _wheel_radius() -> float:
    return Params.load("estel").hardware["wheel"]["diameter_mm"] / 2000


def read_line(text: str) -> list[Sample] | None:
    """One row of the log. None for anything else: the header, the flash of the LED, an answer of the console."""
    part = text.strip().split(",")
    if len(part) != COLUMNS:
        return None
    try:
        t = int(part[0]) / 1000
        comp, kalman, ekf, rate, wheel, accel = (float(x) for x in part[1:7])
    except ValueError:
        return None
    vx = wheel + _wheel_radius() * rate         # the wheels turn against the body, and the body turns too
    return [Sample("group", t, "est", dict(zip(EST, (ekf, rate, vx, comp, kalman), strict=True)), EST),
            Sample("group", t, "cmd", {"accel": accel}, {"accel": "m/s2"})]
