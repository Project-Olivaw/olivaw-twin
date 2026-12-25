"""The rover's `odom_raw` messages to samples: raw encoder counts and the gyro's yaw, ten times a second.

    {"t_ms": 1200, "counts": [fl, rl, fr, rr], "gyro_yaw_e4rad": 31416}

They come over MQTT, one object per line when saved as olivaw-rover/docs/05 says:

    mosquitto_sub -h <broker> -t olivaw/rover-01/odom_raw > square.jsonl

`Recorder(FileSource("square.jsonl"), "square.mcap", "rover", read_line)` makes a run of such a file.
The yaw of the wheels is worked out here with the drawing's sizes and the calibration in params.toml.
"""

from __future__ import annotations

import json
import math
from functools import cache

from ...sim.params import Params
from ...wire import Sample

WHEELS = ("fl", "rl", "fr", "rr")


@cache
def _geometry() -> tuple[float, float, float]:
    """Radians per count, and metres of rim per radian over the effective track, left and right."""
    hw = Params.load("rover").hardware
    motor, cal = hw["motor"], hw["calibration"]
    track = hw["drive"]["track_mm"] * cal["track_factor"]
    radius = hw["drive"]["wheel_diameter_mm"] / 2
    return (2 * math.pi / (4 * motor["encoder_ppr_motor"] * motor["gear_ratio"]),
            radius * cal["wheel_scale_left"] / track, radius * cal["wheel_scale_right"] / track)


def read_line(text: str) -> list[Sample] | None:
    """One message, or None for any other line."""
    try:
        said = json.loads(text)
        t, counts, gyro = said["t_ms"] / 1000, [int(c) for c in said["counts"]], said["gyro_yaw_e4rad"] / 1e4
        fl, rl, fr, rr = counts
    except (ValueError, KeyError, TypeError):
        return None
    per_count, left, right = _geometry()
    yaw = ((fr + rr) / 2 * right - (fl + rl) / 2 * left) * per_count
    return [Sample("group", t, "wheel", {f"angle_{w}": c * per_count for w, c in zip(WHEELS, counts, strict=True)},
                   {f"angle_{w}": "rad" for w in WHEELS}),
            Sample("group", t, "odom", {"yaw": yaw, "yaw_gyro": gyro}, {"yaw": "rad", "yaw_gyro": "rad"})]
