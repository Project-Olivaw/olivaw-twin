"""The loop: policy at the control rate, actuators at the physics rate, log at the log rate."""

from __future__ import annotations

import math
from collections.abc import Callable, Mapping
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import mujoco
import numpy as np

from .. import robots as registry
from ..log import RunWriter
from .params import Params
from .robot import Robot
from .scenario import Scenario

POSE_HZ = 50
# (t, observation) -> command. A schedule, a hand-written gait, a controller or a trained network.
Policy = Callable[[float, dict[str, float]], dict[str, float]]


@dataclass
class Result:
    """What came out, in numbers. `log` holds every signal as arrays, whether or not a file was written."""

    robot: str
    scenario: str
    seconds: float
    fell: bool
    metrics: dict[str, float]
    log: dict[str, np.ndarray] = field(repr=False, default_factory=dict)
    path: Path | None = None

    def t(self, signal: str) -> np.ndarray:
        return self.log[f"{signal.partition('.')[0]}.t"]


def simulate(robot: str, scenario: Scenario, *, policy: Policy | None = None, params: Params | None = None,
             seed: int = 0, out: Path | str | None = None, stop_on_fall: bool = True,
             on_start: Callable[[Robot], None] | None = None, meta: Mapping[str, Any] | None = None) -> Result:
    """Run one scenario. With `out`, write the run to disk as well."""
    params = params or Params.load(robot)
    r = registry.load(robot)(params, scenario, seed)
    if on_start:
        on_start(r)
    steps = round(scenario.seconds / r.timestep)
    every_ctl, every_log = (round(1 / (hz * r.timestep)) for hz in (r.control_hz, r.log_hz))
    every_pose = round(1 / (POSE_HZ * r.timestep))
    rows: dict[str, list[list[float]]] = {}
    names: dict[str, tuple[str, ...]] = {}
    writer = None
    if out is not None:
        writer = RunWriter(out, robot, "sim", scene=r.scene(), meta=dict(meta or {}) | {
            "scenario": scenario.describe(), "seed": seed, "params": params.values(), "changed": params.changed,
            "digest": params.digest(), "unproven": params.unproven(), "mujoco": mujoco.__version__})

    def record() -> None:
        push = r.d.xfrc_applied[r.body, :3]
        groups = {"truth": r.truth(), **r.sense(1 / r.log_hz), **r.groups()}
        if scenario.pushes:
            groups["push"] = dict(zip(("fx", "fy", "fz"), push.tolist(), strict=True))
        for g, values in groups.items():
            names.setdefault(g, tuple(values))
            rows.setdefault(g, []).append([r.t, *values.values()])
            if writer:
                writer.write(g, r.t, values)

    fell = over = False
    try:
        for i in range(steps + 1):
            if i % every_ctl == 0:
                obs = r.observe() if policy else {}
                r.control(policy(r.t, obs) if policy else scenario.command(r.t))
                for text, level in r.events():
                    if writer:
                        writer.event(r.t, text, level)
                if not fell and r.fallen():
                    fell = True
                    if writer:
                        writer.event(r.t, "fell over", "fault")
                    over = stop_on_fall
            # after the control: the command in the log is the one in force from this moment, so a replay is not a step late
            if i % every_log == 0:
                record()
            if writer and i % every_pose == 0:
                writer.poses(r.t, r.poses())
            if over:
                break
            r.push()
            if writer and scenario.pushes and i % every_ctl == 0:
                for p in scenario.pushes:
                    if p.t <= r.t < p.t + 1 / r.control_hz:
                        writer.event(r.t, f"push {p.force} N for {p.seconds} s")
            r.actuate()
            mujoco.mj_step(r.m, r.d)
            if not math.isfinite(float(r.d.qpos[0])) or r.d.warning[mujoco.mjtWarning.mjWARN_BADQACC].number:
                raise FloatingPointError(f"{robot}: the physics blew up at t = {r.t:.3f} s; lower the time step")
    except BaseException:
        if writer:
            writer.close("error")
        raise
    log: dict[str, np.ndarray] = {}
    for g, items in rows.items():
        a = np.array(items)
        log[f"{g}.t"] = a[:, 0]
        for k, name in enumerate(names[g]):
            log[f"{g}.{name}"] = a[:, k + 1]
    result = Result(robot, scenario.name, r.t, fell, measure(r, log), log, Path(out) if out else None)
    if writer:
        writer.close("fell" if fell else "ok", metrics=result.metrics)
    return result


def measure(r: Robot, log: dict[str, np.ndarray]) -> dict[str, float]:
    """The numbers every robot is judged by. The first second is left out of the averages."""
    t = log["truth.t"]
    late = t >= min(1.0, t[-1] / 2)
    x, y = log["truth.x"], log["truth.y"]
    tilt = np.arccos(np.clip(np.cos(log["truth.roll"]) * np.cos(log["truth.pitch"]), -1, 1))
    span = max(float(t[late][-1] - t[late][0]), 1e-9)
    out = {
        "forward_m": float(x[-1] - x[0]),
        "sideways_m": float(y[-1] - y[0]),
        "speed_m_s": float((x[late][-1] - x[late][0]) / span),
        "yaw_deg": float(np.degrees(np.unwrap(log["truth.yaw"])[-1] - log["truth.yaw"][0])),
        "tilt_max_deg": float(np.degrees(tilt.max())),
        "pitch_rms_deg": float(np.degrees(np.std(log["truth.pitch"][late]))),
        "roll_rms_deg": float(np.degrees(np.std(log["truth.roll"][late]))),
        "bob_mm": float(np.ptp(log["truth.z"][late]) * 1000),
    }
    if "battery.a" in log:
        watts = log["battery.a"] * log["battery.v"]
        joules = float(np.trapezoid(watts, log["battery.t"]))
        out |= {"current_mean_a": float(log["battery.a"][late].mean()), "current_max_a": float(log["battery.a"].max()),
                "energy_j": joules}
        if abs(out["forward_m"]) > 0.05:
            weight = float(sum(r.m.body_mass)) * 9.81
            out["cost_of_transport"] = joules / (weight * abs(out["forward_m"]))
    return out | r.extra_metrics()
