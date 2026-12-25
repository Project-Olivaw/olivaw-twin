"""Sesame against its drawing and against itself. There is no older simulator and no measurement to compare with."""

import json
import math
from functools import cache

import numpy as np
import pytest

from olivaw_twin.robots import scenarios
from olivaw_twin.robots.sesame.model import CENTRE_US, JOINTS, Model
from olivaw_twin.sim import Params, Scenario, simulate
from olivaw_twin.sim.runner import Result
from olivaw_twin.sim.sitl import REPOS, Sitl, available

pytestmark = pytest.mark.skipif(not (available("olivaw-twin", "sesame-sitl", "sitl") and (REPOS / "sesame-fw").is_dir()),
                                reason="needs the sesame-fw and olivaw-motion repos next to this one, and cargo")

# Middle of each sole with the robot standing, read from the STEP and turned into our axes, mm.
SOLES = {"R4": (-54.2, -45.5), "L4": (-54.2, 45.5), "R3": (54.5, -45.1), "L3": (54.4, 45.2)}
MIRROR = {"R1": "L1", "R2": "L2", "R3": "L3", "R4": "L4"}


@cache
def run(name: str) -> Result:
    return simulate("sesame", scenarios("sesame")[name])


def test_stands_as_in_the_drawing():
    r = Model(Params.load("sesame"), Scenario("x"))
    assert sum(r.m.body_mass) * 1000 == pytest.approx(r.p["total_mass_g"], abs=0.01)
    assert sum(r.floor_force([g]) for g in r.soles.values()) == pytest.approx(r.p["total_mass_g"] / 1000 * 9.81, rel=0.01)
    assert r.d.qpos[2] * 1000 == pytest.approx(r.p["foot_mm"] - r.p["knee_height_mm"], abs=0.5)
    for knee, g in r.soles.items():
        at = (r.d.geom_xpos[g] - r.d.xpos[r.body]) @ r.d.xmat[r.body].reshape(3, 3)
        assert (at[:2] * 1000).tolist() == pytest.approx(SOLES[knee], abs=1.5), knee


def test_the_grams_add_up():
    p = Params.load("sesame")
    parts = 8 * p["servo_g"] + 4 * p["femur_g"] + 4 * p["foot_g"] + p["frame_g"] + p["cover_g"] + p["inside_g"]
    if p.table["total_mass_g"].status != "measured":
        assert parts == pytest.approx(p["total_mass_g"], abs=0.1)


def test_the_firmware_plays_its_own_table():
    """The first step of the walk, read from the table in `sesame-fw`, comes out on the channels named here."""
    steps = json.loads((REPOS / "sesame-fw" / "assets" / "animations" / "forward.json").read_text())["steps"]
    first = next(dict(s["set"]) for s in steps if "set" in s)
    fw, seen = Sitl("olivaw-twin", "sesame-sitl", "sitl"), []
    for k in range(120):
        us = fw.ask({"t_ms": 20 * k} | ({"cmd": "rn st"} if k == 0 else {"cmd": "rn wf"} if k == 100 else {}))["us"]
        seen.append({j: None if u is None else round((u - CENTRE_US) / 9.822 + 90) for j, u in zip(JOINTS, us, strict=True)})
    assert seen[99] == {"R1": 135, "R2": 45, "L1": 45, "L2": 135, "R4": 0, "R3": 180, "L3": 0, "L4": 180}    # the stand
    assert seen[99] | first in seen[100:]


def test_a_command_the_firmware_does_not_know_is_an_error():
    r = Model(Params.load("sesame"), Scenario("x"))
    with pytest.raises(RuntimeError, match="refused"):
        r._tick("rn nonsense")


def test_walks_where_it_is_told():
    ahead, back = run("walk"), run("walk-back")
    assert not ahead.fell and not back.fell
    early = ahead.t("truth.x") < 4.0        # before the walk has turned the robot very far
    assert ahead.log["truth.x"][early][-1] > 0.05
    assert back.log["truth.x"][back.t("truth.x") < 4.0][-1] < -0.05


def test_it_can_fail():
    """Servos with a sixteenth of their torque leave it on its belly."""
    weak = Model(Params.load("sesame", {"servo_stall_nm": 0.01}), Scenario("x"))
    assert weak.d.qpos[2] < 0.005


def test_turns_on_the_spot_to_both_sides_alike():
    left, right = run("turn-left").metrics, run("turn-right").metrics
    assert left["yaw_deg"] > 90
    assert left["yaw_deg"] == pytest.approx(-right["yaw_deg"], rel=0.05)
    assert math.hypot(left["forward_m"], left["sideways_m"]) < 0.05


def test_the_curve_of_the_walk_is_in_its_table_and_not_in_this_model():
    """The same goals with left and right exchanged must give the same curve to the other side."""
    log = run("walk").log
    t = log["cmd.t"]
    pairs = MIRROR | {v: k for k, v in MIRROR.items()}

    def replay(swap: bool) -> Result:
        def policy(now: float, _: dict[str, float]) -> dict[str, float]:
            i = int(np.searchsorted(t, now + 0.015)) - 1       # the log shows a goal 10 ms after it was given
            return {f"goal_{j}": float(-log[f"cmd.goal_{pairs[j]}"][i] if swap else log[f"cmd.goal_{j}"][i]) for j in JOINTS}
        return simulate("sesame", Scenario("replay", 8.0), policy=policy)

    same, other = replay(False).metrics, replay(True).metrics
    assert same["yaw_deg"] > 15
    assert other["yaw_deg"] == pytest.approx(-same["yaw_deg"], rel=0.15)
    assert other["forward_m"] == pytest.approx(same["forward_m"], rel=0.15)
