"""The MuJoCo drones beside the rigid-body model that each repo has of its own drone (`plant.py`).

Both were written from docs/derivations/01, one after the other, so agreement shows that neither has a slip of
the pen. It does not show that the drones are like that. The repos are read, never written; without them next to
this one, there is nothing to compare and the tests are skipped.
"""

import importlib
import math
import sys
from typing import Any

import mujoco
import numpy as np
import pytest

from olivaw_twin.robots import load
from olivaw_twin.sim import Params, simulate
from olivaw_twin.sim.flight import Flight
from olivaw_twin.sim.multirotor import G
from olivaw_twin.sim.sitl import REPOS, build

REPO = {"drone": ("olivaw-drone", "drone_sim", "drone-sitl"), "minidrone": ("olivaw-minidrone", "mini_sim", "mini-sitl")}
both = pytest.mark.parametrize("name", REPO)
BENCH_V = 3.8         # a supply that the firmware arms on; the thrust is given at that voltage, as the repos' plants do


@pytest.fixture
def theirs(name: str, monkeypatch: pytest.MonkeyPatch) -> Any:
    """`module(name)` of the repo's own simulator."""
    repo, package, crate = REPO[name]
    src = REPOS / repo / "sim" / "src"
    if not (src / package / "plant.py").is_file():
        pytest.skip(f"{repo} is not next to olivaw-twin")
    monkeypatch.setattr(sys, "dont_write_bytecode", True)
    monkeypatch.syspath_prepend(str(src))
    build(repo, crate)                                  # with our four jobs, so that theirs finds it done
    return lambda module: importlib.import_module(f"{package}.{module}")


@both
def test_mass_inertia_and_hover_are_the_repos(name: str, theirs: Any) -> None:
    p, own = Params.load(name), theirs("params").load()
    assert p["total_mass_g"] / 1000 == pytest.approx(own.mass_kg)
    assert [p["ixx_kg_m2"], p["iyy_kg_m2"], p["izz_kg_m2"]] == pytest.approx(list(own.inertia_kg_m2), rel=2e-3)
    assert pytest.approx(G) == theirs("params").G


@both
def test_the_same_duties_give_the_same_flight(name: str, theirs: Any) -> None:
    """1.4 s of open loop: every motor alone and in pairs, up to 6 degrees of roll and 20 of yaw."""
    own = theirs("params").load()
    p = Params.load(name)
    ours: Any = load(name)(p, Flight("open", noise=False, volts=p["thrust_at_v"]))
    ref = theirs("plant").FreeBody(own)
    each = own.mass_kg * G / 4
    ref.pos[2], ref.on_ground, ref.thrust[:] = 1.0, False, each
    ours.d.qpos[2], ours.d.qvel[:], ours.rotors.thrust = 1.0, 0.0, np.full(4, each)
    mujoco.mj_forward(ours.m, ours.d)
    hover, off = own.duty_from_thrust(each), []
    for who, more, seconds in (((2, 3), .03, .1), ((0, 1), .03, .1), ((1, 2), .03, .1), ((0, 3), .03, .1), ((1, 3), .1, .2),
                               ((0, 2), .1, .1), ((), 0.0, .3), ((0, 1, 2, 3), .05, .2), ((0,), .02, .1), ((2,), .02, .1)):
        duty = np.full(4, hover)
        duty[list(who)] += more
        for _ in range(round(seconds * 500)):
            ours.duty = duty.copy()
            for _ in range(4):
                ours.actuate()
                mujoco.mj_step(ours.m, ours.d)
            ref.step(duty)
            off.append((np.abs(ours.d.qpos[:3] - ref.pos).max(), np.abs(ours.d.qvel[:3] - ref.vel).max(),
                        np.degrees(np.abs(np.array(ours.rpy()) - ref.rpy).max()),
                        np.degrees(np.abs(ours.d.qvel[3:6] - ref.omega).max())))
    position, speed, angle, rate = np.max(off, axis=0)
    assert np.degrees(np.abs(ref.rpy)).max() > 5.0      # it did go somewhere
    assert position < 1.5e-3 and speed < 2e-3           # m, m/s
    assert angle < 0.1 and rate < 0.5                   # deg, deg/s


@both
def test_the_firmware_gives_the_same_step_in_both(name: str, theirs: Any) -> None:
    """Ten degrees of roll from a hover, judged over the 0.6 s and by the function the repo uses."""
    sc, p = theirs("scenarios"), Params.load(name, {"thrust_at_v": BENCH_V})
    want = sc.attitude_step().numbers
    up, t0 = {"height": 0.5}, 4.0
    rolled = up | {"roll": math.radians(10)}
    log = simulate(name, Flight("step", 5.51, ((0.0, up), (t0, rolled)), noise=False, volts=BENCH_V), params=p).log
    t = log["truth.t"]
    w = t <= t0 + 0.6
    got = sc.step_metrics(t[w], np.degrees(log["truth.roll"][w]), t0, 10.0)
    assert got["rise_s"] == pytest.approx(want["rise_s"], abs=0.015)                    # our log has a row every 10 ms
    assert got["overshoot_pct"] == pytest.approx(want["overshoot_pct"], abs=0.5)
    late = int(np.searchsorted(t, t0 + 1.49))
    drift = np.degrees(log["truth.roll"][late] - log["est.roll"][late])
    assert drift == pytest.approx(want["estimate_drift_after_1s5_deg"], abs=0.1)


@both
def test_the_tether_is_the_repos_rig(name: str, theirs: Any) -> None:
    sc, p = theirs("scenarios"), Params.load(name, {"thrust_at_v": BENCH_V})
    want = sc.rig_step(pert=theirs("plant").NOMINAL).numbers
    full = {"throttle": 1.0}
    log = simulate(name, Flight("rig", 4.6, ((0.0, full), (1.5, full | {"roll": math.radians(10)}), (2.5, full)), noise=False,
                                volts=BENCH_V, tether=True, cap=0.3, knocks=((3.5, 0.1, (2e-3, 0.0, 0.0)),)), params=p).log
    t, roll = log["truth.t"], np.degrees(log["truth.roll"])
    got = sc.step_metrics(t[t < 2.5], roll[t < 2.5], 1.5, 10.0)
    assert got["rise_s"] == pytest.approx(want["rise_s"], abs=0.015)
    assert got["overshoot_pct"] == pytest.approx(want["overshoot_pct"], abs=0.7)
    assert np.abs(roll[t >= 3.5]).max() == pytest.approx(want["tap_peak_deg"], abs=0.1)
