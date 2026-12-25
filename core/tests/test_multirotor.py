"""The two drones as bodies: against paper, and against the cases their repos publish.
Nothing here is a measurement: no real drone has been weighed or spun."""

import json
import math
from typing import Any

import mujoco
import numpy as np
import pytest

from olivaw_twin.robots import load
from olivaw_twin.sim import Params
from olivaw_twin.sim.flight import ACKS, ARM, SETPOINT, Autopilot, Flight
from olivaw_twin.sim.multirotor import MOTORS, G, Multirotor, rotors
from olivaw_twin.sim.params import ROBOTS

DRONES = ("drone", "minidrone")
both = pytest.mark.parametrize("name", DRONES)


def cases(name: str, file: str) -> Any:
    raw = json.loads((ROBOTS / name / f"{file}.json").read_text())
    return raw["cases"] if isinstance(raw, dict) else raw


def build(name: str, flight: Flight | None = None, **changes: float) -> Multirotor:
    return load(name)(Params.load(name, changes), flight or Flight("still", noise=False))     # type: ignore[return-value]


# ---- the body


@both
def test_the_floor_carries_the_weight(name: str) -> None:
    r = build(name)
    for _ in range(2000):
        mujoco.mj_step(r.m, r.d)
    force = np.zeros(6)
    total = 0.0
    for i in range(r.d.ncon):
        mujoco.mj_contactForce(r.m, r.d, i, force)
        total += force[0]
    assert r.weight == pytest.approx(r.p["total_mass_g"] / 1000 * G)
    assert total == pytest.approx(r.weight, rel=0.01)
    assert r.d.qpos[2] == pytest.approx(r.foot, abs=5e-4)


@both
def test_it_falls_like_a_stone_without_motors(name: str) -> None:
    r = build(name, drag_scale=0.2)
    r.d.qpos[2], r.d.qvel[:] = 3.0, 0.0
    for _ in range(600):
        mujoco.mj_step(r.m, r.d)
    drag = 0.2 * r.p.hardware["aero"]["linear_drag_n_per_m_s"] / (r.p["total_mass_g"] / 1000)
    assert -r.d.qvel[2] == pytest.approx(G * (1 - math.exp(-drag * 0.3)) / drag, rel=1e-3)      # 9.81 less a little drag
    assert -r.d.qvel[2] / 0.3 == pytest.approx(9.81, rel=0.02)


@both
def test_the_firmwares_mixer_and_the_body_agree(name: str) -> None:
    """The repo's own cases: the motor thrusts it chooses must push the body the way it asked for."""
    r = build(name)
    r.d.qpos[2], r.d.qvel[:] = 3.0, 0.0
    inertia = np.array([r.p["ixx_kg_m2"], r.p["iyy_kg_m2"], r.p["izz_kg_m2"]])
    used = 0
    for c in cases(name, "mixer"):
        if c["saturated"]:
            continue
        r.d.ctrl[:] = c["motors_n"]
        mujoco.mj_forward(r.m, r.d)
        assert r.d.qacc[3:6] * inertia == pytest.approx(np.array(c["torque_nm"]), abs=2e-6), c["name"]
        assert (r.d.qacc[2] + G) * r.weight / G == pytest.approx(c["thrust_n"], rel=1e-3), c["name"]
        used += 1
    assert used >= 5
    # said in words: more thrust on the left (M3, M4) lifts the left side; more at the back lowers the nose;
    # more on the pair that turns clockwise (M2, M4) turns the body to the left
    for who, axis in (((2, 3), 0), ((1, 2), 1), ((1, 3), 2)):
        r.d.ctrl[:] = 0.1
        r.d.ctrl[list(who)] += 0.02
        mujoco.mj_forward(r.m, r.d)
        assert r.d.qacc[3 + axis] > 1.0


@both
def test_the_thrust_curve_and_the_voltage(name: str) -> None:
    p = Params.load(name)
    mo, r = p.hardware["motors"], rotors(p)
    each = p["total_mass_g"] / 1000 * G / 4
    d = float(r.duty_for(each, p["thrust_at_v"]).max())
    a = mo["thrust_linear_fraction"]
    assert mo["max_thrust_n"] * (a * d + (1 - a) * d * d) == pytest.approx(each)        # the paper's quadratic
    assert r.settled(np.full(4, d), p["thrust_at_v"]) == pytest.approx(each)
    assert float(r.duty_for(each, 0.9 * p["thrust_at_v"]).max()) == pytest.approx(d / 0.9)
    r.step(np.ones(4), p["thrust_at_v"], mo["time_constant_s"])
    assert r.thrust == pytest.approx(mo["max_thrust_n"] * (1 - math.exp(-1)))           # 63 % after one time constant


# ---- the radio frames, and commands that skip the firmware


@both
def test_the_frames_are_the_ones_of_the_repo(name: str) -> None:
    model = load(name)
    fc = Autopilot(model.repo, model.crate, model.magic)                                # type: ignore[attr-defined]
    golden = {c["name"]: c for c in cases(name, "proto")}
    fc._seq = golden["setpoint"]["fields"]["seq"] - 1
    assert fc.frame(SETPOINT, bytes.fromhex(golden["setpoint"]["hex"])[4:-2]).hex() == golden["setpoint"]["hex"]
    fc._seq = golden["arm"]["fields"]["seq"] - 1
    assert fc.frame(ARM, bytes.fromhex(golden["arm"]["hex"])[4:-2]).hex() == golden["arm"]["hex"]
    ack = golden["ack"]
    assert ACKS[bytes.fromhex(ack["hex"])[7]] == ack["fields"]["code"]
    fc.close()


@both
def test_duties_alone_go_straight_to_the_motors(name: str) -> None:
    """A log of a real drone has the duties and not the sticks. In the air that is open loop."""
    r = build(name, Flight("bench", noise=False, volts=Params.load(name)["thrust_at_v"], tether=True, cap=0.3))
    want = {f"duty_{m}": v for m, v in zip(MOTORS, (0.1, 0.2, 0.3, 0.4), strict=True)}
    for _ in range(500):
        r.control(want)
        for _ in range(4):
            r.actuate()
            mujoco.mj_step(r.m, r.d)
    assert {k: v for k, v in r.groups()["cmd"].items() if k.startswith("duty")} == pytest.approx(want)
    assert r.d.ctrl == pytest.approx(r.rotors.settled(np.array(list(want.values())), r.volts), rel=1e-3)
