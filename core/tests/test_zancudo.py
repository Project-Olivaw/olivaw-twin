"""Zancudo here against Zancudo in its own simulator, and its copied files against their use."""

import math
from functools import cache

import mujoco
import numpy as np
import pytest

from olivaw_twin.robots import scenarios
from olivaw_twin.robots.zancudo.model import JOINTS, LEGS, Model
from olivaw_twin.sim import Params, Push, Scenario, simulate
from olivaw_twin.sim.params import ROBOTS
from olivaw_twin.sim.runner import Result
from olivaw_twin.sim.sitl import available

pytestmark = pytest.mark.skipif(not available("zancudo", "zancudo-sitl"),
                                reason="needs the zancudo repo next to this one, and cargo")

# `zancudo_sim.walk.measure(gait, speed, 10.0)` in the zancudo repo, 2026-12-24
OWN = {
    "walk-48": {"forward_m": 0.50253, "sideways_m": -0.02855, "tilt_max_deg": 3.455, "current_mean_a": 3.0889,
                "current_max_a": 6.2739, "torque_rms_nm": 0.45357, "torque_max_nm": 2.41777},
    "trot-144": {"forward_m": 1.12610, "sideways_m": 0.01272, "tilt_max_deg": 10.310, "current_mean_a": 4.0160,
                 "current_max_a": 7.6135, "torque_rms_nm": 0.64243, "torque_max_nm": 2.41684},
}


@cache
def run(name: str) -> Result:
    return simulate("zancudo", scenarios("zancudo")[name])


@pytest.mark.parametrize("name", OWN)
def test_same_walk_as_in_its_own_simulator(name):
    r = run(name)
    assert not r.fell
    for key, own in OWN[name].items():
        assert r.metrics[key] == pytest.approx(own, rel=0.01, abs=0.001), key


def test_stands_on_its_weight():
    r = Model(Params.load("zancudo"), Scenario("x"))
    down = sum(r.floor_force([g]) for g in r.feet.values())
    assert down == pytest.approx(r.p["total_mass_g"] / 1000 * 9.81, rel=0.01)
    hw = r.p.hardware
    assert r.d.qpos[2] * 1000 == pytest.approx(hw["gait"]["stand_height_mm"] + hw["leg"]["foot_radius_mm"], abs=2.0)


def test_the_floor_of_the_scenario_decides():
    """Friction is the larger of the two bodies, so a foot of its own would hide a slippery floor."""
    r = Model(Params.load("zancudo"), Scenario("ice", friction=0.2))
    assert r.d.ncon >= 4
    assert max(float(c.friction[0]) for c in r.d.contact[:r.d.ncon]) == pytest.approx(0.2)


def test_numbers_that_are_also_in_its_hardware_file():
    p = Params.load("zancudo")
    servo, battery = p.hardware["servo"], p.hardware["battery"]
    for name, there in (("servo_kp_nm_rad", servo["sim_kp_nm_per_rad"]), ("servo_stall_nm", servo["stall_torque_nm"]),
                        ("servo_no_load_rad_s", servo["no_load_speed_rad_s"]), ("servo_armature_kgm2", servo["sim_armature_kgm2"]),
                        ("servo_friction_nm", servo["sim_friction_nm"]), ("servo_damping_nm_s", servo["sim_damping_nm_s"]),
                        ("battery_ohm", battery["internal_resistance_ohm"])):
        if p.table[name].status not in ("measured", "fitted"):
            assert p[name] == pytest.approx(there, rel=0.02), name
    r = Model(p, Scenario("x"))
    own = mujoco.MjModel.from_xml_path(str(ROBOTS / "zancudo" / "model.xml"))
    assert sum(own.body_mass) == pytest.approx(sum(r.m.body_mass), abs=1e-5)


def test_heavier_and_loaded():
    r = Model(Params.load("zancudo", {"total_mass_g": 1300.0}), Scenario("x", payload_g=200.0))
    assert sum(r.m.body_mass) == pytest.approx(1.5, abs=1e-6)


def test_it_can_fail():
    """A hard push throws it over, and servos with a tenth of their torque do not lift it."""
    assert simulate("zancudo", Scenario("p", 3.0, pushes=(Push(1.0, 0.2, (0.0, 15.0, 0.0)),))).fell
    weak = Model(Params.load("zancudo", {"servo_stall_nm": 0.3}), Scenario("x"))
    assert weak.d.qpos[2] < 0.09


def test_a_recorded_command_repeats_the_run():
    """What a real log holds is `vx`, `vy`, `yaw_rate` and `gait`; the stick is only for scenarios."""
    stick = simulate("zancudo", Scenario("a", 4.0, ((0.0, {"drive": 0.5, "turn": 0.25}),)))
    log = simulate("zancudo", Scenario("b", 4.0, ((0.0, {"vx": 0.030, "vy": 0.0, "yaw_rate": math.radians(10), "gait": 0.0}),)))
    assert log.metrics["forward_m"] == pytest.approx(stick.metrics["forward_m"], abs=1e-6)
    assert stick.metrics["yaw_deg"] > 10        # + is to the left


def test_what_is_logged():
    log = run("walk-48").log
    q, goal = (np.array([log[f"joint.{k}_{j}"] for j in JOINTS]) for k in ("q", "goal"))
    assert np.degrees(np.sqrt(np.mean((q - goal) ** 2, axis=1))).max() < 8         # the servos follow, 6 to 7 degrees late
    lifted = [float(np.mean(log[f"contact.{leg}"] < 0.5)) for leg in LEGS]
    assert all(0.15 < x < 0.45 for x in lifted), lifted    # a walk has one foot of four in the air
