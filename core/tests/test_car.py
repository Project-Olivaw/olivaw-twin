"""The car's physics against paper: a line for the motor, a lever for the weight, the formula for the turn."""

import math

import mujoco
import numpy as np
import pytest

from olivaw_twin.robots.car.model import Model
from olivaw_twin.sim import Params, Scenario, simulate

G, R, TRACK = 9.81, 0.0325, 0.130


def run(scenario, policy=None, **changes):
    return simulate("car", scenario, params=Params.load("car", changes), policy=policy)


def rim(log, side, after):
    return log[f"wheel.w_{side}"][log["truth.t"] > after].mean() * R


def test_sizes_and_masses_are_the_file():
    r = Model(Params.load("car"), Scenario("s", 1.0), 0)
    assert sum(r.m.body_mass) == pytest.approx(0.700)
    assert r.d.body("wheel_left").xpos == pytest.approx([0, TRACK / 2, R])
    assert r.d.subtree_com[r.body] * 1000 == pytest.approx([-30, 0, 50], abs=1e-3)


def test_the_caster_carries_its_share():
    r = Model(Params.load("car"), Scenario("s", 1.0, noise=False), 0)
    for _ in range(2000):
        mujoco.mj_step(r.m, r.d)
    caster = r.floor_force([r.m.geom("caster").id])
    assert r.floor_force(list(range(r.m.ngeom))) == pytest.approx(0.700 * G, rel=0.005)
    assert caster == pytest.approx(0.700 * G * 30 / 95, rel=0.02)
    assert np.abs(r.d.qvel).max() < 1e-3


def test_the_ramp_is_the_firmware_s():
    """olivaw-drive: 60 per mille every 20 ms, and the governor scales the stick down to 550 per mille."""
    r = Model(Params.load("car"), Scenario("s", 1.0), 0)
    duties = []
    for _ in range(12):
        r.control({"drive": 0.5})
        duties.append(r.duty[0])
    assert duties[:4] == pytest.approx([0.06, 0.12, 0.18, 0.24])
    assert duties[-1] == pytest.approx(0.275)
    r.control({"duty_left": 0.3, "duty_right": -0.2})
    assert r.duty == [0.3, -0.2]


def test_full_stick_is_the_motor_s_line():
    """Volts after the driver and the cap, minus what the friction takes: the caster's too."""
    out = run(Scenario("go", 4.0, ((0.3, {"drive": 1.0}),)))
    volts = 0.55 * (11.8 - 0.05 * out.log["battery.a"][-1] - 2.0)
    caster = 0.08 * 0.700 * G * 30 / 95 * R / 2
    by_hand = 200 * 2 * math.pi / 60 * (volts / 6 - (0.008 + caster) / 0.078) * R
    assert rim(out.log, "left", 3) == pytest.approx(by_hand, rel=0.01)
    assert out.log["truth.vx"][-1] == pytest.approx(0.51, abs=0.02)


def test_it_turns_like_a_differential_drive():
    """olivaw-drive's formula, rate = (right - left) / track, within the scrub of two wide tyres. Not skid steer."""
    out = run(Scenario("turn", 5.0, ((0.5, {"turn": 0.6}),)))
    late = out.log["truth.t"] > 3
    rate = (rim(out.log, "right", 3) - rim(out.log, "left", 3)) / TRACK
    assert rate > 1.5 and out.log["truth.wz"][late].mean() == pytest.approx(rate, rel=0.12)
    assert np.hypot(out.log["truth.x"][-1], out.log["truth.y"][-1]) < 0.1


def test_a_small_stick_does_not_move_it():
    """Friction wins under about a tenth of the stick, and turning on the spot needs more: there is no loop to add duty."""
    assert abs(run(Scenario("go", 2.0, ((0.2, {"drive": 0.1}),))).log["truth.x"][-1]) < 0.005
    assert abs(run(Scenario("go", 2.0, ((0.2, {"turn": 0.2}),))).log["truth.yaw"][-1]) < 0.2


def test_it_climbs_a_little_and_no_more():
    """A small ramp yes; a steep one makes the wheels spin; with a motor as weak as the listings allow they stop."""
    def climb(deg, **changes):
        return run(Scenario("ramp", 3.0, ((0.3, {"drive": 1.0}),), ground="ramp", ramp_deg=deg), **changes).log

    log = climb(8)
    assert log["truth.vx"][-1] > 0.3 and log["truth.z"].max() > 0.05
    log = climb(25)
    assert abs(log["truth.vx"][-50:].mean()) < 0.05 and rim(log, "left", 2.5) > 0.2
    log = climb(12, motor_stall_nm=0.03)
    assert abs(log["truth.vx"][-50:].mean()) < 0.03 and rim(log, "left", 2.5) < 0.03
    assert log["motor.a_left"][-1] > 1.2            # stalled, at the current that heats it


def test_playing_the_commands_again_gives_the_same_run():
    log = run(Scenario("go", 4.0, ((0.5, {"drive": 0.8, "turn": 0.2}), (2.5, {"drive": -0.5})))).log

    def again(t, _):
        i = min(int(np.searchsorted(log["cmd.t"], t + 1e-6)), len(log["cmd.t"]) - 1)
        return {"duty_left": log["cmd.duty_left"][i], "duty_right": log["cmd.duty_right"][i]}

    second = run(Scenario("go", 4.0), policy=again).log
    for k in ("truth.x", "truth.y", "truth.yaw"):
        assert second[k][-1] == pytest.approx(log[k][-1], abs=0.02)
