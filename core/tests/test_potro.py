"""POTRO's physics against the mechanism on paper, then against what a walker must do."""

import math
from functools import cache

import mujoco
import numpy as np
import pytest

from olivaw_twin.robots.potro.model import LEGS, Model
from olivaw_twin.sim import LIBRARY, Params, simulate
from olivaw_twin.sim.scenario import Scenario


@cache
def turned_by_hand() -> dict[str, float]:
    """The body held in the air, the crank turned slowly through one turn: the largest errors, in metres."""
    r = Model(Params.load("potro"), Scenario("hold", noise=False))
    r.m.opt.gravity[:] = 0
    start = r.d.qpos[:7].copy()
    start[2] += 0.2
    foot = loop = 0.0
    speed = 2 * math.pi                      # one turn per second
    front, rear = r.d.joint("axle_front"), r.d.joint("axle_rear")
    for _ in range(round(1.0 / r.timestep)):
        r.d.qpos[:7], r.d.qvel[:6] = start, 0
        front.qvel[0] = rear.qvel[0] = speed
        mujoco.mj_step(r.m, r.d)
        r.d.qpos[:7], r.d.qvel[:6] = start, 0
        mujoco.mj_kinematics(r.m, r.d)
        for leg in LEGS:
            want = r.joints(leg, float(front.qpos[0]))["G"]
            foot = max(foot, math.dist(r.foot(leg), want))
        loop = max(loop, r.loop_error())
    return {"foot": foot, "loop": loop, "turn": float(front.qpos[0])}


def test_feet_follow_the_linkage_on_paper():
    e = turned_by_hand()
    assert e["turn"] == pytest.approx(2 * math.pi, rel=0.02)
    assert e["foot"] < 0.0004       # 0.4 mm; the printed pivots have 0.2 mm of play each
    assert e["loop"] < 0.0002


def test_weight_and_balance_are_the_ones_asked_for():
    p = Params.load("potro")
    r = Model(p, Scenario("x"))
    assert sum(r.m.body_mass) * 1000 == pytest.approx(p["total_mass_g"], abs=0.01)
    mujoco.mj_forward(r.m, r.d)
    com = r.d.subtree_com[r.body] - r.d.xpos[r.body]
    assert com[0] * 1000 == pytest.approx(p["com_x_mm"], abs=0.01)
    assert com[2] * 1000 == pytest.approx(p["com_z_mm"], abs=0.01)
    assert abs(com[1]) * 1000 < 0.1


def test_the_floor_carries_the_weight():
    r = Model(Params.load("potro"), Scenario("x", noise=False))
    for _ in range(1000):
        r.actuate()
        mujoco.mj_step(r.m, r.d)
    held = sum(r.floor_force([g]) for g in r.feet.values())
    assert held == pytest.approx(sum(r.m.body_mass) * 9.81, rel=0.02)


def test_no_energy_from_nowhere():
    """Work done by the motors must cover every joule the robot gains, at every moment of a walk."""
    r = Model(Params.load("potro", {"drive_efficiency": 0.8}), LIBRARY["flat"], 0)
    r.m.opt.enableflags |= mujoco.mjtEnableBit.mjENBL_ENERGY
    mujoco.mj_forward(r.m, r.d)
    start, work, worst = float(sum(r.d.energy)), 0.0, 0.0
    for i in range(round(3.0 / r.timestep)):
        if i % 40 == 0:
            r.control(r.scenario.command(r.t))
        r.actuate()
        w0 = r.d.qvel[r.axle_dofs].copy()
        mujoco.mj_step(r.m, r.d)
        work += float(np.dot(r.d.ctrl, (w0 + r.d.qvel[r.axle_dofs]) / 2)) * r.timestep
        worst = max(worst, float(sum(r.d.energy)) - start - work)
    assert work > 0.3                   # it did walk
    assert worst < 0.02 * work          # and it was the motors that paid for it


def test_it_stands_still_when_nothing_is_asked():
    r = simulate("potro", LIBRARY["stand"])
    assert not r.fell and abs(r.metrics["forward_m"]) < 0.005 and r.metrics["tilt_max_deg"] < 12


def test_same_seed_same_run_and_noise_only_in_the_sensors():
    a, b = (simulate("potro", LIBRARY["flat"].with_(seconds=1.5), seed=4) for _ in range(2))
    c = simulate("potro", LIBRARY["flat"].with_(seconds=1.5), seed=5)
    assert np.array_equal(a.log["truth.x"], b.log["truth.x"]) and np.array_equal(a.log["imu.gx"], b.log["imu.gx"])
    assert np.array_equal(a.log["truth.x"], c.log["truth.x"]) and not np.array_equal(a.log["imu.gx"], c.log["imu.gx"])


def test_a_slippery_floor_is_slippery():
    r = Model(Params.load("potro"), LIBRARY["slippery"], 0)
    feet = [r.m.geom(f"{leg}_pad").friction[0] for leg in ("fl", "fr", "rl", "rr")]
    assert feet == pytest.approx([0.25] * 4)        # MuJoCo takes the larger of the two that touch


def test_the_real_parts_follow_the_chains():
    """mesh.json is drawn with front and rear in step. Turned by `mesh_turn`, every bar ends where its joint is."""
    r = Model(Params.load("potro", {"rear_phase_deg": -36.0}), LIBRARY["stand"], 0)
    turn, spans = r.mesh_turn(), {"k": "AE", "j": "AC", "c": "BE", "lower": "EF"}
    assert "fl_k" not in turn and math.degrees(turn["axle_rear"]) == pytest.approx(36, abs=0.01)
    for leg in ("rl", "rr"):
        for body, (a, b) in spans.items():
            was, now = r.joints(leg, 0.0, 0.0), r.joints(leg, 0.0)
            x, z = np.subtract(was[b], was[a])
            t = turn[f"{leg}_{body}"]
            assert (x * math.cos(t) + z * math.sin(t), z * math.cos(t) - x * math.sin(t)) == pytest.approx(
                tuple(np.subtract(now[b], now[a])), abs=1e-5)


def test_the_chains_are_simulated_as_the_robot_is_built():
    p = Params.load("potro")
    teeth, gear = p.hardware["phasing"]["rear_chain_teeth_back"], p.hardware["drive"]["sprocket_teeth"]
    assert p["rear_phase_deg"] == -teeth * 360 / gear
