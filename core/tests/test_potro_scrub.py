"""The torque POTRO needs, twice: from the full physics, and from geometry with no simulator in it.

Feet that are on the floor together move at different speeds relative to the hull, so some must slide.
Quasi-static answer: the hull rests on three feet, moves the way that wastes the least friction, and the
crank pays for the sliding. The design's own torque margin (potro/sim/report.py) leaves this out.
"""

import itertools

import mujoco
import numpy as np
import pytest

from olivaw_twin.robots.potro.model import LEGS, PAD_WIDTH_M, SOLE_M, Model
from olivaw_twin.sim import LIBRARY, Params

NO_LOSSES = {"drive_friction_nm": 0.0, "pivot_friction_nm": 0.0}


def robot(**changes):
    return Model(Params.load("potro", {**NO_LOSSES, **changes}), LIBRARY["stand"], 0)


def least_sliding(at, speed, load) -> float:
    """The hull may move and turn on the floor: the way that slides least. Convex, by reweighted least squares."""
    rows = np.array([[[1, 0, -y], [0, 1, x]] for x, y in at], float)
    fixed = np.c_[speed, np.zeros(len(at))]
    q = np.array([-float(load @ speed), 0.0, 0.0])
    for _ in range(300):
        w = np.sqrt(load.clip(0) / np.maximum(np.linalg.norm(rows @ q + fixed, axis=1), 1e-9)).repeat(2)
        q = np.linalg.lstsq(rows.reshape(-1, 3) * w[:, None], -fixed.ravel() * w, rcond=None)[0]
    return float(load.clip(0) @ np.linalg.norm(rows @ q + fixed, axis=1))


def scrub_mm(rear_phase: float, poses: int = 60) -> float:
    """Sliding per radian of crank, weighted by the load on each contact, over one turn."""
    r = robot(rear_phase_deg=rear_phase)
    com = np.array([r.p["com_x_mm"], 0.0, r.p["com_z_mm"]]) / 1000
    # each sole is a line across the robot: its two ends. With points instead, the hull would tip onto a third foot
    y = np.array([s * r.y["pad"] + e for _, s in LEGS.values() for e in (-PAD_WIDTH_M / 2, PAD_WIDTH_M / 2)])

    def soles(t):
        """x and z of the ends of each sole, and how far its round bottom has rolled forward."""
        rows = []
        for leg in LEGS:
            j = r.joints(leg, t)
            shin = np.subtract(j["G"], j["E"])
            rows += [[*j["G"], -SOLE_M * np.unwrap([np.pi, np.arctan2(shin[0], shin[1])])[1]]] * 2
        return np.array(rows)

    total = 0.0
    for t in np.linspace(0, 2 * np.pi, poses, endpoint=False):
        g, rate = soles(t), (soles(t + 1e-4) - soles(t - 1e-4)) / 2e-4
        v = rate[:, 0] + rate[:, 2]         # of the point that touches the floor
        rests = []
        for tri in map(list, itertools.combinations(range(8), 3)):
            corners = np.c_[g[tri, 0], y[tri], np.ones(3)]
            if abs(np.linalg.det(corners)) < 1e-9:
                continue                    # three points in a line hold nothing
            a, b, c = np.linalg.solve(corners, g[tri, 1])
            n = np.array([a, b, -1.0])
            height = (com[2] - a * com[0] - b * com[1] - c) / np.linalg.norm(n)
            under = com + height * n / np.linalg.norm(n)
            load = np.linalg.solve(corners.T, np.r_[under[:2], 1])
            if (g[:, 1] - (a * g[:, 0] + b * y + c)).min() > -1e-6 and load.min() > -1e-3:
                rests.append((height, tri, load))
        # on a rocking pose there are two ways to rest: the lower one
        _, tri, load = min(rests, key=lambda k: k[0])
        total += least_sliding(np.c_[g[tri, 0], y[tri]], v[tri], load)
    return total / poses * 1000


def torque_mnm(friction: float, rear_phase: float, crank_rad_s: float = 1.0) -> float:
    """Mean torque on both axles when a perfect motor turns them slowly."""
    r = robot(foot_friction=friction, rear_phase_deg=rear_phase)
    work, start, turns = 0.0, 0.4, 1
    j = r.d.joint("axle_front")
    while r.t < start + turns * 2 * np.pi / crank_rad_s:
        speed = crank_rad_s if r.t > start else 0.0
        tau = 3.0 * (max(0.0, r.t - start) * speed - j.qpos[0]) + 0.05 * (speed - j.qvel[0])
        r.d.ctrl[:] = tau / 2
        for dof in r.axle_dofs:
            r.m.dof_frictionloss[dof] = 0.0
        mujoco.mj_step(r.m, r.d)
        work += tau * float(j.qvel[0]) * r.timestep
    return work / (turns * 2 * np.pi) * 1000


@pytest.mark.parametrize("rear_phase", [-36.0, 0.0, 36.0])
def test_the_physics_and_the_geometry_agree_on_the_scrubbing(rear_phase):
    weight = Params.load("potro")["total_mass_g"] / 1000 * 9.81
    paper = 0.7 * weight * scrub_mm(rear_phase)
    physics = torque_mnm(0.7, rear_phase)
    # turned slowly. The physics also pays for each foot's landing, so it may ask for a little more
    assert 0.85 * paper < physics < 1.5 * paper + 1, f"paper {paper:.0f} mNm, physics {physics:.0f} mNm"


def test_chains_one_tooth_back_scrub_far_less():
    assert scrub_mm(-36.0) < 0.35 * scrub_mm(0.0)
