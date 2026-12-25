"""ESTEL's physics and its firmware against independent results: paper, the CAD's scales, its older 2D simulator."""

import importlib
import math

import mujoco
import numpy as np
import pytest

from olivaw_twin.links import FileSource, Recorder
from olivaw_twin.log import read
from olivaw_twin.robots.estel.model import Model
from olivaw_twin.robots.estel.reader import read_line
from olivaw_twin.robots.estel.stepper import NOTCH, Stepper
from olivaw_twin.sim import Params, Push, Scenario, simulate
from olivaw_twin.sim.sitl import REPOS, available

pytestmark = pytest.mark.skipif(not available("estel", "estel-sitl"), reason="needs the estel repo next to this one, and cargo")
G = 9.80665


@pytest.fixture(scope="module")
def old():
    """The robot's older simulator: `old("model")` and so on."""
    with pytest.MonkeyPatch.context() as mp:
        mp.syspath_prepend(str(REPOS / "estel/sim/src"))
        yield lambda name: importlib.import_module(f"estel_sim.{name}")


def run(scenario, line=None, seed=0, policy=None, **changes):
    """(result, the robot at the end)"""
    kept = []

    def start(r):
        kept.append(r)
        if line:
            r.console(line)

    return simulate("estel", scenario, params=Params.load("estel", changes), on_start=start, seed=seed, policy=policy), kept[0]


def pushed(ns, height_mm=80.0, **kw):
    """Shoved forward for 20 ms, without noise: whether it is still up, and with every step."""
    push = Push(1.0, 0.02, (ns / 0.02, 0, 0), at_mm=(0, 0, height_mm))
    out, r = run(Scenario("push", 4.0, pushes=(push,), noise=False), **kw)
    return bool(not out.fell and not any(r.lost_steps()) and abs(out.log["truth.pitch"][-1]) < 0.05), out


# ---- the machine

def test_sizes_and_masses_are_the_files():
    r = Model(Params.load("estel"), Scenario("s", 1.0), 0)
    at = {s: r.d.body(f"wheel_{s}").xpos for s in ("left", "right")}
    assert at["left"][1] - at["right"][1] == pytest.approx(0.170, abs=1e-6)      # estel/docs: track
    assert at["left"][2] == pytest.approx(0.045)
    assert sum(r.m.body_mass) == pytest.approx(1.0559 + 0.1111, abs=1e-4)
    com = r.d.xipos[r.body] - r.d.xpos[r.body]
    assert com * 1000 == pytest.approx([0.15, 0, 26.75], abs=1e-3)


def fall(held):
    """Let go 0.02 rad from upright, without friction or control: pitch and energy every 0.5 ms."""
    params = Params.load("estel", {"axle_friction_nm": 0.0, "com_x_mm": 0.0, "floor_friction": 1.3})
    r = Model(params, Scenario("s", 1.0, noise=False), 0)
    r.m.opt.enableflags |= int(mujoco.mjtEnableBit.mjENBL_ENERGY)
    r.lean(0.02)
    mujoco.mj_forward(r.m, r.d)
    for m, w in zip(r.motors, r.wheels, strict=True):
        m.switch(held, float(w.qpos[0]))
    pitch, energy = [], []
    for _ in range(700):
        r.d.ctrl[:] = [m.step(0.0, r.timestep, float(w.qpos[0]), float(w.qvel[0])) for m, w in zip(r.motors, r.wheels, strict=True)]
        mujoco.mj_step(r.m, r.d)
        pitch.append(r.rpy()[1])
        energy.append(float(r.d.energy.sum()))
    return np.array(pitch), np.array(energy)


def test_it_falls_like_the_pendulum_on_paper(old):
    """With the motors holding, the wheels do not turn against the body: the pole of derivation 03, 6.10 /s."""
    pitch, _ = fall(held=True)
    plant, model = old("params").plant(), old("model")
    state, theirs = np.array([0.02, 0, 0, 0]), []
    for _ in range(len(pitch)):
        state = model.rk4(plant, state, 0.0, 0.0005)
        theirs.append(state[0])
    assert plant.pole == pytest.approx(6.10, abs=0.01)
    assert pitch == pytest.approx(np.array(theirs), rel=0.01)
    assert pitch[399] == pytest.approx(0.02 * math.cosh(plant.pole * 0.2), rel=0.01)


def test_with_free_wheels_it_falls_faster_and_keeps_its_energy():
    """By hand: the axle rolls back under the falling body, pole = sqrt(M m l g / (M J - (m l)^2))."""
    pitch, energy = fall(held=False)
    m, height, r, wheels, spin = 1.0559, 0.02675, 0.045, 0.1111, 0.0001652
    total, inertia = m + wheels + spin / r**2, 0.0016262 + m * height**2
    pole = math.sqrt(total * m * height * G / (total * inertia - (m * height) ** 2))
    assert pole == pytest.approx(12.6, abs=0.05)
    assert pitch[199] == pytest.approx(0.02 * math.cosh(pole * 0.1), rel=0.01)
    released = m * G * height * (math.cos(0.02) - math.cos(pitch[-1]))
    # counted from 20 ms on, when the soft tyres have sunk their 0.4 mm; their damping then takes 1 or 2 percent
    assert pitch[-1] > 0.7 and abs(energy[40:] - energy[40]).max() < 0.03 * released


# ---- the motor

def turn(motor, speed, seconds, rotor=None, w=None):
    """The pulses the firmware would send for a constant rim speed. The rotor follows them, or stays where it is told."""
    dt, tick, phase, at, taus = 0.0005, 0.004, 0.0, 0.0, []
    rate = speed / (2 * math.pi * 0.045) * motor.usteps_per_rev
    for k in range(round(seconds / tick)):
        whole = int(phase + rate * tick)
        first = (1 - phase) / rate * 1e9 if whole else 0
        motor.play({"forward": True, "count": whole, "first_ns": first, "period_ns": 1e9 / rate}, 1)
        phase += rate * tick - whole
        for i in range(8):
            at = (k * tick + i * dt) * speed / 0.045
            taus.append(motor.step(i * dt, dt, at if rotor is None else rotor, speed / 0.045 if w is None else w))
    return np.array(taus), at


@pytest.mark.parametrize("speed", [0.02, 0.2, 0.6, 1.2])
def test_the_motor_plays_every_pulse(speed):
    """The field ends where the pulses say: within the distance of two steps of time or of pulse."""
    motor = Stepper(0.377, 0.5, 26.7, 0.008, 1600)
    motor.switch(True, 0.0)
    taus, at = turn(motor, speed, 1.0)
    assert motor.angle == pytest.approx(at, abs=max(2 * 2 * math.pi / 1600, 2 * 0.0005 * speed / 0.045))
    assert np.abs(taus).max() < 0.377


def test_a_blocked_motor_slips_a_notch_at_a_time():
    motor = Stepper(0.377, 0.5, 26.7, 0.0, 1600)
    motor.switch(True, 0.0)
    taus, _ = turn(motor, 0.1, 0.5, rotor=0.0, w=0.0)
    assert taus.max() == pytest.approx(0.377, rel=0.01) and taus.min() == pytest.approx(-0.377, rel=0.01)
    assert motor.notches_lost(0.0) == round(0.05 / 0.045 / NOTCH)
    assert math.degrees(NOTCH) == pytest.approx(7.2)


# ---- balance

def test_it_stands_still_for_ten_seconds():
    out, r = run(Scenario("stand", 10.0))
    t, pitch = out.log["truth.t"], np.degrees(out.log["truth.pitch"])
    late = t > 3
    assert not out.fell and r.said["mode"] == "balancing" and r.lost_steps() == [0, 0]
    assert np.ptp(out.log["truth.x"][late]) < 0.02
    # it leans until the centre of mass is over the axle: atan(0.15 / 26.75), a third of a degree back
    assert pitch[late].mean() == pytest.approx(-0.32, abs=0.08) and pitch[late].std() < 0.25
    assert np.abs(out.log["motor.tau_left"][late]).max() < 0.189        # the budget of derivation 05
    assert out.log["est.pitch"][late] == pytest.approx(out.log["truth.pitch"][late], abs=math.radians(0.6))
    weight = r.floor_force([r.m.geom(f"tyre_{s}").id for s in ("left", "right")])
    assert weight == pytest.approx(1.167 * G, rel=0.05)


def test_the_largest_push_is_the_older_simulator_s(old):
    """Two programs that share no code: 0.39 N s at 80 mm over the axle in both, LQR, motors good enough."""
    sim, design = old("simulate"), old("design").current()

    def theirs(ns):
        log = sim.run(design, sim.Scenario(push_ns=ns, noise=False, seconds=4.0))
        return bool(not log.fell and abs(log.theta[-1]) < 0.05)

    for ns, stays in ((0.20, True), (0.36, True), (0.43, False)):
        assert theirs(ns) is stays
        assert pushed(ns)[0] is stays


def test_a_push_leans_it_as_far_as_in_the_older_simulator(old):
    sim, design = old("simulate"), old("design").current()
    ours = pushed(0.3, height_mm=26.75)[1].log
    theirs = sim.run(design, sim.Scenario(push_ns=0.3, noise=False, seconds=4.0, push_height=0.02675)).theta
    before = (ours["truth.t"] > 0.7) & (ours["truth.t"] < 1.0)
    lean = ours["truth.pitch"] - ours["truth.pitch"][before].mean()       # the older model has no standing lean
    assert np.abs(lean[ours["truth.t"] > 1.0]).max() == pytest.approx(np.abs(theirs).max(), rel=0.12)


def test_a_motor_that_cannot_accelerate_lets_it_fall():
    """The firmware asks for up to 5 m/s2, which takes 0.140 Nm a motor (derivation 05). With less, steps are lost."""
    go = Scenario("go", 5.0, ((0.5, {"drive": 1.0}),))
    for scenario, torque in ((go, 0.10), (Scenario("stand", 5.0), 0.05)):
        out, r = run(scenario, stepper_torque_nm=torque)
        assert out.fell and any(r.lost_steps()) and r.said["mode"] == "fault: tilt beyond the limit"
    out, r = run(go, stepper_torque_nm=0.20)
    assert not out.fell and r.lost_steps() == [0, 0]


def test_pid_balances_too():
    out, r = run(Scenario("stand", 5.0), line="pid")
    assert not out.fell and r.lost_steps() == [0, 0]
    assert pushed(0.3, line="pid")[0]


# ---- driving

def test_it_drives_and_turns_as_the_stick_says():
    out, _ = run(Scenario("go", 6.0, ((0.5, {"drive": 1.0}),)))
    late = out.log["truth.t"] > 3
    assert out.log["truth.vx"][late].mean() == pytest.approx(0.5, abs=0.02)
    out, r = run(Scenario("spin", 6.0, ((0.5, {"turn": 0.5}),)))
    late = out.log["truth.t"] > 3
    assert out.log["truth.wz"][late].mean() == pytest.approx(1.0, rel=0.08)      # wide tyres scrub a little
    assert abs(out.log["truth.x"][-1]) < 0.1 and r.lost_steps() == [0, 0]


def test_playing_the_commands_again_gives_the_same_run():
    first, _ = run(Scenario("go", 4.0, ((0.5, {"drive": 0.7, "turn": 0.33}), (2.5, {"drive": -0.2}))))
    log = first.log

    def again(t, _):
        i = min(int(np.searchsorted(log["cmd.t"], t + 1e-6)), len(log["cmd.t"]) - 1)
        return {"vx": log["cmd.vx"][i], "yaw_rate": log["cmd.yaw_rate"][i]}

    second, _ = run(Scenario("go", 4.0), policy=again)
    assert second.log["truth.x"][-1] == pytest.approx(log["truth.x"][-1], abs=0.01)
    assert second.log["truth.yaw"][-1] == pytest.approx(log["truth.yaw"][-1], abs=0.02)


# ---- the real robot's log

LOG = """# LED flash at t_ms=5000
t_ms,complementary_rad,kalman_rad,ekf_rad,rate_rad_s,wheel_m_s,accel_m_s2,mode
5020,-0.00571,-0.00566,-0.00570,0.1000,0.0200,0.012,balancing
5040,-0.00561,-0.00556,-0.00560,0.0000,0.0300,-0.250,fault: no IMU samples
"""


def test_the_serial_log_becomes_a_run(tmp_path):
    (tmp_path / "raw.txt").write_text(LOG)
    source = FileSource(tmp_path / "raw.txt")
    rec = Recorder(source, tmp_path / "out.mcap", "estel", read_line)
    while not source.done:
        rec.step()
    rec.close()
    out = read(tmp_path / "out.mcap")
    t, vx = out.get("est.vx")
    assert not rec.refused and np.diff(t) == pytest.approx([0.02])
    assert vx == pytest.approx([0.02 + 0.045 * 0.1, 0.03])        # the body's speed, not the wheel's against the body
    assert out.get("est.pitch")[1] == pytest.approx([-0.0057, -0.0056])
    assert any("LED flash" in e["text"] for e in out.events)
