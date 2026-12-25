"""The rover's physics and its firmware against independent results: paper, the CAD's scales, its older simulator."""

import importlib
import math

import mujoco
import numpy as np
import pytest
from scipy.optimize import fsolve

from olivaw_twin.links import FileSource, Recorder
from olivaw_twin.log import read
from olivaw_twin.robots.rover.model import WHEELS, Model
from olivaw_twin.robots.rover.reader import read_line
from olivaw_twin.sim import Params, Scenario, simulate
from olivaw_twin.sim.sitl import REPOS, available

pytestmark = pytest.mark.skipif(not available("olivaw-rover", "rover-sitl"),
                                reason="needs the olivaw-rover repo next to this one, and cargo")
G, R, BASE, TRACK, EDGE = 9.81, 0.040, 0.144, 0.188, 0.0125


@pytest.fixture(scope="module")
def old():
    """The robot's older simulator: `old("control")` and so on."""
    with pytest.MonkeyPatch.context() as mp:
        mp.syspath_prepend(str(REPOS / "olivaw-rover/sim/src"))
        yield lambda name: importlib.import_module(f"rover_sim.{name}")


def run(scenario, on_start=None, policy=None, **changes):
    """(result, the robot at the end)"""
    kept = []

    def start(r):
        kept.append(r)
        if on_start:
            on_start(r)

    return simulate("rover", scenario, params=Params.load("rover", changes), on_start=start, policy=policy), kept[0]


def spin(turn=0.3, seconds=5.0, **changes):
    return run(Scenario("spin", seconds, ((0.5, {"turn": turn}),)), **changes)


def side(log, name, a, b, when):
    return (log[f"{name}_{a}"][when].mean() + log[f"{name}_{b}"][when].mean()) / 2


def track_factor(log):
    """Effective track over the drawn one: how much faster the wheels must run than a car without slip."""
    when = log["truth.t"] > 2.5
    rims = (side(log, "wheel.w", "fr", "rr", when) - side(log, "wheel.w", "fl", "rl", when)) * R
    return rims / (TRACK * log["truth.wz"][when].mean())


def paper_track_factor(com_x=0.0):
    """Dry friction by hand: a steady spin leaves the floor no net side force and no net moment.

    Unknown are the rims' speed and the centre of the turn. Each tyre touches on its two edges.
    Friction and weight drop out: only the proportions of the robot and its centre of mass count.
    """
    touch = [(f * BASE / 2, s * TRACK / 2 + e, s, 0.5 + f * com_x / BASE) for f in (1, -1) for s in (1, -1) for e in (EDGE, -EDGE)]

    def net(v):
        rim, x0, y0 = v
        total = np.zeros(3)
        for x, y, s, load in touch:
            slip = np.array([s * rim - (y - y0), x - x0])
            fx, fy = -load * slip / np.hypot(*slip)
            total += fx, fy, x * fy - y * fx
        return total

    return fsolve(net, (0.8 * TRACK, com_x, 0.0))[0] / (TRACK / 2)


# ---- the machine

def test_sizes_and_masses_are_the_files():
    r = Model(Params.load("rover"), Scenario("s", 1.0), 0)
    at = {w: r.d.body(f"wheel_{w}").xpos for w in WHEELS}
    assert at["fl"][0] - at["rl"][0] == pytest.approx(BASE) and at["fl"][1] - at["fr"][1] == pytest.approx(TRACK)
    assert at["rr"][2] == pytest.approx(R)
    assert sum(r.m.body_mass) == pytest.approx(2.033, abs=1e-6)
    assert r.centre_of_mass() * 1000 == pytest.approx([11.2, -0.9, 88.8], abs=1e-3)


def test_the_floor_carries_it_steadily():
    """Front and rear axle as a lever says, and no wheel may bounce while all four slide."""
    loads = []

    def watch(r):
        tyres = [r.m.geom(f"tyre_{w}").id for w in WHEELS]
        act = r.actuate

        def actuate():
            act()
            if r.t > 2:
                loads.append([r.floor_force([t]) for t in tyres])

        r.actuate = actuate

    spin(turn=0.5, seconds=2.5, on_start=watch)
    fl, rl, fr, rr = np.mean(loads, axis=0)
    assert fl + rl + fr + rr == pytest.approx(2.033 * G, rel=0.01)
    assert (fl + fr) / (fl + rl + fr + rr) == pytest.approx(0.5 + 11.2 / 144, abs=0.02)
    assert np.std(loads, axis=0).max() < 0.2


def test_rolling_down_keeps_its_energy():
    """Motors off, no friction in the axles: what the height gives, the speed takes, rotors included."""
    params = Params.load("rover", {"drive_friction_nm": 0.0, "floor_friction": 1.3})
    r = Model(params, Scenario("ramp", 1.0, ground="ramp", ramp_deg=10, start_m=-0.6), 0)
    a = math.radians(10)
    r.d.qpos[:3], r.d.qpos[3:7] = [0.4, 0, math.tan(a) * 1.0], [math.cos(a / 2), 0, -math.sin(a / 2), 0]
    r.m.opt.enableflags |= int(mujoco.mjtEnableBit.mjENBL_ENERGY)
    energy, speed = [], []
    for _ in range(2000):
        mujoco.mj_step(r.m, r.d)
        energy.append(float(r.d.energy.sum()))
        speed.append(float(np.linalg.norm(r.d.qvel[:3])))
    # after the tyres have settled: a = m g sin / (m + wheels and rotors at the rim)
    rolling = 2.033 + 4 * (0.000062 + 800e-9 * 46.8**2) / R**2
    assert (speed[1600] - speed[400]) / 0.6 == pytest.approx(2.033 * G * math.sin(a) / rolling, rel=0.02)
    assert abs(energy[1600] - energy[400]) < 0.03 * 0.5 * rolling * speed[1600] ** 2


# ---- driving

def test_full_stick_is_what_the_motors_can_give():
    """500 mm/s are asked for. The line of the seller's motor minus its friction gives less on this battery."""
    out, r = run(Scenario("go", 4.0, ((0.3, {"drive": 1.0}),)))
    volts = 11.4 - 0.05 * out.log["battery.a"][-1]
    rim = 128 * 2 * math.pi / 60 * (volts / 12 - 0.03 / 0.588) * R
    late = out.log["truth.t"] > 3
    assert side(out.log, "wheel.w", "fl", "rr", late) * R == pytest.approx(rim, rel=0.01)
    assert out.log["cmd.duty_left"][-1] > 0.99 and 0.46 < out.log["truth.vx"][late].mean() < 0.49
    full, _ = run(Scenario("go", 4.0, ((0.3, {"drive": 1.0}),)), battery_v=12.6)
    assert full.log["truth.vx"][-1] == pytest.approx(0.5, rel=0.01) and r.said["faults"] == 0


def test_the_speed_loop_does_what_the_older_model_says(old):
    """Same gains, same ramp, two motors: a first-order one there, a rotor behind a gearbox here."""
    control, p = old("control"), old("params").load()
    pi, motor = control.SpeedPi(control.design(p), p.tick_s), control.Motor(p.motor_gain_m_s * 1000, p.motor_tau_s, 80.0, 0.95)
    ref, theirs = 0.0, []
    for _ in range(100):
        ref = min(300.0, ref + 30.0)        # the firmware's ramp: 60 per mille of 500 mm/s a tick
        theirs.append(motor.step(pi.step(ref, motor.speed), p.tick_s))
    out, _ = run(Scenario("go", 2.0, ((0.0, {"drive": 0.6}),), noise=False))
    ours = np.interp(np.arange(1, 101) * 0.02, out.log["truth.t"], out.log["wheel.w_fl"] * R * 1000)
    assert ours[-20:] == pytest.approx(300, abs=3) and np.array(theirs[-20:]) == pytest.approx(300, abs=3)
    assert ours.max() < 1.08 * 300          # it overshoots by 13 mm/s where the older one does by 1
    assert np.abs(ours - theirs).max() < 60


def test_turning_in_place_scrubs_as_on_paper(old):
    """Skid steer: the wheels turn half as much again as a car without slip would need."""
    point, edges, heavy_nose = 1 + (BASE / TRACK) ** 2, paper_track_factor(), paper_track_factor(0.0112)
    assert point == pytest.approx(1.587, abs=0.001) and edges == pytest.approx(1.609, abs=0.001)
    assert heavy_nose == pytest.approx(1.502, abs=0.001)
    for mu in (0.4, 1.0):       # on paper the grip does not matter, only the proportions
        out, _ = spin(floor_friction=mu, com_x_mm=0.0, com_y_mm=0.0)
        assert track_factor(out.log) == pytest.approx(edges, rel=0.02)
    out, _ = spin()
    assert track_factor(out.log) == pytest.approx(heavy_nose, rel=0.04)
    assert old("model").Truth().track_factor == 1.45                    # its guess, a little under both
    # torque at a wheel: the forward share of the sliding friction, and the axle's own
    when, slip = out.log["truth.t"] > 2.5, math.hypot(BASE**2 / (2 * TRACK), BASE / 2)
    by_hand = 0.7 * 2.033 * G / 4 * BASE**2 / (2 * TRACK) / slip * R + 0.03
    assert np.mean([np.abs(out.log[f"motor.tau_{w}"][when]).mean() for w in WHEELS]) == pytest.approx(by_hand, rel=0.05)


def test_the_wheels_alone_lose_the_heading_and_the_filter_keeps_it():
    """The reason for the gyro and the filter: uncalibrated wheels count half a turn too much on every turn."""
    out, _ = spin(turn=0.4, seconds=8.0)
    true, wheels, fused = (np.unwrap(out.log[k])[-1] for k in ("truth.yaw", "odom.yaw", "est.yaw"))
    assert math.degrees(true) > 500
    assert 1.4 < wheels / true < 1.65
    assert fused == pytest.approx(true, rel=0.03)           # what is left is the gyro's own 2 percent of scale
    square = (*((1.0 + 3 * k, {"drive": 0.6}) for k in range(4)), *((2.5 + 3 * k, {"turn": 0.3}) for k in range(4)))
    out, _ = run(Scenario("square", 13.0, tuple(sorted(square, key=lambda c: c[0]))))
    end = {g: np.array([out.log[f"{g}.x"][-1], out.log[f"{g}.y"][-1]]) for g in ("truth", "odom", "est")}
    assert np.linalg.norm(end["est"] - end["truth"]) < 0.1 < 0.4 < np.linalg.norm(end["odom"] - end["truth"])


@pytest.mark.parametrize("bias", [0.3, 5.0])
def test_the_filter_learns_the_gyro_s_bias_while_it_stands(bias):
    """5 deg/s is the chip's worst case, four times what the filter's prior expects."""
    out, _ = run(Scenario("go", 6.0, ((0.5, {"drive": 0.5}),)), gyro_bias_dps=bias)
    assert out.log["est.yaw"][-1] == pytest.approx(out.log["truth.yaw"][-1], abs=math.radians(0.5))
    assert abs(math.degrees(out.log["odom.yaw_gyro"][-1])) > bias * 6


# ---- limits

def climb(deg, **changes):
    return run(Scenario("ramp", 3.0, ((0.3, {"drive": 1.0}),), ground="ramp", ramp_deg=deg), **changes)


def test_it_climbs_until_the_tyres_slip():
    """The motors have plenty: the end is the grip, at atan(0.4) = 22 degrees on this floor."""
    out, r = climb(15, floor_friction=0.4)
    assert out.log["truth.vx"][-1] > 0.3 and out.log["truth.z"].max() > 0.15 and r.said["faults"] == 0
    out, r = climb(27, floor_friction=0.4)
    late = out.log["truth.t"] > 2.5
    assert not out.fell and out.log["truth.z"].max() < 0.1 and abs(out.log["truth.vx"][late].mean()) < 0.1
    # all four wheels spin alike, so its odometry drives on up the hill, and nothing contradicts it
    assert side(out.log, "wheel.w", "fl", "rr", late) * R > 0.4 and r.said["faults"] == 0
    assert out.log["est.x"][-1] > out.log["truth.x"][-1] + 0.5


def test_with_enough_grip_it_goes_over_backwards():
    """Standing still it would tip at atan((72 + 11.2) / 88.8) = 43 degrees; driving up, a little before."""
    assert not climb(30, floor_friction=1.0)[0].fell
    assert climb(41, floor_friction=1.0)[0].fell


def test_a_robot_that_cannot_move_stops_trying():
    """Shorted, not released: at rest a shorted motor draws nothing, and on a slope it brakes."""
    out, r = run(Scenario("go", 2.0, ((0.3, {"drive": 1.0}),)), on_start=lambda r: setattr(r.motor, "stall_nm", 0.02))
    assert abs(out.log["truth.x"][-1]) < 0.005
    assert r.said["faults"] == 1 and r.said["actuation"] == "brake" and out.log["cmd.enable"][-1] == 1
    assert abs(out.log["motor.a_fl"][-1]) < 0.01


def on_the_ramp(deg):
    """In the middle of a ramp that starts at -0.75 m, nose up."""
    a = math.radians(deg)

    def place(r):
        r.d.qpos[:3] = [-0.75 + 0.75 * math.cos(a), 0, 0.75 * math.sin(a) + 0.0005]
        r.d.qpos[3:7] = [math.cos(a / 2), 0, -math.sin(a / 2), 0]

    return place


def ask_with(r, change):
    """Put `change(message)` between the robot and its firmware. Its clock is 2 s ahead of the run."""
    ask = r.fw.ask
    r.fw.ask = lambda m: ask(change(m, m["t_ms"] / 1000 - 2.02))


def creep(deg, damping=0.5884 / (128 * 2 * math.pi / 60)):
    """m/s down a slope with shorted motors, by hand: what the friction does not carry, the back-EMF does."""
    return max(0.0, 2.033 * G * math.sin(math.radians(deg)) * R / 4 - 0.03) / damping * R


@pytest.mark.parametrize("deg", [5, 10, 15, 20])
def test_without_a_command_the_shorted_motors_hold_it_back(deg):
    """The link dies on a slope. Friction holds up to 8.7 degrees, and beyond that it creeps and does not roll."""
    def silence(r):
        on_the_ramp(deg)(r)
        ask_with(r, lambda m, t: {k: v for k, v in m.items() if k != "drive" or t < 1.0})

    out, r = run(Scenario("ramp", 5.0, ((0.2, {"drive": 0.4}),), ground="ramp", ramp_deg=deg, start_m=-0.75), on_start=silence)
    assert r.said["actuation"] == "brake" and r.said["duty"] == [0, 0]
    assert math.degrees(math.asin(4 * 0.03 / R / (2.033 * G))) == pytest.approx(8.7, abs=0.1)
    down = -out.log["truth.vx"][-1] / math.cos(math.radians(deg))
    assert down == pytest.approx(creep(deg), abs=0.002)


def test_after_an_over_current_it_is_released_and_rolls():
    """The one fault that opens the bridges: a closed switch could be part of the short circuit."""
    def short(r):
        on_the_ramp(15)(r)
        ask_with(r, lambda m, t: m | {"current_ma": [4500, 0]} if 1.0 < t < 1.4 else m)

    out, r = run(Scenario("ramp", 3.0, ((0.2, {"drive": 0.4}),), ground="ramp", ramp_deg=15, start_m=-0.75), on_start=short)
    assert r.said["faults"] == 2 and r.said["actuation"] == "coast" and out.log["cmd.enable"][-1] == 0
    assert out.log["truth.vx"].min() < -0.3


def held_fast(r):
    """Wedged between two chairs from 1 s on: the wheels may turn, the robot may not."""
    act = r.actuate

    def actuate():
        act()
        if r.t > 1.0:
            r.m.dof_damping[[0, 1, 5]] = 2e3

    r.actuate = actuate


def test_it_notices_wheels_that_the_gyro_contradicts():
    out, r = run(Scenario("wedged", 5.0, ((0.3, {"drive": 0.5, "turn": 0.3}),)), on_start=held_fast)
    assert r.said["faults"] == 32 and r.said["actuation"] == "brake" and abs(out.log["wheel.w_fr"][-1]) < 0.1


def test_wheels_spinning_straight_stay_unseen():
    """Four wheels alike against a wall: neither the gyro nor the current can tell. The robot's docs/safety.md says so."""
    out, r = run(Scenario("wall", 5.0, ((0.3, {"drive": 0.6}),)), on_start=held_fast)
    assert r.said["faults"] == 0 and out.log["est.x"][-1] > out.log["truth.x"][-1] + 1.0


@pytest.mark.parametrize("draw", range(4))
def test_a_curve_over_the_edge_of_a_ramp_is_not_slip(draw):
    """The hardest honest case: only some of the wheels carry the robot there, and it does not follow them."""
    rng = np.random.default_rng(draw)
    changes = dict(floor_friction=float(rng.uniform(0.6, 1.3)), com_x_mm=float(rng.uniform(-10, 35)))
    _, r = run(Scenario("edge", 4.0, ((0.3, {"drive": 0.5, "turn": 0.2}),), ground="ramp", ramp_deg=8, start_m=0.12), **changes)
    assert r.said["faults"] == 0


@pytest.mark.parametrize("volts", [12.6, 11.4, 10.5])
def test_a_low_battery_does_not_bend_the_path(volts):
    """400 and 500 mm/s are asked for. The weaker side gives all it has, and the other one waits for it."""
    out, _ = run(Scenario("curve", 5.0, ((0.3, {"drive": 0.9, "turn": 0.1}),)), battery_v=volts)
    late = out.log["truth.t"] > 3
    left, right = side(out.log, "wheel.w", "fl", "rl", late) * R, side(out.log, "wheel.w", "fr", "rr", late) * R
    assert left / right == pytest.approx(0.8, abs=0.01) and out.log["cmd.duty_right"][-1] > 0.98


def test_playing_the_commands_again_gives_the_same_run():
    first, _ = run(Scenario("go", 4.0, ((0.5, {"drive": 0.6, "turn": 0.2}), (2.5, {"drive": -0.3}))))
    log = first.log

    def again(t, _):
        i = min(int(np.searchsorted(log["cmd.t"], t + 1e-6)), len(log["cmd.t"]) - 1)
        return {k.removeprefix("cmd."): v[i] for k, v in log.items() if k.startswith("cmd.") and k != "cmd.t"}

    second, _ = run(Scenario("go", 4.0), policy=again)
    for k in ("truth.x", "truth.y", "truth.yaw"):
        assert second.log[k][-1] == pytest.approx(log[k][-1], abs=0.02)


def test_saved_messages_become_a_run(tmp_path):
    """`odom_raw` from the firmware itself, half a turn of the wheels against each other."""
    (tmp_path / "raw.jsonl").write_text(
        '{"t_ms": 1000, "counts": [0, 0, 0, 0], "gyro_yaw_e4rad": 0}\n'
        '{"t_ms": 1100, "counts": [-1030, -1029, 1029, 1030], "gyro_yaw_e4rad": 8900}\nnot a message\n')
    source = FileSource(tmp_path / "raw.jsonl")
    rec = Recorder(source, tmp_path / "out.mcap", "rover", read_line)
    while not source.done:
        rec.step()
    rec.close()
    out = read(tmp_path / "out.mcap")
    t, yaw = out.get("odom.yaw")
    assert not rec.refused and np.diff(t) == pytest.approx([0.1])
    assert yaw[-1] == pytest.approx(2 * math.pi * R / TRACK, rel=1e-3)
    assert out.get("wheel.angle_fr")[1][-1] == pytest.approx(math.pi, rel=1e-3)
    assert out.get("odom.yaw_gyro")[1][-1] == pytest.approx(0.89)
