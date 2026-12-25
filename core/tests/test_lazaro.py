"""Lazaro here against Lazaro in the simulator its policies were trained in, episode by episode."""

import json
import math
from pathlib import Path

import numpy as np
import pytest

from olivaw_twin.robots import scenarios
from olivaw_twin.robots.lazaro.model import Model
from olivaw_twin.robots.lazaro.parts import Chip, Port
from olivaw_twin.sim import Params, Scenario, simulate
from olivaw_twin.sim.sitl import available

pytestmark = pytest.mark.skipif(not available("lazaro", "lazaro-sitl"), reason="needs the lazaro repo next to this one, and cargo")

EPISODES = json.loads((Path(__file__).parent / "data" / "lazaro_episodes.json").read_text())["episodes"]


def dressed(drawn: dict) -> Model:
    """The robot with the masses, servos, chip and supply that its own simulator drew at random."""
    r = Model(Params.load("lazaro"), Scenario("knock"))
    for i, name in enumerate(("body", "link1", "beam")):
        b = r.m.body(name).id
        r.m.body_mass[b], r.m.body_inertia[b], r.m.body_ipos[b] = drawn["mass"][i], drawn["inertia"][i], drawn["ipos"][i]
    r.m.geom_friction[:, 0] = drawn["mu"]
    r.m.dof_damping[r.vadr] = drawn["damping"]
    r.servo.stall_nm = np.array(drawn["stall"])
    r.servo.kp = r.servo.stall_nm / np.array(drawn["full"])
    r.servo.deadband, r.servo.latency = np.array(drawn["dead"]), drawn["latency"]
    r.no_load, r.cable = np.array(drawn["no_load"]), np.array(drawn["cable"])
    rng = np.random.default_rng(0)
    rng.bit_generator.state = {**rng.bit_generator.state, "state": drawn["rng"]}
    r.chip = Chip(r.p.hardware["imu"], rng, drawn["noise"], np.array(drawn["accel_bias"]), np.array(drawn["gyro_bias"]),
                  np.array(drawn["mount"]))
    r.port = Port(r.port.volts, drawn["ohm"], r.port.board_a, drawn["limit_a"], r.port.hold_s)
    r.boot()
    return r


def knock_over(r: Model, seed: int) -> list[tuple[str, int]]:
    """`lazaro_sim.sitl.eval_auto_getup`: a random pose, then flicks until it falls, then 12 s to get up."""
    rng, told = np.random.default_rng(seed), []

    def run(seconds: float) -> None:
        for _ in range(round(seconds * r.control_hz)):
            r.control({})
            told.extend((text.split()[0], int(text.split()[1])) for text, _ in r.events())
            r._run(1 / r.control_hz)

    j1, j2 = rng.uniform(-60, 60, 2)
    r.fw.send({"t": "cmd", "seq": 0, "op": "pose", "a": int(j1 * 100), "b": int(j2 * 100)})
    run(0.4)
    side = 1.0 if rng.random() < 0.5 else -1.0
    for k in range(6):
        if any(kind == "fell" for kind, _ in told):
            break
        r.d.qvel[4] += side * (float(rng.uniform(7.0, 9.0)) + 1.5 * k)
        run(1.0)
    run(12.0)
    return told


@pytest.mark.parametrize("e", EPISODES, ids=lambda e: str(e["seed"]))
def test_same_episode_as_in_its_own_simulator(e):
    """Episodes that rounding does not change. The same fall, the same outcome, the same time to get up."""
    r = dressed(e["drawn"])
    told = knock_over(r, e["seed"])
    own = [tuple(x) for x in e["own"]["events"]]
    assert [kind for kind, _ in told] == [kind for kind, _ in own]
    assert [a for _, a in told] == pytest.approx([a for _, a in own], abs=100)
    assert math.cos(r.tilt_angle()) == pytest.approx(e["own"]["up"], abs=0.05)
    assert r.port.top_a == pytest.approx(e["own"]["peak_a"], rel=0.05)


@pytest.mark.parametrize("name", ["knock", "knock-back"])
def test_falls_and_gets_up_by_itself(name):
    m = simulate("lazaro", scenarios("lazaro")[name]).metrics
    assert (m["falls"], m["getups"]) == (1, 1)
    assert m["tilt_max_deg"] > 80 and 300 < m["getup_ms"] < 3000


def test_it_can_fail():
    """Servos too weak to lift its own weight never get it up."""
    m = simulate("lazaro", scenarios("lazaro")["knock"], params=Params.load("lazaro", {"servo_stall_nm": 0.005})).metrics
    assert (m["falls"], m["getups"]) == (1, 0)


def test_standing_still_reads_gravity():
    log = simulate("lazaro", scenarios("lazaro")["stand"]).log
    assert log["imu.az"].mean() == pytest.approx(9.81, abs=0.05)
    assert abs(log["est.pitch"]).max() < math.radians(2)
    assert log["cmd.enable"].min() == 1.0


def test_a_recorded_run_goes_straight_to_the_servos():
    """The goals its firmware logged, given back to the model, move the arm the same way without the firmware."""
    first = simulate("lazaro", scenarios("lazaro")["steps"]).log
    t = first["cmd.t"]

    def again(now: float, _: dict[str, float]) -> dict[str, float]:
        i = int(np.searchsorted(t, now + 0.015)) - 1       # the log shows a goal 10 ms after it was given
        return {k: float(first[f"cmd.{k}"][i]) for k in ("goal_j1", "goal_j2", "enable")}

    second = simulate("lazaro", scenarios("lazaro")["steps"], policy=again).log
    assert np.abs(first["joint.q_j2"]).max() > math.radians(35)
    assert np.abs(first["joint.q_j2"] - second["joint.q_j2"]).max() < math.radians(0.5)


def test_numbers_that_are_also_in_its_hardware_file():
    p = Params.load("lazaro")
    hw = p.hardware
    grams = sum(hw[k]["mass_g"] for k in ("base", "servo1_mount", "link1", "beam"))
    for name, there in (("total_mass_g", grams), ("floor_friction", hw["contact"]["friction"]),
                        ("servo_stall_nm", hw["servo"]["stall_torque_nm"]), ("servo_no_load_dps", hw["servo"]["no_load_speed_dps"]),
                        ("servo_full_error_deg", hw["servo"]["full_drive_error_deg"]),
                        ("servo_deadband_deg", hw["servo"]["deadband_deg"]),
                        ("servo_friction_nm", hw["servo"]["frictionloss_nm"]), ("latency_ms", sum(hw["control"]["latency_ms"]) / 2),
                        ("supply_ohm", hw["power"]["source_resistance_ohm"]), ("port_limit_a", hw["power"]["port_limit_a"])):
        if p.table[name].status not in ("measured", "fitted"):
            assert p[name] == pytest.approx(there), name
