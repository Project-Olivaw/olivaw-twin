"""The two drones flown by their own firmware: what it holds, and what it does when it cannot.
Simulated from end to end. No real drone has flown this firmware."""

from typing import Any

import numpy as np
import pytest

from olivaw_twin.fit import replay
from olivaw_twin.fit.calibrate import scenario_of
from olivaw_twin.log import read
from olivaw_twin.robots import scenarios
from olivaw_twin.sim import Params, simulate
from olivaw_twin.sim.flight import REASONS, STATES, Flight
from olivaw_twin.sim.multirotor import MOTORS, G, endurance, rotors

DRONES = ("drone", "minidrone")
both = pytest.mark.parametrize("name", DRONES)
UP = ((0.3, {"height": 1.0}),)


def fly(name: str, flight: Flight, seed: int = 0, **changes: float):
    """The run's log, and the robot at its end."""
    seen: list[Any] = []
    r = simulate(name, flight, params=Params.load(name, changes), seed=seed, stop_on_fall=False, on_start=seen.append)
    return r, seen[0]


def tilt(log: dict[str, np.ndarray]) -> np.ndarray:
    return np.degrees(np.arccos(np.clip(np.cos(log["truth.roll"]) * np.cos(log["truth.pitch"]), -1, 1)))


def weight(name: str) -> float:
    return Params.load(name)["total_mass_g"] / 1000 * G


# ---- it does its job


@both
def test_it_hovers_at_the_throttle_of_the_paper(name: str) -> None:
    p = Params.load(name)
    mo = p.hardware["motors"]
    log = fly(name, Flight("hover", 6.0, UP, noise=False, volts=p["thrust_at_v"]))[0].log
    end = log["truth.t"] > 5.0
    share = weight(name) / (4 * mo["max_thrust_n"])
    duty = float(rotors(p).duty_for(weight(name) / 4, p["thrust_at_v"]).max())
    assert sum(log[f"motor.f_{m}"][end].mean() for m in MOTORS) == pytest.approx(weight(name), rel=0.005)
    assert log["cmd.throttle"][end].mean() == pytest.approx(share, abs=0.005)
    assert np.mean([log[f"cmd.duty_{m}"][end].mean() for m in MOTORS]) == pytest.approx(duty, abs=0.005)
    assert np.all(log["fc.state"][end] == STATES.index("armed"))


@both
def test_it_holds_a_hover_and_survives_a_push(name: str) -> None:
    r, robot = fly(name, scenarios(name)["push"])                                       # type: ignore[arg-type]
    log, t = r.log, r.log["truth.t"]
    before, after = (t > 3.0) & (t < 4.0), t > 4.0
    assert not r.fell and not robot.landings
    assert np.degrees(np.std(log["truth.roll"][before])) < 0.5
    assert 2.0 < tilt(log)[after].max() < 25.0          # it was moved, and it did not go over
    assert log["truth.z"][after].min() > 0.7
    assert abs(np.degrees(log["est.roll"][-50:]).mean()) < 0.5


@both
def test_the_sticks_have_the_signs_of_the_contract(name: str) -> None:
    for stick, value, moves in (("roll", 0.15, "truth.vy"), ("pitch", 0.15, "truth.vx"), ("yaw_rate", 1.0, "truth.yaw")):
        up = {"height": 1.0}
        log = fly(name, Flight(stick, 3.6, ((0.3, up), (3.0, up | {stick: value})), noise=False))[0].log
        went = log[moves][-1] - log[moves][log["truth.t"] <= 3.0][-1]
        # left side up goes to the right (y negative); nose down goes forward; positive yaw turns left
        assert went * (-1 if stick == "roll" else 1) > 0.1, stick


# ---- it fails when it must, and the firmware does what its supervisor says


@both
def test_an_empty_battery_is_refused_on_the_ground(name: str) -> None:
    r, robot = fly(name, Flight("empty", 2.0, UP, charge=0.05))
    assert robot.answer == "battery_low"
    assert np.all(r.log["cmd.duty_m1"] == 0.0) and r.log["truth.z"].max() == pytest.approx(robot.foot, abs=1e-3)


@both
def test_a_pack_that_sags_under_load_brings_it_down(name: str) -> None:
    """Allowed to arm, because the rule looks at a pack at rest; then the failsafe starts in the air."""
    r, robot = fly(name, Flight("tired", 6.0, UP, charge=0.15))
    assert robot.answer == "ok"
    assert int(r.log["fc.reason"][-1]) == REASONS.index("battery") and int(r.log["fc.state"][-1]) == STATES.index("disarmed")


@both
def test_too_much_payload_stays_on_the_floor(name: str) -> None:
    r, robot = fly(name, Flight("heavy", 3.0, UP, payload_g=60.0, payload_mm=(0.0, 0.0, -10.0)))
    assert r.log["truth.z"].max() - robot.foot < 0.01
    assert max(r.log[f"cmd.duty_{m}"][-1] for m in MOTORS) > 0.99
    assert int(r.log["fc.state"][-1]) == STATES.index("armed")          # the firmware does not notice


@both
def test_a_dead_motor_turns_it_over_and_the_tilt_rule_stops_the_rest(name: str) -> None:
    r, robot = fly(name, Flight("dead", 6.0, UP, faults=((4.0, 1, 0.0),)))
    log, t = r.log, r.log["truth.t"]
    off = float(t[np.argmax((t > 4.0) & (log["fc.state"] == STATES.index("disarmed")))])
    assert r.fell and max(robot.landings) > 2.5
    assert int(log["fc.reason"][-1]) == REASONS.index("tilt")
    assert 4.05 < off < 4.6
    # M1 is front right: the front right corner goes down (roll positive, pitch positive)
    first = (t > 4.0) & (t < 4.15)
    assert log["truth.roll"][first][-1] > 0.05 and log["truth.pitch"][first][-1] > 0.05


@both
def test_a_lost_link_ramps_down(name: str) -> None:
    safety = Params.load(name).hardware["safety"]
    r, robot = fly(name, Flight("quiet", 7.5, ((0.3, {"height": 0.5}),), silent_from=4.0))
    t, state = r.log["truth.t"], r.log["fc.state"]
    began = float(t[np.argmax(state == STATES.index("failsafe"))]) - 4.0
    off = float(t[np.argmax((t > 4.0) & (state == STATES.index("disarmed")))]) - 4.0
    assert began == pytest.approx(safety["link_timeout_ms"] / 1000, abs=0.05)
    assert off - began == pytest.approx(safety["failsafe_ramp_ms"] / 1000, abs=0.05)
    assert len(robot.landings) >= 1 and robot.landings[0] < 2.5         # from half a metre: the limit of the repos' tests


# ---- the tether, flight time, and the way back in


@both
def test_on_the_tether_it_can_roll_and_nothing_else(name: str) -> None:
    r, _ = fly(name, scenarios(name)["tether"])                                         # type: ignore[arg-type]
    log, t = r.log, r.log["truth.t"]
    assert np.abs(log["truth.pitch"]).max() < 0.01 and np.abs(log["truth.yaw"]).max() < 0.01
    assert np.ptp(log["truth.z"]) < 1e-3
    assert np.degrees(log["est.roll"][(t > 2.8) & (t < 3.0)]).mean() == pytest.approx(10.0, abs=4.0)
    assert max(log[f"motor.f_{m}"].max() for m in MOTORS) * 4 < 1.5 * weight(name)


@both
def test_flight_time_on_paper_is_the_flight_time_in_flight(name: str) -> None:
    p = Params.load(name)
    paper = endurance(p, p.hardware["battery"]["critical_v"])
    assert 60 < paper["seconds"] < 1800
    log = fly(name, Flight("hover", 7.0, UP, noise=False))[0].log
    end = log["truth.t"] > 6.0
    k = int(np.searchsorted(paper["t"], 6.5))
    assert log["battery.a"][end].mean() == pytest.approx(float(paper["amps"][k]), rel=0.04)
    assert log["battery.v"][end].mean() == pytest.approx(float(paper["volts"][k]), abs=0.03)
    with pytest.raises(ValueError):
        endurance(Params.load(name, {"pack_ohm": 0.25 if name == "minidrone" else 0.3, "motor_a_per_n": 13.0}), 3.2)


@pytest.mark.parametrize("name,flight", [("drone", "roll-step"), ("minidrone", "tether")])
def test_cmd_in_cmd_out(tmp_path: Any, name: str, flight: str) -> None:
    """The sticks of a run, given back: the same flight, in the same place."""
    want = scenarios(name)[flight].with_(pushes=(), knocks=(), noise=False)
    simulate(name, want, out=tmp_path / "a.mcap")
    run = read(tmp_path / "a.mcap")
    again = scenario_of(run)
    assert isinstance(again, Flight) and again.tether == (flight == "tether")
    simulate(name, again.with_(noise=False), policy=replay(run), out=tmp_path / "b.mcap")
    twin = read(tmp_path / "b.mcap")
    a, b = run.get("truth.roll")[1], twin.get("truth.roll")[1]
    n = min(len(a), len(b))
    assert np.degrees(np.abs(a[:n] - b[:n])).max() < 0.05
    assert np.abs(run.get("truth.z")[1][:n] - twin.get("truth.z")[1][:n]).max() < 0.005
