"""Can the calibration find numbers it was not told? A second simulation plays the real robot, with
other numbers inside, noisy sensors, and only the signals a real robot and a camera would give."""

import numpy as np
import pytest

from olivaw_twin.fit import calibrate, compare
from olivaw_twin.fit.calibrate import gap
from olivaw_twin.log import edit, read
from olivaw_twin.sim import LIBRARY, Params, simulate

HIDDEN = {"drive_efficiency": 0.78, "foot_friction": 0.5}
SEEN = ("cmd.", "imu.", "est.", "battery.", "crank.", "truth.x")


def stand_in(tmp_path, name, scenario, seed):
    raw = tmp_path / f"{name}-raw.mcap"
    simulate("potro", scenario, params=Params.load("potro", HIDDEN), seed=seed, out=raw)
    return edit.write(read(raw), tmp_path / f"{name}.mcap", keep=lambda s: s.startswith(SEEN), source="real")


def test_a_run_against_itself_has_no_gap(tmp_path):
    a = stand_in(tmp_path, "a", LIBRARY["start-stop"].with_(seconds=4.0), 1)
    late = edit.write(read(a), tmp_path / "late.mcap", start=0.3)
    c = compare(read(a), read(late))
    assert c.lag == pytest.approx(0.3, abs=0.011) and c.correlation > 0.95
    assert c.score() < 0.05 and not c.warnings
    assert max(r.off for r in c.rows if r.signal == "truth.x") < 0.01


def test_the_true_numbers_leave_no_gap(tmp_path):
    """A replay that starts its commands late, or in another place, would push every calibration off."""
    a = stand_in(tmp_path, "a", LIBRARY["start-stop"].with_(seconds=4.0), 1)
    assert gap("potro", str(a), HIDDEN, ["crank.speed", "truth.x", "battery.a"]) == pytest.approx([0, 0, 0], abs=1e-3)


def test_calibration_finds_the_hidden_numbers(tmp_path):
    fit_on = stand_in(tmp_path, "a", LIBRARY["flat"].with_(seconds=4.0), 1)
    check_on = stand_in(tmp_path, "b", LIBRARY["start-stop"].with_(seconds=5.0), 2)
    f = calibrate([fit_on], list(HIDDEN), ["crank.speed", "truth.x", "est.roll", "est.pitch", "battery.a"],
                  check=[check_on], generations=4)
    print(f.table())
    got = {r.name: r.after for r in f.found}
    assert got["drive_efficiency"] == pytest.approx(0.78, abs=0.07)
    assert got["foot_friction"] == pytest.approx(0.5, abs=0.15)
    # the bar set in the roadmap (P5, milestone 2): at least half of the error gone, on data not used to fit
    assert f.checked_after is not None and f.checked_before is not None
    assert f.checked_after < 0.5 * f.checked_before


def test_rules_of_the_calibration(tmp_path):
    a = stand_in(tmp_path, "a", LIBRARY["flat"].with_(seconds=2.0), 1)
    with pytest.raises(ValueError, match="no range"):
        calibrate([a], ["total_mass_g"], ["crank.speed"])
    with pytest.raises(ValueError, match="both fit"):
        calibrate([a], ["foot_friction"], ["crank.speed"], check=[a])


def test_lines_become_a_run(tmp_path):
    text = tmp_path / "x.jsonl"
    text.write_text('{"olivaw":1,"robot":"estel","source":"sim","units":{"odd":{"q":"furlong"}}}\n'
                    '{"g":"est","t":0.0,"v":{"pitch":0.1}}\n{"g":"est","t":0.1,"v":{"pitch":null}}\n'
                    '{"g":"odd","t":0.1,"v":{"q":2}}\n{"e":"armed","t":0.05}\n')
    r = read(edit.from_lines(text, tmp_path / "x.mcap"))
    assert r.robot == "estel" and r.unit("odd.q") == "furlong" and r.events[0]["text"] == "armed"
    assert np.isnan(r.get("est.pitch")[1][1])
    text.write_text('{"olivaw":1,"robot":"estel","source":"sim"}\n{"g":"est","t":0.0,"v":{"nope":}}\n')
    with pytest.raises(ValueError, match="line 2"):
        edit.from_lines(text, tmp_path / "y.mcap")
