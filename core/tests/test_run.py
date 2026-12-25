"""A run survives the trip to disk, and most of it survives a crash."""

import math

import numpy as np
import pytest

from olivaw_twin.log import RunWriter, read


def make(path, n=2000):
    with RunWriter(path, "potro", "sim", scene={"bodies": []}, meta={"scenario": {"name": "flat"}}) as w:
        for i in range(n):
            t = i * 0.01
            w.write("truth", t, {"x": 0.2 * t, "pitch": math.sin(t)})
            if i % 10 == 0:
                w.write("battery", t, {"v": 11.1, "a": math.nan}, arrived=t + 0.02 + 0.001 * (i % 3))
            if i % 100 == 0:
                w.poses(t, [t, 0, 0, 1, 0, 0, 0])
        w.event(1.5, "push", "warn")
    return path


def test_round_trip(tmp_path):
    r = read(make(tmp_path / "a.mcap"))
    assert (r.robot, r.source, r.complete) == ("potro", "sim", True)
    assert r.duration == pytest.approx(19.99)
    t, x = r.get("truth.x")
    assert len(t) == 2000 and np.allclose(x, 0.2 * t)
    assert r.unit("truth.pitch") == "rad" and r.unit("battery.v") == "V"
    assert np.isnan(r.get("battery.a")[1]).all()                      # a missing number stays missing
    assert r.events == [{"t": 1.5, "level": "warn", "text": "push"}]
    assert r.poses.shape == (20, 7) and r.scene == {"bodies": []}
    lag = r.groups["battery"].arrived - r.groups["battery"].t
    assert np.allclose(lag, 0.021, atol=0.0011)
    assert np.isnan(r.at("truth.x", np.array([-1.0, 5.005, 99.0]))).tolist() == [True, False, True]


def test_a_cut_file_keeps_what_was_written(tmp_path):
    whole = make(tmp_path / "a.mcap").read_bytes()
    for part in (0.5, 0.8, 0.95):
        cut = tmp_path / f"cut{part}.mcap"
        cut.write_bytes(whole[:int(len(whole) * part)])
        r = read(cut)
        assert not r.complete
        assert len(r.get("truth.x")[0]) > 2000 * part * 0.35


def test_a_wrong_unit_is_refused(tmp_path):
    with RunWriter(tmp_path / "a.mcap", "potro", "sim") as w:
        with pytest.raises(ValueError, match="rad by contract"):
            w.declare("est", {"pitch": "deg"})
        with pytest.raises(ValueError, match="give its unit"):
            w.write("mystery", 0.0, {"q": 1.0})
        w.declare("mystery", {"q": "furlong"})
        w.write("mystery", 0.0, {"q": 1.0})
        with pytest.raises(ValueError, match="has the fields"):
            w.write("mystery", 0.1, {"other": 1.0})
    with pytest.raises(ValueError, match="source"):
        RunWriter(tmp_path / "b.mcap", "potro", "dream")
