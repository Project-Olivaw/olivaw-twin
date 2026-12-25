"""Talking to a robot's firmware: what is said when it cannot run, and when it does not like a message."""

import pytest

from olivaw_twin.sim import sitl


def test_what_is_missing_is_named(monkeypatch):
    with pytest.raises(sitl.SitlMissing, match="Clone the no-such-robot repo"):
        sitl.build("no-such-robot", "no-such-sitl")
    if sitl.available("estel", "estel-sitl"):
        sitl.build.cache_clear()
        monkeypatch.setattr(sitl.shutil, "which", lambda _: None)
        with pytest.raises(sitl.SitlMissing, match="cargo is not installed"):
            sitl.build("estel", "estel-sitl")


@pytest.mark.skipif(not sitl.available("estel", "estel-sitl"), reason="needs the estel repo next to this one, and cargo")
def test_an_error_is_raised_and_the_program_goes_on():
    fw = sitl.Sitl("estel", "estel-sitl")
    with pytest.raises(RuntimeError, match="t_ms is missing"):
        fw.ask({})
    assert fw.ask({"t_ms": 0, "accel": [0, 0, -8192], "gyro": [0, 0, 0]})["mode"] == "disarmed"
    fw.close()
    with pytest.raises(RuntimeError, match="has ended"):
        fw.ask({"t_ms": 4})
