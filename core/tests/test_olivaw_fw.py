"""The real tables of the car's and POTRO's firmware (olivaw-fw), through the real recorder."""

import shutil
import subprocess
from pathlib import Path

import numpy as np
import pytest

from olivaw_twin.links import FileSource, Recorder
from olivaw_twin.log import read

FW = Path(__file__).resolve().parents[3] / "olivaw-fw"
pytestmark = pytest.mark.skipif(not (FW / "olivaw-report").is_dir() or shutil.which("cargo") is None,
                                reason="needs the olivaw-fw repo next to this one, and cargo")


@pytest.fixture(params=["potro", "car"])
def run(request, tmp_path):
    raw = tmp_path / "raw.bin"
    with raw.open("wb") as f:
        subprocess.run(["cargo", "run", "-q", "-p", "olivaw-report", "--example", "pretend", "--", request.param],
                       cwd=FW, stdout=f, check=True, timeout=240)
    src = FileSource(raw)
    rec = Recorder(src, tmp_path / "out.mcap")
    while not src.done:
        rec.step()
    rec.close()
    assert not rec.refused and rec.device.lost == 0
    return read(tmp_path / "out.mcap")


def test_what_the_firmware_says_is_what_the_file_holds(run):
    assert run.source == "real" and run.complete
    duty = "cmd.duty" if run.robot == "potro" else "cmd.duty_left"
    t, v = run.get(duty)
    assert v.max() == pytest.approx(0.5) and v[-1] == 0
    assert np.ptp(t[v > 0.4]) == pytest.approx(5.98, abs=0.03)
    assert run.get("battery.v")[1] == pytest.approx(11.73)
    texts = [e["text"] for e in run.events]
    assert "app connected" in texts and "no more commands: motors stopped" in texts
    assert sum("batt 11730 mV" in x for x in texts) >= 9          # the log shares the cable


def test_the_recorder_works_out_the_tilt_the_robot_does_not_send(run):
    assert np.degrees(run.get("est.pitch")[1][-1]) == pytest.approx(10, abs=0.1)
    assert run.end["est"].startswith("worked out by the recorder")
    size = np.sqrt(sum(run.get(f"imu.a{x}")[1][-1] ** 2 for x in "xyz"))
    assert size == pytest.approx(9.80665, rel=1e-3)
