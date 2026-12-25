"""Lazaro's USB lines as signals: the lines its protocol pins, then what its firmware really prints."""

import json
import math

import pytest

from olivaw_twin.links import FileSource, Recorder
from olivaw_twin.log import read
from olivaw_twin.robots import adapter
from olivaw_twin.robots.lazaro.reader import Reader
from olivaw_twin.sim.sitl import REPOS, Sitl, available

# from lazaro/fixtures/proto_server.json, which its Rust, Python and app code are all tested against
STATE = ('{"t":"state","ms":123456,"mode":"getting_up","skill":"getup","auto":true,"pitch_cdeg":-8734,"acc":[-4012,12,690],'
         '"gyr":[3,-1520,0],"tgt":[4500,-9000],"falls":3,"getups":2,"fails":1,"last_ms":1840,"best_ms":1520,"fault":"none",'
         '"infer_us":412,"rssi":-57,"reset":"poweron"}')
STOOD = '{"t":"event","ms":1500,"kind":"stood_up","a":1480}'
SAMPLE = '{"t":"sample","ms":40,"f":[4096,0,0,0,0,0,0,0,0,0,0,0,0],"tgt":[0,0],"mode":"hil"}'
PONG = '{"t":"pong","ms":77}'


def test_the_lines_here_are_still_those_of_its_protocol():
    pinned = REPOS / "lazaro" / "fixtures" / "proto_server.json"
    if not pinned.is_file():
        pytest.skip("the lazaro repo is not here")
    lines = [case["json"] for case in json.loads(pinned.read_text())]
    assert all(line in lines for line in (STATE, STOOD, SAMPLE, PONG))


def test_state_in_our_units():
    imu, est, cmd = Reader()(STATE) or []
    assert (imu.group, est.group, cmd.group) == ("imu", "est", "cmd")
    assert imu.t == 123.456
    assert imu.values["ax"] == pytest.approx(-4012 / 4096 * 9.80665)
    assert imu.values["gy"] == pytest.approx(-1520 / 4096 * 8)
    assert est.values["pitch"] == pytest.approx(math.radians(-87.34))
    assert cmd.values == pytest.approx({"goal_j1": math.radians(45), "goal_j2": math.radians(-90), "enable": 1.0})


def test_sample_event_and_everything_else():
    r = Reader()
    imu, cmd = r(SAMPLE) or []
    assert imu.values["ax"] == pytest.approx(9.80665) and cmd.values["enable"] == 1.0
    event, = r(STOOD) or []
    assert (event.kind, event.text, event.t) == ("event", "stood_up 1480", 1.5)
    assert r(PONG) == []
    for line in ("# INFO control: 2 servos on LEDC", "help", "", '{"t":"sta', '{"t":"state","ms":5}', "[1, 2]", "7"):
        assert r(line) is None, line


def test_limp_is_a_command_too():
    cmd = (Reader()(STATE.replace("getting_up", "limp")) or [])[-1]
    assert cmd.values["enable"] == 0.0


def test_nothing_is_sent_to_a_robot_that_reads_text(tmp_path):
    """The recorder's ping is a binary frame: Lazaro's console would answer it with an error every second."""
    raw = tmp_path / "usb.txt"
    raw.write_text(STATE + "\n")
    source, sent = FileSource(raw), []
    source.send = sent.append
    rec = Recorder(source, tmp_path / "out.mcap", "lazaro", Reader())
    while not source.done:
        rec.step()
    rec.close()
    assert rec.samples == 3 and not sent


@pytest.mark.skipif(not available("lazaro", "lazaro-sitl"), reason="needs the lazaro repo next to this one, and cargo")
def test_what_the_firmware_prints_becomes_a_run(tmp_path):
    """Its own encoder: the counts that go in come out as m/s2 and rad/s, in a file that `twin` can read."""
    fw = Sitl("lazaro", "lazaro-sitl")
    lines = [fw.receive()]
    fw.send({"t": "cmd", "seq": 0, "op": "stream", "on": True})
    for k in range(1, 200):
        fw.send({"t": "sim", "ms": 20 * k, "acc": [819, 0, 8192], "gyr": [0, 0, 0] if k < 150 else [0, 655, 0]})
        fw.send({"t": "ping"})
        while (line := fw.receive())["t"] != "pong":
            if line["t"] != "servo":        # only the simulator's program has that one
                lines.append(line)
    raw = tmp_path / "usb.txt"
    raw.write_text("# INFO boot\n" + "".join(json.dumps(line) + "\n" for line in lines))
    source = FileSource(raw)
    rec = Recorder(source, tmp_path / "out.mcap", "lazaro", adapter("lazaro"))
    while not source.done:
        rec.step()
    rec.close()
    run = read(tmp_path / "out.mcap")
    assert run.complete and not rec.refused
    t, az = run.get("imu.az")
    assert len(t) > 190 and (t[1:] > t[:-1]).all()                      # fifty a second, and no moment twice
    assert az[-1] == pytest.approx(9.80665, rel=0.002)                  # 8192 counts of 4 g full scale
    assert run.get("imu.gy")[1][-1] == pytest.approx(math.radians(655 / 32768 * 500), rel=0.02)
    assert run.get("est.pitch")[1][-1] == pytest.approx(-math.atan2(819, 8192), abs=0.01)
    assert run.get("cmd.enable")[1].max() == 0.0                        # nobody woke it
    assert any("calibrated" in e["text"] for e in run.events)
