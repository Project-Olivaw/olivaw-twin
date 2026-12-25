"""Recording a drone: its own binary telemetry, read and never answered with anything but a Ping.

The frames are the ones the repos publish (copied by `twin sync`) and the ones their firmware makes in its
host build. No byte here has come from a real drone.
"""

import json
import math
import socket
import struct
from typing import Any

import pytest

from olivaw_twin.links import FileSource, Recorder, UdpSource
from olivaw_twin.links.flight import PING, FlightLink
from olivaw_twin.log import read
from olivaw_twin.robots import dialect, load, scenarios
from olivaw_twin.sim import Params
from olivaw_twin.sim.flight import STATES, Autopilot
from olivaw_twin.sim.params import ROBOTS
from olivaw_twin.wire import cobs_encode, crc16

DRONES = ("drone", "minidrone")
both = pytest.mark.parametrize("name", DRONES)


def golden(name: str) -> dict[str, dict[str, Any]]:
    return {c["name"]: c for c in json.loads((ROBOTS / name / "proto.json").read_text())}


def link(name: str) -> FlightLink:
    d = dialect(name)
    assert isinstance(d, FlightLink)
    return d


def redo(frame: bytes, **changes: int) -> bytes:
    """The same telemetry with another number, time (ms) or flags."""
    b = bytearray(frame[:-2])
    for key, value in changes.items():
        at, how = {"seq": (2, "<H"), "ms": (4, "<I"), "flags": (10, "<B"), "vbat": (0, "")}[key]
        struct.pack_into(how, b, at, value)
    return bytes(b) + struct.pack("<H", crc16(bytes(b)))


@both
def test_telemetry_reads_as_the_repo_wrote_it(name: str) -> None:
    case = golden(name)["telemetry"]
    want = case["fields"]
    got = {s.group: s for s in link(name).read_frame(bytes.fromhex(case["hex"]))}
    assert {s.t for s in got.values()} == {want["ms"] / 1000}
    assert list(got["est"].values.values()) == pytest.approx([math.radians(v / 100) for v in want["rpy_cdeg"]])
    assert [got["imu"].values[k] for k in ("gx", "gy", "gz")] == pytest.approx([math.radians(v / 10) for v in want["gyro_ddps"]])
    assert list(got["cmd"].values.values()) == pytest.approx([v / 1000 for v in want["duty_permille"]])
    assert got["battery"].values["v"] == pytest.approx(want["vbat_mv"] / 1000)
    assert STATES[int(got["fc"].values["state"])] == want["state"] and got["fc"].values["flags"] == want["flags"]
    if "accel_mg" in want:
        assert [got["imu"].values[k] for k in ("ax", "ay", "az")] == pytest.approx([v * 9.80665e-3 for v in want["accel_mg"]])


def test_a_battery_that_is_not_measured_is_not_zero_volts() -> None:
    idle = link("minidrone").read_frame(bytes.fromhex(golden("minidrone")["telemetry_idle"]["hex"]))
    assert "battery" not in {s.group for s in idle}


@both
def test_only_a_ping_can_leave(name: str) -> None:
    """Whatever the drone says, and with every frame of the protocol thrown at it."""
    d = link(name)
    frames = [bytes.fromhex(c["hex"]) for c in golden(name).values()]
    sent = []
    for f in [b"", *frames, *(redo(bytes.fromhex(golden(name)["telemetry"]["hex"]), flags=x) for x in range(256))]:
        if f:
            d.read_frame(f)
        if (p := d.poll()) is not None:
            sent.append(p)
    assert len(sent) > 100
    assert {(p[0], p[1], len(p)) for p in sent} == {(d.magic, PING, 6)}
    ping = golden(name)["ping"]
    d._ask = ping["fields"]["seq"] - 1
    d._flags = 0
    assert (d.poll() or b"").hex() == ping["hex"]


def test_it_does_not_keep_the_props_off_permission_alive(monkeypatch: pytest.MonkeyPatch) -> None:
    now = [100.0]
    monkeypatch.setattr("olivaw_twin.links.flight.time.monotonic", lambda: now[0])
    d, frame = link("minidrone"), bytes.fromhex(golden("minidrone")["telemetry"]["hex"])
    assert d.poll()
    d.read_frame(redo(frame, flags=2 | 16))
    assert d.poll() is None
    now[0] += 2.0                   # USB telemetry stops when the session, and the permission with it, is over
    assert d.poll()
    d.read_frame(redo(frame, seq=501, flags=2))
    assert d.poll()


@both
def test_lost_frames_late_frames_and_a_reboot(name: str) -> None:
    d, frame = link(name), bytes.fromhex(golden(name)["telemetry"]["hex"])
    d.read_frame(redo(frame, seq=10, ms=5000))
    assert d.read_frame(redo(frame, seq=14, ms=5080)) and d.lost == 3
    assert d.read_frame(redo(frame, seq=12, ms=5040)) == []                             # late: thrown away
    again = d.read_frame(redo(frame, seq=1, ms=20))
    assert again[0].kind == "hello" and again[0].text == "rebooted" and d.lost == 3


def test_a_cable_with_text_and_telemetry_becomes_a_run(tmp_path: Any) -> None:
    """Over USB the minidrone's frames and its log share the wire."""
    frame = bytes.fromhex(golden("minidrone")["telemetry"]["hex"])
    raw = b"I (12) boot: hello\r\n"
    for i in range(50):
        raw += b"\0" + cobs_encode(redo(frame, seq=i + 1, ms=1000 + 40 * i)) + b"\0"
        if i == 20:
            raw += b"mini-fw: calibrated\r\n"
    assert bytes.fromhex(golden("minidrone")["telemetry"]["serial_hex"]) == b"\0" + cobs_encode(frame) + b"\0"
    (tmp_path / "usb.bin").write_bytes(raw)
    d = link("minidrone")
    src = FileSource(tmp_path / "usb.bin", chunk=37, magic=d.magic)
    rec = Recorder(src, tmp_path / "out.mcap", "minidrone", dialect=d, scenario=scenarios("minidrone")["tether"])
    while not src.done:
        rec.step()
    rec.close()
    run = read(tmp_path / "out.mcap")
    t, v = run.get("est.roll")
    assert len(t) == 50 and t[-1] == pytest.approx(49 * 0.04) and v[0] == pytest.approx(math.radians(12.34))
    assert len(run.get("cmd.duty_m1")[0]) == 50 and len(run.get("battery.v")[0]) == 50
    assert '"tether": true' in run.meta["scenario"]


def test_over_wifi_the_drone_is_the_one_that_waits(tmp_path: Any) -> None:
    drone = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    drone.bind(("127.0.0.1", 0))
    drone.settimeout(2.0)
    d, frame = link("drone"), bytes.fromhex(golden("drone")["telemetry"]["hex"])
    rec = Recorder(UdpSource(0, "127.0.0.1", d.magic, drone.getsockname()[1]), tmp_path / "wifi.mcap", "drone", dialect=d)
    rec.step()
    asked, who = drone.recvfrom(64)
    assert asked[:2] == bytes((0xD7, PING))
    for i in range(5):
        drone.sendto(redo(frame, seq=i + 1, ms=1000 + 20 * i), who)
        rec.step()
    rec.close()
    drone.close()
    assert len(read(tmp_path / "wifi.mcap").get("est.roll")[0]) == 5


@both
def test_the_firmware_does_not_take_a_ping_for_a_pilot(name: str) -> None:
    """Armed, the sticks go quiet and a recorder keeps asking: the failsafe must still come."""
    model = load(name)
    fc = Autopilot(model.repo, model.crate, model.magic)            # type: ignore[attr-defined]
    assert link(name).magic == fc.magic
    p = Params.load(name).hardware
    one_g = round(32768 / p["imu"]["accel_range_g"])
    level = [round(sum(row[i] * v for row, v in zip(p["imu"]["mount_rotation"], (0, 0, one_g), strict=True))) for i in range(3)]

    def ticks(ms: int, talk: bool, ping: FlightLink | None = None) -> None:
        for k in range(ms // 2):
            if talk and k % 10 == 0:
                fc.setpoint(0.0 if fc.state != 2 else 0.2, 0.0, 0.0, 0.0)
            if ping and k % 50 == 0 and (f := ping.poll()):
                fc._fw.ask({"t": "udp", "hex": f.hex()})
            fc.tick(2, level, [0, 0, 0], 4.1)

    ticks(2000, talk=True)
    assert fc.arm() == "ok"
    ticks(300, talk=True)
    assert STATES[fc.state] == "armed"
    ticks(p["safety"]["link_timeout_ms"] + 60, talk=False, ping=link(name))
    assert STATES[fc.state] == "failsafe"
    fc.close()
