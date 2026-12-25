"""The recorder against robots that behave badly: a noisy cable, a restart, a wrong unit."""

import socket
import struct
import threading
import time
from typing import Any

import pytest

from olivaw_twin.links import FileSource, Recorder, UdpSource
from olivaw_twin.log import read
from olivaw_twin.wire.frames import DATA, FIELD, HELLO, PING, PONG, _frame, on_stream


def text(s):
    return bytes([len(s)]) + s.encode()


class FakeRobot:
    """What a robot's firmware sends, built from the byte layout in docs/02-wire.md."""

    def __init__(self, unit="m/s2"):
        self.seq, self.boot = 0, 1
        self.fields = [("imu", "ax", unit, 3, 1, -3), ("battery", "v", "V", 2, 1, -3)]

    def _out(self, kind, body):
        f = bytearray(_frame(kind, body)[:-2])
        f[2] = self.seq % 256
        self.seq += 1
        from olivaw_twin.wire import crc16
        return bytes(f) + struct.pack("<H", crc16(bytes(f)))

    def about(self):
        yield self._out(HELLO, struct.pack("<BH", 1, self.boot) + text("potro") + text("fw 1"))
        for g, (group, name, unit, ty, num, exp) in enumerate(self.fields):
            yield self._out(FIELD, struct.pack("<BBBBib", g, 0, 1, ty, num, exp) + text(group) + text(name) + text(unit))

    def sample(self, t, ax=0.5):
        us = round(t * 1e6) % 2**32
        yield self._out(DATA, struct.pack("<BIh", 0, us, round(ax * 1000)))
        yield self._out(DATA, struct.pack("<BIH", 1, us, 11432))

    def pong(self, frame, t):
        return self._out(PONG, frame[3:7] + struct.pack("<I", round(t * 1e6)))


def record_bytes(tmp_path, data, **kw):
    raw = tmp_path / "raw.bin"
    raw.write_bytes(data)
    src = FileSource(raw)
    rec = Recorder(src, tmp_path / "out.mcap", **kw)
    while not src.done:
        rec.step()
    rec.close()
    return rec, read(tmp_path / "out.mcap")


def test_cable_with_logs_noise_and_a_restart(tmp_path):
    bot = FakeRobot()
    data = b"ESP-ROM:esp32\r\n" + b"".join(map(on_stream, bot.about()))
    for i in range(100):
        frames = [on_stream(f) for f in bot.sample(100 + i * 0.01)]
        if i == 50:
            frames[0] = frames[0][:5] + bytes([frames[0][5] ^ 1 or 2]) + frames[0][6:]      # one bit flips on the way
        data += b"".join(frames) + (b"I (123) all well\n" if i % 10 == 0 else b"")
    bot.seq, bot.boot = 0, 2
    data += b"rst:0xc\n" + b"".join(map(on_stream, bot.about()))
    data += b"".join(on_stream(f) for i in range(100) for f in bot.sample(0.3 + i * 0.01))
    rec, run = record_bytes(tmp_path, data)
    t, ax = run.get("imu.ax")
    assert run.robot == "potro" and run.source == "real" and run.meta["firmware"] == "fw 1"
    assert len(t) == 199 and ax[0] == pytest.approx(0.5)
    assert t[0] == 0 and (t[1:] > t[:-1]).all()                 # time never goes back, not even after the restart
    assert rec.device.lost == 1 and run.end["lost"] == "1"
    texts = [e["text"] for e in run.events]
    assert "the robot restarted" in texts and "I (123) all well" in texts


def test_a_wrong_unit_is_said_and_not_written(tmp_path):
    bot = FakeRobot(unit="g")
    data = b"".join(map(on_stream, bot.about())) + b"".join(on_stream(f) for f in bot.sample(1.0))
    _, run = record_bytes(tmp_path, data)
    assert run.has("battery.v") and not run.has("imu.ax")
    assert any("m/s2 by contract" in e["text"] for e in run.events)


def test_over_wifi_with_ping(tmp_path):
    src = UdpSource(port=0)
    told: list[dict[str, Any]] = []
    rec = Recorder(src, tmp_path / "wifi.mcap", listener=told.append)
    stop = threading.Event()

    def robot():
        bot = FakeRobot()
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.settimeout(0.001)
        start = time.monotonic()
        for f in bot.about():
            s.sendto(f, ("127.0.0.1", src.port))
        while not stop.is_set():
            t = time.monotonic() - start
            for f in bot.sample(t):
                s.sendto(f, ("127.0.0.1", src.port))
            try:
                ask, _ = s.recvfrom(300)
                if ask[1] == PING:
                    s.sendto(bot.pong(ask, time.monotonic() - start), ("127.0.0.1", src.port))
            except TimeoutError:
                pass
            time.sleep(0.004)

    th = threading.Thread(target=robot)
    th.start()
    end = time.monotonic() + 1.5
    while time.monotonic() < end:
        rec.step()
    stop.set()
    th.join()
    rec.close()
    run = read(tmp_path / "wifi.mcap")
    assert len(run.get("imu.ax")[0]) > 100
    live = [m for m in told if m.get("g") == "link"]
    assert live and live[0]["v"]["rtt"] > 0 and live[0]["u"] == {"rtt": "s", "lost": "1"}
    assert run.has("link.rtt") and 0 < run.get("link.rtt")[1][0] < 0.05
    assert abs(run.duration - 1.5) < 0.2
