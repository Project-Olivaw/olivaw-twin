"""The computer's side of the wire, against the bytes the Rust side makes."""

import json
import random
from pathlib import Path

import pytest

from olivaw_twin.wire import Device, StreamDecoder, cobs_decode, cobs_encode, crc16, ping, valid
from olivaw_twin.wire.frames import on_stream

FIXTURE = json.loads((Path(__file__).parents[2] / "fixtures" / "wire.json").read_text())
PACKETS = [bytes.fromhex(h) for h in FIXTURE["packet"]]
STREAM = [bytes.fromhex(h) for h in FIXTURE["stream"]]


def test_same_bytes_as_rust():
    assert crc16(b"123456789") == 0x29B1
    assert ping(0xDEAD0001).hex() == FIXTURE["ping"]
    for bare, stuffed in zip(PACKETS, STREAM, strict=True):
        assert valid(bare)
        assert on_stream(bare) == stuffed
        assert cobs_decode(stuffed[1:-1]) == bare


def test_reads_what_the_robot_said():
    d = Device()
    got = [s for s in map(d.decode, PACKETS) if s]
    assert (d.name, d.firmware, d.boot) == ("potro", "test 0.1", 7)
    assert d.described() and d.lost == 0
    kinds = [s.kind for s in got]
    assert kinds == ["hello", "group", "group", "group", "group", "event", "pong"]
    imu, battery, odd, held = got[1:5]
    assert imu.t == 1.0 and imu.units == {"ax": "m/s2", "gz": "rad/s"}
    assert imu.values["gz"] == pytest.approx(-16384 * 266316e-9)
    assert battery.values["v"] == pytest.approx(11.432)
    assert odd.values == {"a": 255, "b": pytest.approx(-1.234567)}
    assert held.values["ax"] == pytest.approx(32767 * 598550e-9)    # did not fit, held at the limit
    assert (got[5].level, got[5].text) == ("warn", "battery low")
    assert got[6].token == 0xDEAD0001


def test_the_clock_goes_on_after_it_wraps():
    d = Device()
    for p in PACKETS[:6]:
        d.decode(p)
    before = d._time(2**32 - 1000)
    after = d._time(500)
    late = d._time(2**32 - 200)
    assert after - before == pytest.approx(1500e-6)
    assert before < late < after
    assert d._time(1500) - after == pytest.approx(1000e-6)


def test_lost_frames_are_counted():
    d = Device()
    for i, p in enumerate(PACKETS):
        if i not in (6, 7):
            d.decode(p)
    assert d.lost == 2


def test_data_before_its_description_is_counted_not_guessed():
    d = Device()
    assert d.decode(PACKETS[6]) is None
    assert d.unknown == 1


def test_any_cut_of_the_stream_gives_the_same_pieces():
    whole = b"boot: hello\r\nhalf a li" + b"".join(s + b"log line\n" for s in STREAM)
    want = None
    rng = random.Random(1)
    for size in (1, 2, 7, 64, len(whole), 0):
        d, got, at = StreamDecoder(), [], 0
        while at < len(whole):
            n = size or rng.randint(1, 40)
            got += list(d.feed(whole[at:at + n]))
            at += n
        want = want or got
        assert got == want
    assert [p for k, p in want if k == "frame"] == PACKETS
    assert [p for k, p in want if k == "text"] == ["boot: hello", "half a lilog line"] + ["log line"] * (len(STREAM) - 1)


def test_cobs_round_trip():
    rng = random.Random(2)
    for n in [*range(12), 253, 254, 255, 256, 600]:
        for zeros in (0.0, 0.1, 1.0):
            data = bytes(0 if rng.random() < zeros else rng.randint(1, 255) for _ in range(n))
            enc = cobs_encode(data)
            assert 0 not in enc and cobs_decode(enc) == data


def test_noise_never_makes_a_frame():
    rng = random.Random(3)
    d = StreamDecoder()
    noise = bytes(rng.getrandbits(8) for _ in range(200_000))
    assert not [p for k, p in d.feed(noise) if k == "frame"]
