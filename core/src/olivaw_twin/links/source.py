"""Where the bytes come from. A source gives `(time, "frame" | "text", data)` and can answer the robot."""

from __future__ import annotations

import socket
import time
from collections.abc import Iterator
from pathlib import Path
from typing import Protocol

from ..wire.frames import MAGIC, on_stream, valid
from ..wire.stream import StreamDecoder

Arrival = tuple[float, str, bytes | str]
UDP_PORT = 47800


class Source(Protocol):
    """`read` returns what has arrived within about 50 ms, so the caller can do other work in between."""

    where: str

    def read(self) -> Iterator[Arrival]: ...
    def send(self, frame: bytes) -> None: ...
    def close(self) -> None: ...


def serial_ports() -> list[tuple[str, str]]:
    """(device, description) of the USB serial ports that could be a robot."""
    from serial.tools import list_ports

    return [(p.device, p.description) for p in list_ports.comports() if p.vid is not None]


class SerialSource:
    """A USB cable. Frames and the robot's text log share it."""

    def __init__(self, port: str | None = None, baud: int = 115200, magic: int = MAGIC) -> None:
        import serial

        if port is None:
            found = serial_ports()
            if len(found) != 1:
                names = ", ".join(d for d, _ in found) or "none"
                raise SystemExit(f"which USB port? found: {names}. Give it with --port")
            port = found[0][0]
        # Opening the port must not reset the robot: on most ESP32 boards DTR and RTS are wired to reset.
        self._s = serial.Serial(baudrate=baud, timeout=0.05)
        self._s.port, self._s.dtr, self._s.rts = port, False, False
        self._s.open()
        self._d = StreamDecoder(magic)
        self.where = port

    def read(self) -> Iterator[Arrival]:
        data = self._s.read(max(1, self._s.in_waiting))
        now = time.monotonic()
        for kind, piece in self._d.feed(data):
            yield now, kind, piece

    def send(self, frame: bytes) -> None:
        self._s.write(on_stream(frame))

    def close(self) -> None:
        self._s.close()


class UdpSource:
    """Wi-Fi: every datagram is one frame, or a line of text. Only the first robot heard is recorded.
    With `peer_port` the robot is the one that waits to be spoken to, at `peer`."""

    def __init__(self, port: int = UDP_PORT, peer: str | None = None, magic: int = MAGIC, peer_port: int | None = None) -> None:
        self._s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._s.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1 << 20)
        self._s.bind(("", port))
        self._s.settimeout(0.05)
        self.port = self._s.getsockname()[1]
        self._host = peer
        self._magic = magic
        self._peer: tuple[str, int] | None = (peer, peer_port) if peer and peer_port else None
        self.where = f"udp {self.port}"
        self.strangers = 0

    def read(self) -> Iterator[Arrival]:
        try:
            data, addr = self._s.recvfrom(2048)
        except TimeoutError:
            return
        now = time.monotonic()
        ours = valid(data, self._magic)
        # until one is known, only a frame makes a robot; after that, only its own address counts
        wanted = self._peer[0] if self._peer else self._host or (addr[0] if ours else None)
        if addr[0] != wanted or (self._peer is None and not ours):
            self.strangers += 1
            return
        self._peer = addr
        yield (now, "frame", data) if ours else (now, "text", data.decode(errors="replace").strip())

    def send(self, frame: bytes) -> None:
        if self._peer:
            self._s.sendto(frame, self._peer)

    def close(self) -> None:
        self._s.close()


class FileSource:
    """Raw bytes saved from a serial port, for tests and for looking again at a capture."""

    def __init__(self, path: Path | str, chunk: int = 256, magic: int = MAGIC) -> None:
        self._data = Path(path).read_bytes()
        self._chunk = chunk
        self._d = StreamDecoder(magic)
        self._at = 0
        self.where = str(path)
        self.done = False

    def read(self) -> Iterator[Arrival]:
        piece = self._data[self._at:self._at + self._chunk]
        self._at += self._chunk
        self.done = self._at >= len(self._data)
        for kind, data in self._d.feed(piece):
            yield time.monotonic(), kind, data

    def send(self, frame: bytes) -> None:
        pass

    def close(self) -> None:
        pass
