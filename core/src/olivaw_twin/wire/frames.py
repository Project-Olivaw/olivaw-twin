"""Bytes: checksum, stuffing, and the two frames a computer may send."""

from __future__ import annotations

import struct

MAGIC = 0xDA
MAX_FRAME = 250
HELLO, FIELD, DATA, EVENT, PING, PONG, DESCRIBE = range(1, 8)


def _table() -> list[int]:
    out = []
    for byte in range(256):
        crc = byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) if crc & 0x8000 else crc << 1
        out.append(crc & 0xFFFF)
    return out


_CRC = _table()


def crc16(data: bytes) -> int:
    """CRC-16/CCITT-FALSE."""
    crc = 0xFFFF
    for byte in data:
        crc = ((crc << 8) & 0xFFFF) ^ _CRC[(crc >> 8) ^ byte]
    return crc


def valid(frame: bytes, magic: int = MAGIC) -> bool:
    """Magic, length and checksum are right."""
    return (5 <= len(frame) <= MAX_FRAME and frame[0] == magic
            and crc16(frame[:-2]) == int.from_bytes(frame[-2:], "little"))


def cobs_encode(data: bytes) -> bytes:
    """The same data without a zero byte in it."""
    out = bytearray()
    block = bytearray()
    for byte in data:
        if byte:
            block.append(byte)
        if byte == 0 or len(block) == 254:
            out.append(len(block) + 1)
            out += block
            block.clear()
    out.append(len(block) + 1)
    return bytes(out + block)


def cobs_decode(data: bytes) -> bytes | None:
    """Undo `cobs_encode`, or None if `data` is not valid."""
    out = bytearray()
    i = 0
    while i < len(data):
        code = data[i]
        if code == 0 or i + code > len(data) or 0 in data[i + 1:i + code]:
            return None
        out += data[i + 1:i + code]
        i += code
        if code != 0xFF and i < len(data):
            out.append(0)
    return bytes(out)


def _frame(kind: int, body: bytes = b"") -> bytes:
    head = bytes((MAGIC, kind, 0)) + body
    return head + struct.pack("<H", crc16(head))


def ping(token: int) -> bytes:
    """Ask the robot for its clock. The answer carries the same token."""
    return _frame(PING, struct.pack("<I", token))


def describe() -> bytes:
    """Ask the robot to say again who it is and what its numbers mean."""
    return _frame(DESCRIBE)


def on_stream(frame: bytes) -> bytes:
    """A frame as it goes on a byte stream."""
    return b"\0" + cobs_encode(frame) + b"\0"
