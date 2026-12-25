"""Cutting a byte stream into frames and lines of text."""

from __future__ import annotations

from collections.abc import Iterator

from .frames import MAGIC, MAX_FRAME, cobs_decode, valid


class StreamDecoder:
    """Feed it what the serial port gives; it yields `("frame", bytes)` and `("text", str)`."""

    def __init__(self, magic: int = MAGIC) -> None:
        self._magic = magic
        self._held = bytearray()
        self._line = ""

    def feed(self, data: bytes) -> Iterator[tuple[str, bytes | str]]:
        for i, part in enumerate(data.split(b"\0")):
            if i:   # a zero closed what was held
                yield from self._close()
            self._held += part
            yield from self._lines()

    def _close(self) -> Iterator[tuple[str, bytes | str]]:
        piece = bytes(self._held)
        self._held.clear()
        if not piece:
            return
        frame = cobs_decode(piece) if len(piece) <= MAX_FRAME + 2 else None
        if frame is not None and valid(frame, self._magic):
            yield "frame", frame
        else:   # half a line of text: the rest of it comes after the frame that cut it
            yield from self._text(piece)

    def _lines(self) -> Iterator[tuple[str, bytes | str]]:
        looks_like_frame = len(self._held) >= 2 and self._held[1] == self._magic and len(self._held) <= MAX_FRAME + 2
        if not looks_like_frame and b"\n" in self._held:
            cut = self._held.rindex(b"\n") + 1
            piece = bytes(self._held[:cut])
            del self._held[:cut]
            yield from self._text(piece)

    def _text(self, piece: bytes) -> Iterator[tuple[str, bytes | str]]:
        self._line += piece.decode(errors="replace")
        *whole, self._line = self._line.split("\n")
        for line in whole:
            if line.strip():
                yield "text", line.rstrip("\r")
