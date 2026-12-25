"""Binary telemetry of a firmware that does not speak the wire: what the recorder needs to know to read it.

The frames must be cut the same way (one per datagram, or `00 COBS(frame) 00` on a serial line, with a
CRC-16/CCITT-FALSE at the end). Only the first byte and the contents are the robot's own. A robot offers one
with a function `frames()` in its `reader.py`, and `twin record --robot <name>` then uses it.
"""

from __future__ import annotations

from typing import Protocol

from ..wire import Sample


class Dialect(Protocol):
    """One conversation with one robot."""

    magic: int              # first byte of every frame
    host: str               # where the robot waits on Wi-Fi
    port: int
    lost: int               # frames that did not arrive

    def read_frame(self, frame: bytes) -> list[Sample]:
        """What a valid frame says. Nothing, if it is not about the robot's state."""
        ...

    def poll(self) -> bytes | None:
        """Asked for once a second: a harmless frame that keeps the telemetry coming, or None.
        It must not move the robot, arm it, or keep alive a permission that somebody gave."""
        ...
