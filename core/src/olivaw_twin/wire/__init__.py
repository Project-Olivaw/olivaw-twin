"""The computer's side of `wire/` (Rust): cutting a byte stream into frames, and reading them.

The byte layout is in docs/02-wire.md and both sides are tested against fixtures/wire.json.
"""
from .decode import Device, Item, Sample
from .frames import MAGIC, cobs_decode, cobs_encode, crc16, describe, ping, valid
from .stream import StreamDecoder

__all__ = ["MAGIC", "Device", "Item", "Sample", "StreamDecoder", "cobs_decode", "cobs_encode", "crc16",
           "describe", "ping", "valid"]
