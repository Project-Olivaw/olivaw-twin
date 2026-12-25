"""The minidrone's telemetry: over USB at 25 Hz beside the text log, or UDP at 50 Hz while nobody else flies it."""

from ...links.flight import FlightLink


def frames() -> FlightLink:
    """For `twin record --robot minidrone`, by USB, or with --udp on the drone's own Wi-Fi."""
    return FlightLink(magic=0xD8, port=2392, accel=True)
