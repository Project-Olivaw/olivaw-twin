"""The drone's telemetry: UDP only, 50 Hz, to whoever sent the last valid frame, even in flight."""

from ...links.flight import FlightLink


def frames() -> FlightLink:
    """For `twin record --robot drone --udp`, on the drone's own Wi-Fi."""
    return FlightLink(magic=0xD7, port=2391, accel=False)
