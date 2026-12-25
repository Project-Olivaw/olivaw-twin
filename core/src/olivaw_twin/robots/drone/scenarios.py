"""The flights of the drone: the shared ones, with a payload that a 58 g drone could be asked to carry."""

from ...sim.flight import flights

OWN = flights(payload_g=15.0)
