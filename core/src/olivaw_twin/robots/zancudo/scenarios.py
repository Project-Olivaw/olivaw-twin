"""Zancudo's own tests, besides the shared ones. The shared ones use the walk; `gait` 1 is the trot."""

from ...sim.scenario import Scenario


def _go(**cmd: float) -> tuple[tuple[float, dict[str, float]], ...]:
    return ((0.0, cmd),)


OWN = {s.name: s for s in (
    # the two runs its README reports: ten seconds at 48 of 60 mm/s and at 144 of 180 mm/s
    Scenario("walk-48", 10.0, _go(drive=0.8)),
    Scenario("trot-144", 10.0, _go(drive=0.8, gait=1.0)),
)}
