"""Sesame's own tests. Its firmware has no speed: `drive` and `turn` only choose which gait runs."""

from ...sim.scenario import Scenario

OWN = {s.name: s for s in (
    # what the owner can repeat with `rn wf` and a tape measure: ten cycles of the walk, then it stands
    Scenario("ten-cycles", 9.0, ((0.5, {"once": 1.0}),)),
    Scenario("walk", 12.0, ((0.5, {"drive": 1.0}),)),
    Scenario("walk-back", 12.0, ((0.5, {"drive": -1.0}),)),
    Scenario("turn-left", 12.0, ((0.5, {"turn": 1.0}),)),
    Scenario("turn-right", 12.0, ((0.5, {"turn": -1.0}),)),
)}
