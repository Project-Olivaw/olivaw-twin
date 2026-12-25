"""Lazaro's own tests. Its command is a skill, not a direction: the shared ones only push it or stand it.

Keys of a command: `skill`, the policy's number in lazaro/policies/manifest.toml, with its arguments
`a` and `b` (docs/protocol.md); `pose_j1` and `pose_j2`, joint angles in degrees; `auto`, 0 to switch off
getting up by itself. The model sends each of them to the firmware once, when it changes.
"""

from ...sim.scenario import Push, Scenario

GETUP, GENTLE, LIE_DOWN, WAVE = range(4)
FINGER = {side: Push(1.0, 0.05, (2.4 * side, 0.0, 0.0), at_mm=(0.0, 0.0, 34.0)) for side in (1, -1)}     # the top of servo 1

OWN = {s.name: s for s in (
    Scenario("knock", 6.0, pushes=(FINGER[1],)),                    # falls to +x, gets up by itself
    Scenario("knock-back", 6.0, pushes=(FINGER[-1],)),
    Scenario("knock-stay", 4.0, ((0.0, {"auto": 0.0}),), pushes=(FINGER[1],)),      # a plain fall, to compare with a film
    Scenario("gentle", 9.0, ((0.0, {"auto": 0.0}), (3.0, {"skill": GENTLE})), pushes=(FINGER[1],)),
    Scenario("lie-down", 5.0, ((0.0, {"auto": 0.0}), (0.5, {"skill": LIE_DOWN, "a": 1.0}))),
    Scenario("wave", 8.0, ((0.5, {"skill": WAVE, "a": 1000.0, "b": 800.0}),)),
    Scenario("steps", 6.0, tuple((0.5 + k, {"pose_j2": 40.0 * (-1) ** k}) for k in range(5))),   # its own step test
)}
