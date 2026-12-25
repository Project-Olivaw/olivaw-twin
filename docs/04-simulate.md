# Simulate

```sh
twin robots                       # which robots there are
twin robots potro                 # every number of one, and where it comes from
twin sim potro                    # 8 seconds on a flat floor, written to a file
twin sim potro --scenario ramp --ramp 8
twin sim potro --set foot_friction=0.4 --set total_mass_g=750
twin render potro                 # the same as a video
```

Scenarios every robot has: `stand`, `flat`, `start-stop`, `turn`, `ramp`, `step`, `rough`, `slippery`,
`push`, `load`. Some robots add their own; asking for one that does not exist lists them all.

## One simulation is one guess

`twin sim` uses the middle value of every number. If those are guesses, so is the answer. Two commands
use the whole range instead:

```sh
twin spread potro                               # what can happen, over robots that could all be the real one
twin choose potro com_x_mm -8 8 5               # which position of the battery is best, whatever the rest is
```

`spread` prints the middle and the 1-in-10 ends. `choose` tries each value on the same set of possible
robots and says how often it beats today's. If a value wins in 9 of 10, it is worth trying on the
bench. If it wins in 5 of 10, the simulation does not know, and you should measure something first.

**Small numbers of robots mislead.** With 32 robots, "how many walk" is uncertain by about 8 %. Use 80
or more before you believe a difference of 10 %.

## Is the physics right?

Each robot has tests against something that is not the simulator: the geometry on paper, the weight on
the floor, the robot's own older simulator. When two calculations disagree, one is wrong: find out
which, and never widen the tolerance. The story of one such hunt is in
`core/tests/test_potro_scrub.py`.

What no simulator here knows: loose bearings, a cable that pulls, a bent leg, a motor that gets hot,
glue. When reality is worse than the simulation, look there first.
