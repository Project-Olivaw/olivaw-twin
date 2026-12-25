# Compare, and correct the simulation

```sh
twin twin last                        # repeat the last real run in the simulator and compare
twin compare real.mcap sim.mcap       # any two runs
```

The table gives a gap for each signal: 0 is the same, 1 is as different as the signal is large.
Traces of a walking robot are not compared point by point, because one percent of step rate puts them
out of phase. Mean, swing, extremes and rhythm are.

## Fit

```sh
twin fit straight-1.mcap straight-2.mcap \
  --numbers drive_efficiency,foot_friction \
  --signals crank.speed,truth.vx,est.pitch \
  --check straight-3.mcap --write
```

1. **Two or three numbers at a time**, only numbers with a `range` in `sim.toml`.
2. **Signals that depend on them.** Friction needs the real speed over the floor, so it needs the
   camera.
3. **Always a check run**, one that the fit has not seen. That is the only honest score.

Each number comes back with a verdict:

| Verdict | Meaning |
| --- | --- |
| ok | the runs really decide this number |
| cannot tell | other values fit nearly as well: these runs say nothing about it |
| at the edge | the best value is at the end of the range: the range, or the model, is wrong |

`--write` changes `sim.toml` only if the runs are real and the check run got better. The old source
stays in the text.

**The bar for saying "it matches reality":** the gap on the check run falls by half or more.

What a number means after a fit: "with this model, this value explains these runs best". A wrong model
hides its error in the numbers it is allowed to move. If the fitted friction is 1.3, look for
something that drags.

## Measure first, fit later

A kitchen scale beats a clever fit. In this order:

1. Weigh the robot, and find where it balances on a ruler.
2. Motor: stall torque with a lever on a scale; free speed by counting turns; voltage while it stalls.
3. Tilt the floor board until the robot slides: friction is the tangent of that angle.
4. Only then fit what is left, normally the losses.
