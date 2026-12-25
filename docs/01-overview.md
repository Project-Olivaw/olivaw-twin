# What this is

A robot and its simulation write **the same kind of file**. So you can record a real walk, lay it
over a simulated one, see where they differ, correct the simulation, and then try ideas in the
simulation first.

```mermaid
flowchart LR
  R[robot] -- frames over USB or Wi-Fi --> REC[twin record]
  CAM[phone video] --> TR[twin track]
  M[robot's numbers] --> SIM[twin sim]
  REC --> F[(run.mcap)]
  TR --> F
  SIM --> F
  F --> V[twin view]
  F --> C[twin compare]
  C --> FIT[twin fit]
  FIT -- corrected numbers --> M
```

## The loop

1. **Simulate** what you are about to try. `twin spread` says how sure the answer is, given
   everything nobody has measured.
2. **Record** the real thing.
3. **Compare.** `twin twin <run>` repeats the real run in the simulator with the same commands.
4. **Fit** two or three unknown numbers, and check them on a run that was not used to fit.
5. Go to 1, with a simulation that is now worth a little more.

## Words that mean something exact here

| Word | Meaning |
| --- | --- |
| measured | read from the real part with an instrument, and it says how |
| fitted | found by `twin fit` from a real run, and it says which |
| datasheet | from the maker's document |
| quoted | what sellers say |
| estimated | a reasoned guess |
| sim, real, bench, track | where a run comes from: the simulator, the robot, a part on a bench, a camera |

`twin robots <name>` lists every number of a robot with its word and its source. **A simulation is as
good as its worst important number.** Today most of them are estimated.

## What it is not

- It does not drive robots. The link only reports.
- It does not train policies. A policy is any function from observation to command; there is a place
  to plug one in, and nothing here needs a GPU.
- A good simulated result is a reason to try something, not proof that it works.

## The parts

| Page | What |
| --- | --- |
| [02](02-wire.md) | how a robot sends its numbers |
| [03](03-record.md) | record a real robot, by cable, Wi-Fi or phone camera |
| [04](04-simulate.md) | run the simulator and read the answer |
| [05](05-compare-and-fit.md) | compare, and correct the simulation |
| [06](06-viewer.md) | the viewer |
| [07](07-add-a-robot.md) | add a robot |
| [08](08-to-a-product.md) | from a robot at home to a robot at work |
| [09](09-run-files.md) | the file, for other programs |
