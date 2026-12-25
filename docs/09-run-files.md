# The run file

A run is one `.mcap` file, the open container that ROS 2, Foxglove and Rerun also read. Drop one of
ours in either and it plots. Nothing in it needs this repo to be read.

- One channel per group (`imu`, `cmd`, `battery`). Each message is a small JSON object with numbers;
  the channel's schema has the unit of every field.
- Time is from the start of the run. A message's publish time is the **robot's** clock, when the number
  was measured; its log time is when the computer received it. For a simulation both are the same.
- `events` has text with a level: info, warn, fault.
- A simulated run also has the robot's shapes and where they are, for the viewer.
- Its metadata says the robot, the source (sim, real, bench, track), the note, and for a simulation the
  seed, every changed number, and which numbers were unproven.

Names, units and signs: `core/src/olivaw_twin/log/signals.py`. A known name with another unit is
refused, always.

```python
from olivaw_twin.log import read

run = read("runs/potro/20261225-101500-real-straight.mcap")
t, pitch = run.get("est.pitch")         # numpy arrays: seconds, radians
print(run.source, run.meta.get("note"), len(run.events))
```

`twin convert run.mcap` writes a CSV. For a program that cannot write MCAP there is a text form, one
JSON object per line, that `twin convert` turns into a run:

```json
{"olivaw": 1, "robot": "estel", "source": "sim", "units": {"est": {"pitch": "rad"}}}
{"g": "est", "t": 0.01, "v": {"pitch": 0.02}}
{"e": "pushed", "t": 1.5, "level": "info"}
```
