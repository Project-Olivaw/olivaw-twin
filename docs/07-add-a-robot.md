# Add a robot

A robot is a folder, `core/src/olivaw_twin/robots/<name>/`. `potro` is the complete example.

## 1. Its numbers

- `hardware.toml`: do not write it. Add the robot to `SOURCES` in `robots/__init__.py` and run
  `twin sync`: it is copied from `<repo>/hardware/params.toml`.
- Anything else that its repo already has goes in `MORE`, next to it: a file to copy, or a program that
  prints it (`Printed`). Zancudo and Lazaro take their whole MuJoCo model that way (`model.xml`), and
  `sim/mjcf.py` fits it to the base class in memory. `twin sync --check` fails when a copy is old.
- `sim.toml`: only what the simulation needs and the hardware file does not have: friction, motor
  curves, rotor inertia, delays, balance. One table per number:

```toml
[foot_friction]
value = 0.7
unit = "1"
status = "estimated"      # measured, fitted, datasheet, quoted, estimated
source = "TPU on wood; tables give 0.4 to 1.0. Tilt the board until it slides to measure it."
range = [0.2, 1.3]        # only if a calibration may change it
```

If the real value is not known, say how to measure it in `source`. That sentence is the bench list.

## 2. Its model

`model.py` has a class `Model(Robot)`. The base class `sim/robot.py` gives the clock, the truth, the
IMU, the payload, the pushes and the shapes for the viewer. The robot gives:

| Method | What |
| --- | --- |
| `xml()` | the MuJoCo model. A free body called `body` with a site `imu`, sensors `accel` and `gyro`, floors from `self.scenario.floor(...)`, robot geoms with `contype="2" conaffinity="0"`, and a camera `side` |
| `control(cmd)` | one tick of the robot's own control loop, at `control_hz`. Takes the scenario's `drive` and `turn` (fractions of full stick), and also the recorded `cmd.*` of a real run, exactly as they were |
| `actuate()` | sets `d.ctrl` before every physics step, from the models in `sim/actuators.py` |
| `groups()` | the robot's signals now: `cmd` (what was really applied, after every limit), `battery`, `joint`, `wheel`... with the names of the contract |

Two rules decide if the result can be trusted:

- **`cmd` in, `cmd` out.** What `groups()` logs under `cmd` is exactly what `control()` accepts back.
  Calibration replays a real run through that door.
  A robot with two levels (sticks, and what they became at the motors) logs both and says in its model
  which one a replay uses. The drones: sticks if the run has them, and the firmware closes the loop;
  duties only if there are no sticks. A real log of theirs has only duties, so its replay is open loop.
- **The robot's own code runs the robot.** If the firmware has a host build, `control()` talks to it
  (one line of JSON in, one out, per tick). See `zancudo/firmware/zancudo-sitl`.
- **The floor decides the friction.** MuJoCo takes the larger friction of two bodies that touch. Give the
  robot's feet the scenario's friction too, or `slippery` changes nothing.

Tests that only make sense for this robot go in `scenarios.py`, as a dict `OWN`; `twin sim` finds them. If
they need more than `Scenario` has (a tether, a dead motor), subclass it next to the robot, as
`sim/flight.py` does, and name in `PLACE` the fields that must stay when a run is replayed.

## 3. Its tests

`core/tests/test_<name>.py`. At least:

1. the geometry against paper (`linkage.py` for POTRO, the CAD's numbers for others);
2. the total mass and centre of mass are the ones in the files;
3. the floor carries the weight; no energy from nowhere;
4. it does its basic job (stands, drives, balances, hovers), and it fails when it must (too steep, too
   heavy, motors too weak). A model that cannot fail proves nothing;
5. `cmd` in, `cmd` out: replaying a run's own commands gives the same run.

Keep each test file under 30 seconds.

## 4. Its real logs

- New firmware: use `olivaw-wire` (docs/02-wire.md). Then `twin record` needs nothing else.
- Firmware that prints its own text: `reader.py` with `read_line(text) -> list[Sample] | None`
  (None: just a log line). Then `twin record --robot <name> --text`.
- Firmware with binary frames of its own (same CRC, same framing, another first byte): `reader.py` with
  `frames()`, which returns a `Dialect` (`links/dialect.py`). `twin record --robot <name>` then uses it.
  Its `poll()` is the only thing that can leave: it must not arm, move, or keep a permission alive, and
  a test has to prove that. `links/flight.py` and `tests/test_flight_link.py` are the example.
- `twin record --scenario <name>` writes down which test it was, so that `twin twin` repeats it in the
  same place: a run on the tether is replayed on the tether.
