# olivaw-twin

One log for the simulation and the real robot: physics (MuJoCo), recorder, viewer, comparison and
calibration for every Olivaw robot. Public repo of Project Olivaw. Why it exists and what was
decided: `P-Olivaw-Second-Brain/Decisions/2026-12-24 One log for simulation and robot.md`.

## Rules

- **Simulated is not measured.** Every number in `robots/<name>/sim.toml` has a `status` and a
  `source`. Never write "measured" or "fitted" without a real run or a real instrument. Never invent
  a source. Results are always reported with what is still unproven.
- **The telemetry link only reads.** No frame, command or button here may move a robot.
- **One contract** (`core/src/olivaw_twin/log/signals.py`): SI units, radians, x forward, y left,
  z up, pitch positive nose down. A new shared signal goes there, with its unit, before it is used.
- `robots/<name>/hardware.toml` is a copy of the robot repo's `hardware/params.toml`. Never edit it:
  change the robot repo and run `twin sync`. Same for any other copied file.
- **Do not duplicate a robot's control code.** If its firmware has a host build (SITL), the model
  runs that. If it has none, add one in the robot's repo.
- The wire (`wire/`, Rust; `core/src/olivaw_twin/wire/`, Python) is pinned by `fixtures/wire.json`.
  Changing those bytes breaks every robot already flashed: add a kind, never change one.
- A physics model is believed only after tests against something independent of it: paper
  kinematics, the weight on the floor, energy, a result of the robot's own older simulator.
- Memory: the Mac has 16 GB and has crashed. At most four simulation processes in total. Heavy jobs
  (cargo for the ESP32, large sweeps) go through `../olivaw-makerkit/kit/print/guard.py <GB> <s> cmd`.
- Small files, one purpose each. No emojis. English. Commits without AI attribution.

## Commands

```sh
scripts/verify.sh                 # everything; must be green before "done"
cd core && uv run pytest -n 4     # Python: core, physics, links, calibration (about a minute)
cd wire && cargo test && cargo clippy --all-targets -- -D warnings
cd viewer && pnpm verify
uv run --project core twin robots # what there is, and how much of it is measured
```

## Map

| Path | What |
| --- | --- |
| `core/src/olivaw_twin/log/` | the contract of signals, the run file (MCAP), cutting and joining runs |
| `core/src/olivaw_twin/wire/` | frames from a robot, the computer's side |
| `core/src/olivaw_twin/links/` | USB, Wi-Fi, the recorder, the camera as an instrument |
| `core/src/olivaw_twin/sim/` | parameters, actuators, sensors, scenarios, the loop, the base class `Robot` |
| `core/src/olivaw_twin/robots/<name>/` | one robot: `hardware.toml`, `sim.toml`, `model.py`, maybe `reader.py`, `mesh.json` |
| `core/src/olivaw_twin/fit/` | comparison and calibration |
| `core/src/olivaw_twin/server.py` | the viewer's API, standard library only, this computer only |
| `imu/` | the MPU-6500 driver, with the scales it sends |
| `sitl/` | host programs of firmware that has none in its own repo (Sesame) |
| `wire/` | `olivaw-wire`, the robot's side: Rust, `no_std`, integers |
| `viewer/` | the web viewer |
| `docs/` | how to use it, in order |
