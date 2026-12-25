# olivaw-twin

Simulate a robot, record the real one, and lay one over the other. For every robot of
[Project Olivaw](https://github.com/Project-Olivaw).

- **One file for both.** A simulated run and a real run are the same kind of file, with the same names,
  units and signs.
- **Physics** in [MuJoCo](https://mujoco.org), with each robot's own control code in the loop where it
  has some.
- **Telemetry** over USB or Wi-Fi from any microcontroller, in frames that say what they contain. They
  only report: nothing here can move a robot.
- **A phone as a ruler:** two stickers and a video give the robot's real position.
- **Comparison and calibration** that say when the data cannot decide.
- **A viewer** of our own, in the browser, live or recorded.

**State, December 2026.** The tools are tested. **No real robot has been recorded with them yet**, so no
simulation here has been checked against reality. Every number says if it is measured or guessed:
`twin robots <name>`.

## Start

Needs [uv](https://docs.astral.sh/uv/). The viewer also needs Node and pnpm, the robots' own code needs
Rust and their repos next to this one.

```sh
git clone https://github.com/Project-Olivaw/olivaw-twin && cd olivaw-twin
(cd viewer && pnpm install && pnpm build)
cd core
uv run twin robots
uv run twin sim potro --set drive_efficiency=0.8
uv run twin view
```

## Read

[What this is](docs/01-overview.md) ·
[the wire](docs/02-wire.md) ·
[record](docs/03-record.md) ·
[simulate](docs/04-simulate.md) ·
[compare and fit](docs/05-compare-and-fit.md) ·
[the viewer](docs/06-viewer.md) ·
[add a robot](docs/07-add-a-robot.md) ·
[from home to work](docs/08-to-a-product.md) ·
[the file](docs/09-run-files.md)

## What is in here

| Folder | What | Language |
| --- | --- | --- |
| `core/` | simulator, recorder, comparison, calibration, the `twin` command | Python |
| `wire/` | telemetry frames, the robot's side | Rust, `no_std` |
| `imu/` | the MPU-6500, the same settings on every robot | Rust, `no_std` |
| `viewer/` | the viewer | TypeScript |

`scripts/verify.sh` runs every check.

MIT licence.
