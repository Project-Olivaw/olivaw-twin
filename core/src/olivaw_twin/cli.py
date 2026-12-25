"""`twin`: every command of the kit. Nothing here can move a robot."""

from __future__ import annotations

import argparse
import sys
import time
import tomllib
from collections.abc import Sequence
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]
RUNS = REPO / "runs"


def _pairs(items: Sequence[str]) -> dict[str, float]:
    out = {}
    for item in items:
        name, eq, value = item.partition("=")
        if not eq:
            raise SystemExit(f"write it as name=number, not {item!r}")
        out[name] = float(value)
    return out


def _new(robot: str, what: str) -> Path:
    return RUNS / robot / f"{time.strftime('%Y%m%d-%H%M%S')}-{what}.mcap"


def _run(path: str) -> Path:
    """A run by path, or by its name inside runs/, or `last` for the newest."""
    if path == "last":
        found = sorted(RUNS.rglob("*.mcap"), key=lambda p: p.stat().st_mtime)
        if not found:
            raise SystemExit("there are no runs yet")
        return found[-1]
    for p in (Path(path), RUNS / path):
        if p.is_file():
            return p
    raise SystemExit(f"no such run: {path}")


def _named(robot: str | None, name: str):
    from .robots import scenarios

    there = scenarios(robot or "")
    if name not in there:
        raise SystemExit(f"no scenario {name}; there is: {', '.join(there)}")
    return there[name]


def _scenario(a: argparse.Namespace):
    s = _named(a.robot, a.scenario)
    changes = {k: v for k, v in (("seconds", a.seconds), ("ramp_deg", a.ramp), ("step_mm", a.step), ("rough_mm", a.rough),
                                 ("payload_g", a.payload)) if v is not None}
    return s.with_(**changes)


def robots(a: argparse.Namespace) -> int:
    """Every robot, and how much of it is measured."""
    from .sim import Params
    from .sim import robots as names

    print(f"{'robot':12s}{'numbers':>9s}{'measured':>10s}{'may be fitted':>15s}")
    for name in names():
        p = Params.load(name)
        print(f"{name:12s}{len(p.table):9d}{len(p.table) - len(p.unproven()):10d}{len(p.tunable()):15d}")
        if a.robot == name:
            for k, v in p.table.items():
                rng = f"  [{v.range[0]:g} to {v.range[1]:g}]" if v.range else ""
                print(f"  {k:22s}{v.value:10g} {v.unit:6s} {v.status:10s}{rng}\n      {v.source}")
    return 0


def sim(a: argparse.Namespace) -> int:
    """One simulated run, written to disk."""
    from .sim import Params, simulate

    out = Path(a.out) if a.out else _new(a.robot, f"sim-{a.scenario}")
    r = simulate(a.robot, _scenario(a), params=Params.load(a.robot, _pairs(a.set)), seed=a.seed, out=out,
                 meta={"note": a.note} if a.note else None)
    print(f"{a.robot}, {a.scenario}: {r.seconds:.1f} s simulated{', and it fell over' if r.fell else ''}")
    for k, v in r.metrics.items():
        print(f"  {k:20s}{v:10.3f}")
    print(f"wrote {out}\nall of it simulated: {len(Params.load(a.robot).unproven())} of its numbers are not measured yet")
    return 0


def spread(a: argparse.Namespace) -> int:
    """How sure the simulation is, given what nobody has measured."""
    from . import sweep

    jobs = [(a.robot, _scenario(a), w | _pairs(a.set), a.seed + i) for i, w in enumerate(sweep.draws(a.robot, a.robots, a.seed))]
    print(f"{a.robots} robots that could all be the real {a.robot}, {a.scenario}:")
    print(f"  {'':20s}{'1 in 10 below':>15s}{'middle':>10s}{'1 in 10 above':>15s}")
    for s in sweep.spread(sweep.run_all(jobs)):
        print(f"  {s.metric:20s}{s.low:15.3f}{s.middle:10.3f}{s.high:15.3f}")
    return 0


def choose(a: argparse.Namespace) -> int:
    """Which value of one number works best, in spite of the others being unknown."""
    from . import sweep

    lo, hi, n = a.values
    values = [lo + (hi - lo) * i / (int(n) - 1) for i in range(int(n))]
    rows = sweep.choose(a.robot, _scenario(a), a.number, values, a.metric, a.robots, a.seed, larger=not a.smaller)
    show = [a.metric] + [m for m in ("speed_m_s", "tilt_max_deg", "roll_rms_deg", "current_max_a", "fell") if m != a.metric]
    print(f"{'':>10s}" + "".join(f"{m:>16s}" for m in show) + f"{'beats today':>14s}")
    for c in rows:
        print(f"{c.value:10.3f}" + "".join(f"{c.middle.get(m, float('nan')):16.3f}" for m in show) + f"{c.better:13.0%}")
    return 0


def record(a: argparse.Namespace) -> int:
    """Listen to a robot and write what it says."""
    from .links import Recorder, SerialSource, UdpSource, serial_ports
    from .robots import adapter, dialect
    from .server import Server
    from .wire.frames import MAGIC

    if a.list:
        for port, what in serial_ports():
            print(f"{port}  {what}")
        return 0
    own = dialect(a.robot) if a.robot and not a.text else None
    if own and a.udp:                       # this robot waits to be spoken to
        source = UdpSource(0, a.ip or own.host, own.magic, own.port)
    elif a.udp:
        source = UdpSource(a.udp_port, a.ip)
    else:
        source = SerialSource(a.port, a.baud, own.magic if own else MAGIC)
    out = Path(a.out) if a.out else _new(a.robot or "robot", f"real-{a.name}" if a.name else "real")
    server = None if a.no_view else Server(RUNS, a.view_port).start()
    rec = Recorder(source, out, a.robot, adapter(a.robot) if a.robot and a.text else None,
                   server.live.tell if server else None, a.note or "", dialect=own,
                   scenario=_named(a.robot, a.scenario) if a.scenario else None)
    print(f"listening on {source.where}, Ctrl-C to stop" + (f"; watch it at {server.url}/#live" if server else ""))
    started = shown = time.monotonic()
    try:
        while a.seconds is None or time.monotonic() - started < a.seconds:
            rec.step()
            if time.monotonic() - shown >= 1.0:
                shown = time.monotonic()
                delay = f", {rec.rtt * 1000:.0f} ms there and back" if rec.rtt else ""
                who = rec.device.name or (rec.robot if rec.writer else None) or "(nobody yet)"
                print(f"\r{who}: {rec.samples} samples, {rec.device.lost} lost{delay}   ", end="", flush=True)
    except KeyboardInterrupt:
        pass
    rec.close()
    print()
    if rec.writer is None:
        print("nothing that this program understands arrived: no file was written")
        return 1
    print(f"wrote {out}")
    return 0


def view(a: argparse.Namespace) -> int:
    """The viewer, in the browser."""
    import webbrowser

    from .server import Server

    s = Server(Path(a.folder).resolve() if a.folder else RUNS, a.view_port).start()
    print(f"{s.url}  (Ctrl-C to stop)")
    if not a.no_open:
        webbrowser.open(s.url)
    try:
        s.wait()
    except KeyboardInterrupt:
        s.stop()
    return 0


def compare(a: argparse.Namespace) -> int:
    """One run over another: how far apart they are."""
    from .fit import compare as go
    from .log import read

    print(go(read(_run(a.a)), read(_run(a.b)), a.signals.split(",") if a.signals else None).table())
    return 0


def twin(a: argparse.Namespace) -> int:
    """Repeat a real run in the simulator, with the same commands, and compare."""
    from .fit import compare as go
    from .fit import replay
    from .fit.calibrate import scenario_of
    from .log import read
    from .sim import Params, simulate

    path = _run(a.run)
    real = read(path)
    out = _new(real.robot, f"twin-of-{path.stem}")
    simulate(real.robot, scenario_of(real), policy=replay(real), params=Params.load(real.robot, _pairs(a.set)), out=out,
             meta={"twin_of": path.name})
    print(go(real, read(out), lag=0.0).table())
    print(f"\nwrote {out}")
    return 0


def fit(a: argparse.Namespace) -> int:
    """Find the numbers that make the simulation behave like the real runs."""
    from .fit import calibrate
    from .log import read

    paths = [_run(r) for r in a.runs]
    f = calibrate(paths, a.numbers.split(","), a.signals.split(","), check=[_run(c) for c in a.check or []],
                  generations=a.generations)
    print(f.table())
    if a.write:
        if any(read(p).source == "sim" for p in paths):
            raise SystemExit("not written: a number fitted to a simulation says nothing about the robot")
        if f.checked_after is None or f.checked_before is None or f.checked_after >= f.checked_before:
            raise SystemExit("not written: give another run with --check, and it must get better there too")
        write_back(f.robot, f.changes(), ", ".join(f.runs))
        print(f"wrote {', '.join(f.changes()) or 'nothing'} to {f.robot}/sim.toml")
    return 0


def write_back(robot: str, values: dict[str, float], runs: str) -> None:
    """Put fitted numbers into sim.toml, with the runs they came from. Comments and order stay."""
    from .sim import params

    path = params.ROBOTS / robot / "sim.toml"
    lines = path.read_text().split("\n")
    now = ""
    for i, line in enumerate(lines):
        if line.startswith("["):
            now = line.strip("[] ")
        if now in values:
            if line.startswith("value"):
                lines[i] = f"value = {float(f'{values[now]:.4g}')}"
            elif line.startswith("status"):
                lines[i] = 'status = "fitted"'
            elif line.startswith("source"):
                old = tomllib.loads(line)["source"].replace('"', "'").replace("\\", "/")
                lines[i] = f'source = "twin fit, {time.strftime("%Y-%m-%d")}, on {runs}. Before: {old}"'
    path.write_text("\n".join(lines))
    params._load.cache_clear()


def track(a: argparse.Namespace) -> int:
    """A video of the robot from the side, to position, height and pitch."""
    from .links.track import Colour
    from .links.track import track as go

    out = Path(a.out) if a.out else _new(a.robot, "track")
    q = go(a.video, out, a.robot, a.apart, Colour.from_hex(a.colour), a.moves, a.height)
    print(f"stickers found in {q['seen']:.0%} of the pictures; one pixel is {q['scale_mm_per_px']:.2f} mm; "
          f"their distance varies {q['scale_spread']:.1%}")
    if q["scale_spread"] > 0.02:
        print("warning: more than 2 %: the camera is too close, or not square to the path")
    print(f"wrote {out}")
    return 0


def merge(a: argparse.Namespace) -> int:
    """Join a robot's own run and a camera's, lined up by the pitch both saw."""
    from .fit.compare import lag_between
    from .log import edit, read

    main_, other = read(_run(a.a)), read(_run(a.b))
    if a.lag is None:
        # the robot calls it est.pitch and the camera truth.pitch: compare them under one name
        import numpy as np

        from .log import Group

        def as_pitch(r, name):
            g = r.groups[name.partition(".")[0]]
            r = type(r)(r.path, r.meta, r.end, {"x": Group(g.t, g.arrived, {"p": np.asarray(r.get(name)[1])}, {"p": "rad"})})
            return r
        lag, corr = lag_between(as_pitch(main_, "est.pitch"), as_pitch(other, "truth.pitch"), "x.p")
        print(f"lined up by pitch: the camera started {lag:+.2f} s after the robot's log (correlation {corr:.2f})")
        if corr < 0.7:
            raise SystemExit("that is not a match: give the delay yourself with --lag")
    else:
        lag = a.lag
    out = Path(a.out) if a.out else _new(main_.robot, "merged")
    edit.merge(main_, other, lag, out)
    print(f"wrote {out}")
    return 0


def convert(a: argparse.Namespace) -> int:
    """Text lines to a run, or a run to a table."""
    from .log import edit, read

    src = Path(a.input)
    if src.suffix == ".mcap":
        out = edit.to_csv(read(src), a.out or src.with_suffix(".csv"), a.hz)
    else:
        out = edit.from_lines(src, a.out or RUNS / f"{src.stem}.mcap")
    print(f"wrote {out}")
    return 0


def info(a: argparse.Namespace) -> int:
    """What is in a run."""
    from .log import read

    r = read(_run(a.run))
    print(f"{r.path.name}: {r.robot}, {r.source}, {r.duration:.2f} s"
          + ("" if r.complete else ", CUT: the recording did not end properly"))
    for k, v in (r.meta | r.end).items():
        if k not in ("robot", "source", "params"):
            print(f"  {k}: {v[:140]}")
    for g, grp in r.groups.items():
        hz = (len(grp.t) - 1) / (grp.t[-1] - grp.t[0]) if len(grp.t) > 1 and grp.t[-1] > grp.t[0] else 0
        print(f"  {g:10s}{len(grp.t):8d} samples {hz:7.1f} Hz  {', '.join(f'{k} [{u}]' for k, u in grp.units.items())}")
    for e in r.events[:20]:
        print(f"  {e['t']:8.2f} s  {e['level']:6s}{e['text']}")
    return 0


def render(a: argparse.Namespace) -> int:
    """A video of a scenario from the simulator."""
    from .render import render as go

    out = Path(a.out) if a.out else _new(a.robot, a.scenario).with_suffix(".mp4")
    go(a.robot, _scenario(a), _pairs(a.set), out, a.camera)
    print(f"wrote {out}")
    return 0


def sync(a: argparse.Namespace) -> int:
    """Refresh what each robot's folder takes from its own repo, next to this one: its numbers, its model."""
    from .robots import copies, fetch
    from .sim.params import ROBOTS

    stale = 0
    for name, files in copies().items():
        for file, source in files.items():
            dst, label = ROBOTS / name / file, f"{name:12s} {file:14s}"
            now = fetch(source, REPO.parent)
            if now is None:
                print(f"{label} its repo is not here, kept the copy")
            elif dst.is_file() and dst.read_bytes() == now:
                print(f"{label} up to date")
            elif a.check:
                print(f"{label} STALE: run `twin sync`")
                stale += 1
            else:
                dst.parent.mkdir(parents=True, exist_ok=True)
                dst.write_bytes(now)
                print(f"{label} updated")
    return min(stale, 1)


def main(argv: Sequence[str] | None = None) -> int:
    """Entry point."""
    p = argparse.ArgumentParser(prog="twin", description="One log for the simulation and the real robot.")
    sub = p.add_subparsers(required=True, metavar="command")

    def add(fn, name: str | None = None, **kw) -> argparse.ArgumentParser:
        q = sub.add_parser(name or fn.__name__, help=fn.__doc__.split("\n")[0], description=fn.__doc__, **kw)
        q.set_defaults(go=fn)
        return q

    def world(q: argparse.ArgumentParser, robot: bool = True) -> None:
        if robot:
            q.add_argument("robot")
        q.add_argument("--scenario", default="flat", help="stand, flat, start-stop, turn, ramp, step, rough, slippery, push, load, "
                       "or one of the robot's own (its scenarios.py)")
        q.add_argument("--seconds", type=float)
        q.add_argument("--ramp", type=float, metavar="DEG")
        q.add_argument("--step", type=float, metavar="MM")
        q.add_argument("--rough", type=float, metavar="MM")
        q.add_argument("--payload", type=float, metavar="G")
        q.add_argument("--set", action="append", default=[], metavar="NAME=NUMBER", help="change a number of sim.toml for this run")
        q.add_argument("--seed", type=int, default=0)

    q = add(robots)
    q.add_argument("robot", nargs="?", help="show every number of this one, and where it comes from")
    q = add(sim)
    world(q)
    q.add_argument("--out")
    q.add_argument("--note")
    q = add(spread)
    world(q)
    q.add_argument("--robots", type=int, default=24)
    q = add(choose)
    world(q)
    q.add_argument("number", help="a name from sim.toml")
    q.add_argument("values", type=float, nargs=3, metavar=("FROM", "TO", "HOW_MANY"))
    q.add_argument("--metric", default="speed_m_s")
    q.add_argument("--smaller", action="store_true", help="a smaller metric is better")
    q.add_argument("--robots", type=int, default=12)
    q = add(record)
    q.add_argument("--robot", help="its name, if its firmware does not say it")
    q.add_argument("--port", help="USB port; found by itself when there is only one")
    q.add_argument("--baud", type=int, default=115200)
    q.add_argument("--udp", action="store_true", help="Wi-Fi instead of the cable")
    q.add_argument("--udp-port", type=int, default=47800)
    q.add_argument("--ip", help="only this robot")
    q.add_argument("--text", action="store_true", help="the firmware prints text, not frames: use this robot's own reader")
    q.add_argument("--seconds", type=float)
    q.add_argument("--name", help="a word for the file name")
    q.add_argument("--note", help="what was special: floor, load, battery")
    q.add_argument("--scenario", help="which of the robot's scenarios this is, so that `twin twin` repeats it in the same place")
    q.add_argument("--out")
    q.add_argument("--list", action="store_true", help="show the USB ports")
    q.add_argument("--no-view", action="store_true")
    q.add_argument("--view-port", type=int, default=4780)
    q = add(view)
    q.add_argument("folder", nargs="?")
    q.add_argument("--view-port", type=int, default=4780)
    q.add_argument("--no-open", action="store_true")
    q = add(compare)
    q.add_argument("a", help="the reference, normally the real run")
    q.add_argument("b")
    q.add_argument("--signals", help="group.field,group.field")
    q = add(twin)
    q.add_argument("run")
    q.add_argument("--set", action="append", default=[], metavar="NAME=NUMBER")
    q = add(fit)
    q.add_argument("runs", nargs="+")
    q.add_argument("--numbers", required=True, help="names from sim.toml, with commas; two or three at a time")
    q.add_argument("--signals", required=True, help="what must match, with commas")
    q.add_argument("--check", action="append", help="a run that is not used to fit, only to check")
    q.add_argument("--generations", type=int, default=12)
    q.add_argument("--write", action="store_true", help="put the result in sim.toml, if it holds on the check run")
    q = add(track)
    q.add_argument("video")
    q.add_argument("--robot", required=True)
    q.add_argument("--apart", type=float, required=True, metavar="MM", help="distance between the two stickers")
    q.add_argument("--colour", default="ff00cc", help="colour of the stickers, as it looks in the video")
    q.add_argument("--moves", choices=("left", "right"), default="right")
    q.add_argument("--height", type=float, default=0.0, metavar="MM", help="height of the stickers above the floor at the start")
    q.add_argument("--out")
    q = add(merge)
    q.add_argument("a", help="the robot's own run")
    q.add_argument("b", help="the other one, for example from `track`")
    q.add_argument("--lag", type=float)
    q.add_argument("--out")
    q = add(convert)
    q.add_argument("input", help=".jsonl to a run, .mcap to .csv")
    q.add_argument("--out")
    q.add_argument("--hz", type=float, default=100.0)
    q = add(info)
    q.add_argument("run")
    q = add(render)
    world(q)
    q.add_argument("--camera", default="side")
    q.add_argument("--out")
    q = add(sync)
    q.add_argument("--check", action="store_true", help="only say what is stale")

    a = p.parse_args(argv)
    try:
        return a.go(a)
    except (ValueError, KeyError) as e:
        print(f"twin: {e.args[0] if e.args else e}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
