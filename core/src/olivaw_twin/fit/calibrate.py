"""Calibration: replay the real commands in the simulator and move its unknown numbers until both agree.

Rules that keep the result honest:
  * only numbers with a `range` in sim.toml may move, and only inside it;
  * the runs used to fit and the runs used to check are different runs;
  * every number comes back with its uncertainty, and one that the runs cannot tell is reported as
    such, not as a result;
  * a number that ends at the edge of its range means the model is wrong, not that the edge is right.
"""

from __future__ import annotations

import json
import tempfile
from collections.abc import Callable, Sequence
from concurrent.futures import Executor, ProcessPoolExecutor
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
from scipy.optimize import differential_evolution

from ..log import Run, read
from ..robots import scenarios
from ..sim.params import Params
from ..sim.runner import Policy, simulate
from ..sim.scenario import Scenario
from .compare import feature_gap
from .features import features

SETTLE_S = 0.5      # the start is left out: the simulated robot begins perfectly still, the real one does not


def replay(run: Run) -> Policy:
    """A policy that gives the commands recorded in a run, at the same times."""
    fields = [s for s in run.signals() if s.startswith("cmd.")]
    if not fields:
        raise ValueError(f"{run.path.name} has no cmd group: a run without its commands cannot be repeated")
    tables = {s.partition(".")[2]: run.get(s) for s in fields}

    def policy(t: float, _: dict[str, float]) -> dict[str, float]:
        out = {}
        for name, (ts, xs) in tables.items():
            i = int(np.searchsorted(ts, t + 1e-9, side="right")) - 1
            out[name] = float(np.nan_to_num(xs[max(i, 0)]))
        return out
    return policy


def scenario_of(run: Run) -> Scenario:
    """The test a run was made in, as far as the file says it."""
    raw = json.loads(run.meta.get("scenario", "{}"))
    kind = type(scenarios(run.robot).get(raw.get("name", ""), Scenario("replay")))      # a robot may have a class of its own
    keep = {k: raw[k] for k in kind.PLACE if k in raw}
    return kind(raw.get("name", "replay"), seconds=run.duration, **keep)


def _again(robot: str, path: str, changes: dict[str, float], seed: int) -> Run:
    """The simulated twin of a real run."""
    real = read(path)
    with tempfile.TemporaryDirectory() as tmp:
        out = Path(tmp) / "twin.mcap"
        simulate(robot, scenario_of(real), policy=replay(real), params=Params.load(robot, changes), seed=seed, out=out)
        return read(out)


def gap(robot: str, path: str, changes: dict[str, float], signals: Sequence[str], seed: int = 0) -> np.ndarray:
    """How far each signal of the twin is from the real run. A twin that blows up is very far."""
    real = read(path)
    try:
        twin = _again(robot, path, changes, seed)
    except FloatingPointError:
        return np.full(len(signals), 10.0)
    end = real.duration
    out = []
    for s in signals:
        fa, fb = features(real, s, SETTLE_S, end), features(twin, s, SETTLE_S, end)
        out.append(feature_gap(fa, fb) if fa and fb else 3.0)
    return np.array(out)


class _Cost:
    """A callable that can travel to another process."""

    def __init__(self, robot: str, paths: list[str], names: list[str], signals: list[str]) -> None:
        self.robot, self.paths, self.names, self.signals = robot, paths, names, signals

    def parts(self, x: Sequence[float] | np.ndarray) -> np.ndarray:
        changes = dict(zip(self.names, map(float, x), strict=True))
        return np.concatenate([gap(self.robot, p, changes, self.signals) for p in self.paths])

    def __call__(self, x: Sequence[float] | np.ndarray) -> float:
        return float(np.sqrt(np.mean(self.parts(x) ** 2)))


@dataclass
class Found:
    """One number after the calibration."""

    name: str
    before: float
    after: float
    low: float                  # where the error grows by a tenth of the total improvement
    high: float
    verdict: str                # ok, at the edge, cannot tell


@dataclass
class Fit:
    """The outcome. `checked_*` is on runs the calibration never saw."""

    robot: str
    found: list[Found]
    gap_before: float
    gap_after: float
    checked_before: float | None = None
    checked_after: float | None = None
    signals: list[str] = field(default_factory=list)
    runs: list[str] = field(default_factory=list)

    def changes(self) -> dict[str, float]:
        """What to write back: only what the runs could tell."""
        return {f.name: f.after for f in self.found if f.verdict == "ok"}

    def table(self) -> str:
        out = [f"{'number':22s}{'before':>11s}{'after':>11s}{'range that fits':>24s}  verdict"]
        out += [f"{f.name:22s}{f.before:11.4g}{f.after:11.4g}{f.low:12.4g} to {f.high:<9.4g}  {f.verdict}" for f in self.found]
        out += ["", f"gap on the runs used:      {self.gap_before:.3f} -> {self.gap_after:.3f}"]
        if self.checked_after is not None and self.checked_before is not None:
            out.append(f"gap on runs it never saw:  {self.checked_before:.3f} -> {self.checked_after:.3f}")
        else:
            out.append("not checked on another run: give one with --check before trusting this")
        return "\n".join(out)


def _profile(cost: Callable[[np.ndarray], float], best: np.ndarray, bounds: list[tuple[float, float]], floor: float,
             gain: float, pool: Executor) -> list[tuple[float, float]]:
    """For each number alone, how far it can move before the fit is clearly worse."""
    limit = floor + 0.1 * max(gain, 1e-3)
    grid = np.linspace(0, 1, 9)
    asks, keys = [], []
    for i, (lo, hi) in enumerate(bounds):
        for g in grid:
            x = best.copy()
            x[i] = lo + g * (hi - lo)
            asks.append(x)
            keys.append(i)
    costs = np.array(list(pool.map(cost, asks)))
    out = []
    for i, (lo, hi) in enumerate(bounds):
        xs = np.append(lo + grid * (hi - lo), best[i])
        cs = np.append(costs[np.array(keys) == i], floor)
        order = np.argsort(xs)
        xs, cs = xs[order], cs[order]
        k = int(np.where(xs == best[i])[0][0])
        a = b = k
        while a > 0 and cs[a - 1] <= limit:
            a -= 1
        while b < len(xs) - 1 and cs[b + 1] <= limit:
            b += 1
        # between the last good point and the first bad one, by straight line
        low = xs[a] if a == 0 else xs[a] - (xs[a] - xs[a - 1]) * (limit - cs[a]) / max(cs[a - 1] - cs[a], 1e-12)
        high = xs[b] if b == len(xs) - 1 else xs[b] + (xs[b + 1] - xs[b]) * (limit - cs[b]) / max(cs[b + 1] - cs[b], 1e-12)
        out.append((float(low), float(high)))
    return out


def calibrate(real: Sequence[Path | str], names: Sequence[str], signals: Sequence[str], check: Sequence[Path | str] = (),
              generations: int = 12, workers: int = 4, seed: int = 0) -> Fit:
    """Find `names` so that the twin of every run in `real` matches it on `signals`."""
    paths = [str(p) for p in real]
    robot = read(paths[0]).robot
    params = Params.load(robot)
    ranges = params.tunable()
    fixed = [n for n in names if n not in ranges]
    if fixed:
        raise ValueError(f"no range in sim.toml for {', '.join(fixed)}; these may move: {', '.join(ranges)}")
    if set(map(str, check)) & set(paths):
        raise ValueError("a run cannot both fit the numbers and check them")
    bounds = [ranges[n] for n in names]
    cost = _Cost(robot, paths, list(names), list(signals))
    start = np.array([params[n] for n in names])
    with ProcessPoolExecutor(workers) as pool:
        found = differential_evolution(cost, bounds, x0=start, popsize=max(4, 16 // len(names)), maxiter=generations,
                                       tol=1e-3, rng=seed, polish=False, updating="deferred",
                                       workers=pool.map)  # pyright: ignore[reportArgumentType] - scipy takes a map too
        best = np.asarray(found.x)
        before = cost(start)
        spans = _profile(cost, best, bounds, float(found.fun), before - float(found.fun), pool)
    rows = []
    for name, x, (lo, hi), (a, b) in zip(names, best, bounds, spans, strict=True):
        width = hi - lo
        verdict = "ok"
        if b - a > 0.7 * width:
            verdict = "cannot tell from these runs"
        elif min(x - lo, hi - x) < 0.02 * width:
            verdict = "at the edge: look at the model"
        rows.append(Found(name, params[name], float(x), a, b, verdict))
    out = Fit(robot, rows, before, float(found.fun), signals=list(signals), runs=[Path(p).name for p in paths])
    if check:
        other = _Cost(robot, [str(p) for p in check], list(names), list(signals))
        out.checked_before, out.checked_after = other(start), other(best)
    return out
