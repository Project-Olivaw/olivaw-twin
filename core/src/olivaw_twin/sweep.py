"""Many simulations at once, for the two questions that come before building or driving: how sure is
this, given what nobody has measured? And which setting is best in spite of it?"""

from __future__ import annotations

from collections.abc import Callable, Sequence
from concurrent.futures import ProcessPoolExecutor
from dataclasses import dataclass

import numpy as np

from .sim import Params, Scenario, simulate

Job = tuple[str, Scenario, dict[str, float], int]
WORKERS = 4         # a MuJoCo world of these sizes takes under 200 MB, so four stay far from the 16 GB


def _one(job: Job) -> dict[str, float]:
    robot, scenario, changes, seed = job
    try:
        r = simulate(robot, scenario, params=Params.load(robot, changes), seed=seed)
        return r.metrics | {"fell": float(r.fell)}
    except FloatingPointError:
        return {"fell": 1.0, "blew_up": 1.0}


def draws(robot: str, n: int, seed: int = 0, fixed: Sequence[str] = ()) -> list[dict[str, float]]:
    """`n` robots that could all be the real one: every unproven number with a range, spread evenly over it.

    A Latin square: each number's range is cut in n parts and every part is used once, so even a few
    robots cover the ranges.
    """
    p = Params.load(robot)
    names = [k for k in p.tunable() if k in p.unproven() and k not in fixed]
    rng = np.random.default_rng(seed)
    out: list[dict[str, float]] = [{} for _ in range(n)]
    for name in names:
        lo, hi = p.tunable()[name]
        for i, u in enumerate((rng.permutation(n) + rng.random(n)) / n):
            out[i][name] = float(lo + u * (hi - lo))
    return out


def run_all(jobs: list[Job], done: Callable[[int], None] | None = None) -> list[dict[str, float]]:
    """Every job, in order, on a few cores."""
    out = []
    with ProcessPoolExecutor(WORKERS) as pool:
        for i, r in enumerate(pool.map(_one, jobs)):
            out.append(r)
            if done:
                done(i + 1)
    return out


@dataclass
class Spread:
    """What a number may turn out to be over all the robots that could be the real one."""

    metric: str
    low: float      # one in ten is below
    middle: float
    high: float     # one in ten is above


def spread(results: list[dict[str, float]]) -> list[Spread]:
    """10 %, 50 % and 90 % of every metric."""
    names = [k for k in results[0] if k not in ("blew_up",)]
    out = []
    for k in names:
        v = np.array([r[k] for r in results if k in r])
        if len(v):
            out.append(Spread(k, *(float(x) for x in np.percentile(v, (10, 50, 90)))))
    return out


@dataclass
class Choice:
    """One value of a setting, over the same set of possible robots."""

    value: float
    middle: dict[str, float]
    better: float       # share of the possible robots that do better than with the value used today


def choose(robot: str, scenario: Scenario, name: str, values: Sequence[float], metric: str, robots: int = 12, seed: int = 0,
           larger: bool = True) -> list[Choice]:
    """Try each value of one number on the same possible robots, and say how often it beats today's value."""
    p = Params.load(robot)
    worlds = draws(robot, robots, seed, fixed=(name,))
    today = p[name]
    tried = [today] + [v for v in values if abs(v - today) > 1e-12]
    res = run_all([(robot, scenario, w | {name: v}, seed) for v in tried for w in worlds])
    rows = [res[i * robots:(i + 1) * robots] for i in range(len(tried))]
    base = np.array([r.get(metric, np.nan) for r in rows[0]])
    out = []
    for v, row in zip(tried, rows, strict=True):
        got = np.array([r.get(metric, np.nan) for r in row])
        won = (got > base) if larger else (got < base)
        middle = {k: float(np.median([r[k] for r in row if k in r])) for k in rows[0][0] if any(k in r for r in row)}
        out.append(Choice(float(v), middle, float(np.mean(won)) if v != today else 0.0))
    return sorted(out, key=lambda c: c.value)
