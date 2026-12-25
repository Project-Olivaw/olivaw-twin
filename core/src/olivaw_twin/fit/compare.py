"""Two runs of the same test, one over the other."""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from ..log import Run
from .features import features

RATE = 100.0
# What to line two runs up by, best first: the command is the same in both by definition.
ALIGN_BY = ("cmd.duty", "cmd.duty_left", "cmd.vx", "cmd.throttle", "cmd.pitch", "est.pitch", "truth.pitch", "imu.gy",
            "truth.x", "est.x")
SKIP = ("link.",)


def lag_between(a: Run, b: Run, signal: str, most: float = 10.0) -> tuple[float, float]:
    """(seconds to add to b's clock so that it matches a, correlation at that shift)."""
    end = max(a.duration, b.duration)
    t = np.arange(0.0, end, 1 / RATE)
    x, y = (np.nan_to_num(r.at(signal, t) - np.nanmean(r.get(signal)[1])) for r in (a, b))
    if not np.any(x) or not np.any(y):
        return 0.0, 0.0
    n = 2 * len(t)
    c = np.fft.irfft(np.fft.rfft(x, n) * np.conj(np.fft.rfft(y, n)), n)
    k = min(int(most * RATE), len(t) - 50)
    if k <= 0:
        return 0.0, 0.0
    shifts = np.concatenate([np.arange(0, k), np.arange(-k + 1, 0)])
    rough = int(shifts[np.argmax(c[shifts])])

    def overlap(shift: int) -> float:
        """Correlation over the part both runs have, which the quick search above cannot do."""
        u, v = (x[shift:], y[:len(y) - shift]) if shift >= 0 else (x[:shift], y[-shift:])
        n_a, n_b = round(a.duration * RATE) - max(shift, 0), round(b.duration * RATE) + min(shift, 0)
        u, v = u[:min(n_a, n_b)], v[:min(n_a, n_b)]
        return float(np.corrcoef(u, v)[0, 1]) if len(u) > 20 and np.std(u) > 0 and np.std(v) > 0 else -1.0

    near = [i for i in range(rough - 8, rough + 9) if abs(i) < k]
    scores = [overlap(i) for i in near]
    best = int(np.argmax(scores))
    return near[best] / RATE, scores[best]


@dataclass
class Row:
    """One signal in both runs. `off` is the error of the traces over the swing of the first run."""

    signal: str
    unit: str
    rmse: float
    bias: float
    off: float
    match: float
    a: dict[str, float]
    b: dict[str, float]


@dataclass
class Comparison:
    """`a` is the reference: normally the real robot."""

    a: Run
    b: Run
    lag: float
    aligned_by: str
    correlation: float
    rows: list[Row] = field(default_factory=list)
    warnings: list[str] = field(default_factory=list)

    def score(self) -> float:
        """One number for the gap: the mean, over the signals, of how far the features are apart. 0 is the same."""
        return float(np.mean([feature_gap(r.a, r.b) for r in self.rows])) if self.rows else float("nan")

    def table(self) -> str:
        out = [f"a: {self.a.path.name} ({self.a.robot}, {self.a.source})",
               f"b: {self.b.path.name} ({self.b.robot}, {self.b.source}), moved {self.lag:+.2f} s, lined up by "
               f"{self.aligned_by} (correlation {self.correlation:.2f})", "",
               f"{'signal':18s}{'unit':>7s}{'mean a':>11s}{'mean b':>11s}{'swing a':>10s}{'swing b':>10s}"
               f"{'Hz a':>7s}{'Hz b':>7s}{'rmse':>10s}{'corr':>7s}"]
        for r in self.rows:
            out.append(f"{r.signal:18s}{r.unit:>7s}{r.a['mean']:11.4f}{r.b['mean']:11.4f}{r.a['swing']:10.4f}"
                       f"{r.b['swing']:10.4f}{r.a['rhythm']:7.2f}{r.b['rhythm']:7.2f}{r.rmse:10.4f}{r.match:7.2f}")
        out += ["", f"gap: {self.score():.3f}  (0 is identical, 1 is as far off as the signals are large)"]
        return "\n".join(out + [f"warning: {w}" for w in self.warnings])


def feature_gap(a: dict[str, float], b: dict[str, float]) -> float:
    """How far two feature sets are apart, each part against the size of the reference signal."""
    size = max(abs(a["mean"]), a["swing"], 1e-9)
    parts = [(a["mean"] - b["mean"]) / size, (a["swing"] - b["swing"]) / size]
    if a["rhythm"] > 0:
        parts.append((a["rhythm"] - b["rhythm"]) / a["rhythm"])
    return float(np.sqrt(np.mean(np.square(parts))))


def compare(a: Run, b: Run, signals: list[str] | None = None, lag: float | None = None) -> Comparison:
    """Line `b` up with `a` and measure every signal they share."""
    shared = [s for s in a.signals() if b.has(s) and not s.startswith(SKIP)]
    if signals:
        missing = [s for s in signals if s not in shared]
        if missing:
            raise ValueError(f"not in both runs: {', '.join(missing)}; shared: {', '.join(shared) or 'nothing'}")
        shared = signals
    by = next((s for s in ALIGN_BY if a.has(s) and b.has(s) and np.nanstd(a.get(s)[1]) > 1e-6), "")
    found, corr = lag_between(a, b, by) if by and lag is None else (lag or 0.0, 1.0)
    c = Comparison(a, b, found, by or "nothing", corr)
    if a.robot != b.robot:
        c.warnings.append(f"these are two robots: {a.robot} and {b.robot}")
    if lag is None and corr < 0.8:
        c.warnings.append("the two runs do not line up well: was it the same test?")
    t = np.arange(max(0.0, found), min(a.duration, b.duration + found), 1 / RATE)
    if len(t) < 10:
        raise ValueError("the two runs do not overlap in time")
    for s in shared:
        if a.unit(s) != b.unit(s):
            raise ValueError(f"{s} is in {a.unit(s)} in one run and {b.unit(s)} in the other")
        x, y = a.at(s, t), b.at(s, t - found)
        good = np.isfinite(x) & np.isfinite(y)
        fa, fb = features(a, s, t[0], t[-1]), features(b, s, t[0] - found, t[-1] - found)
        if good.sum() < 10 or not fa or not fb:
            continue
        x, y = x[good], y[good]
        swing = float(np.std(x))
        rmse = float(np.sqrt(np.mean((x - y) ** 2)))
        both = swing > 1e-9 and np.std(y) > 1e-9
        c.rows.append(Row(s, a.unit(s), rmse, float(np.mean(y - x)), rmse / max(swing, 1e-9),
                          float(np.corrcoef(x, y)[0, 1]) if both else float("nan"), fa, fb))
    return c
