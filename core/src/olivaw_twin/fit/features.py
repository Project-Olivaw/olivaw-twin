"""What a signal looks like, in a few numbers.

Two walking robots that differ by one percent in step rate are out of step after fifty steps, and
then the difference between the two traces says nothing. The average, the size of the swing and the
rhythm still say how alike they are, so those are what a calibration compares.
"""

from __future__ import annotations

import numpy as np

from ..log import Run


def rhythm(t: np.ndarray, x: np.ndarray) -> float:
    """The main frequency in Hz, 0 if there is none that stands out. Better than one bin of the spectrum."""
    n = len(x)
    if n < 32 or np.std(x) < 1e-9:
        return 0.0
    even = np.linspace(t[0], t[-1], n)
    y = np.interp(even, t, x)
    y = (y - np.polyval(np.polyfit(even, y, 1), even)) * np.hanning(n)
    power = np.abs(np.fft.rfft(y, 4 * n)) ** 2
    hz = np.fft.rfftfreq(4 * n, (t[-1] - t[0]) / (n - 1))
    k = int(np.argmax(power[4:]) + 4)
    if k + 1 >= len(power) or power[k] < 0.08 * power.sum():
        return 0.0
    a, b, c = np.log(power[k - 1:k + 2] + 1e-30)
    peak = (a - c) / (2 * (a - 2 * b + c)) if a - 2 * b + c else 0.0
    return float(hz[k] + peak * (hz[1] - hz[0]))


def features(run: Run, signal: str, t0: float | None = None, t1: float | None = None) -> dict[str, float]:
    """mean, swing (standard deviation), low and high (5th and 95th percentile), rhythm, slope."""
    t, x = run.get(signal)
    keep = np.isfinite(x)
    if t0 is not None:
        keep &= t >= t0
    if t1 is not None:
        keep &= t <= t1
    t, x = t[keep], x[keep]
    if len(x) < 8:
        return {}
    return {"mean": float(x.mean()), "swing": float(x.std()), "low": float(np.percentile(x, 5)),
            "high": float(np.percentile(x, 95)), "rhythm": rhythm(t, x), "slope": float(np.polyfit(t, x, 1)[0])}
