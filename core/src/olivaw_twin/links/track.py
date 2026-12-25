"""A phone video as a measuring instrument, for a robot without sensors.

Two round stickers of one colour go on the side of the robot, on a horizontal line, a known distance
apart. The camera stands still, level, square to the path. Every frame gives where the middle point
is, how high, and how much the robot leans: position, height and pitch, measured from outside.

ffmpeg reads the video, so there is no other dependency. What limits the result is the angle of the
camera: keep it at least ten robot lengths away and zoom in, and the error of the scale over the path
stays near one percent. `twin track --help` has the steps.
"""

from __future__ import annotations

import colorsys
import json
import subprocess
from collections.abc import Iterator
from dataclasses import dataclass
from pathlib import Path
from typing import cast

import numpy as np
from scipy import ndimage

from ..log import RunWriter

WIDTH = 960


@dataclass(frozen=True)
class Colour:
    """A sticker colour: hue in degrees, and how far from it still counts."""

    hue: float
    spread: float = 14.0
    min_saturation: float = 0.45
    min_value: float = 0.25

    @classmethod
    def from_hex(cls, text: str) -> Colour:
        r, g, b = (int(text.lstrip("#")[i:i + 2], 16) / 255 for i in (0, 2, 4))
        h, s, _ = colorsys.rgb_to_hsv(r, g, b)
        if s < 0.3:
            raise ValueError(f"{text} is too grey to follow; use a strong colour that is nowhere else in the picture")
        return cls(h * 360)

    def mask(self, rgb: np.ndarray) -> np.ndarray:
        """Where the picture has this colour."""
        x = rgb.astype(np.float32) / 255
        hi, lo = x.max(-1), x.min(-1)
        d = np.maximum(hi - lo, 1e-6)
        r, g, b = x[..., 0], x[..., 1], x[..., 2]
        h = np.where(hi == r, (g - b) / d % 6, np.where(hi == g, (b - r) / d + 2, (r - g) / d + 4)) * 60
        away = np.abs((h - self.hue + 180) % 360 - 180)
        return (away < self.spread) & (hi - lo > self.min_saturation * hi) & (hi > self.min_value)


def frames(video: Path | str) -> Iterator[tuple[float, np.ndarray]]:
    """(time, picture) of a video, scaled to a fixed width."""
    info = json.loads(subprocess.run(
        ["ffprobe", "-v", "error", "-select_streams", "v:0", "-show_entries",
         "stream=width,height,avg_frame_rate:stream_side_data=rotation", "-of", "json", str(video)],
        check=True, capture_output=True, text=True).stdout)["streams"][0]
    w, h = int(info["width"]), int(info["height"])
    turn = next((abs(int(d["rotation"])) for d in info.get("side_data_list", []) if "rotation" in d), 0)
    if turn in (90, 270):
        w, h = h, w
    num, den = map(int, info["avg_frame_rate"].split("/"))
    fps = num / den
    out_w = min(WIDTH, w)
    out_h = round(h * out_w / w / 2) * 2
    p = subprocess.Popen(["ffmpeg", "-v", "error", "-i", str(video), "-vf", f"fps={fps},scale={out_w}:{out_h}",
                          "-f", "rawvideo", "-pix_fmt", "rgb24", "-"], stdout=subprocess.PIPE)
    assert p.stdout
    size, i = out_w * out_h * 3, 0
    try:
        while len(raw := p.stdout.read(size)) == size:
            yield i / fps, np.frombuffer(raw, np.uint8).reshape(out_h, out_w, 3)
            i += 1
    finally:
        p.stdout.close()
        p.terminate()
        p.wait()


def stickers(rgb: np.ndarray, colour: Colour, min_px: int = 12) -> np.ndarray | None:
    """Centres of the two largest spots of the colour, left one first, or None."""
    mask = ndimage.binary_opening(colour.mask(rgb))
    labels, n = cast(tuple[np.ndarray, int], ndimage.label(mask))
    if n < 2:
        return None
    area = ndimage.sum_labels(mask, labels, np.arange(1, n + 1))
    first, second = np.argsort(area)[::-1][:2]
    if area[second] < min_px or area[second] < 0.25 * area[first]:
        return None
    yx = np.array(ndimage.center_of_mass(mask, labels, [first + 1, second + 1]))
    return yx[np.argsort(yx[:, 1])][:, ::-1]


def track(video: Path | str, out: Path | str, robot: str, apart_mm: float, colour: Colour, moves: str = "right",
          height_mm: float = 0.0) -> dict[str, float]:
    """Write a run (source "track") with truth.x, truth.z and truth.pitch. Returns how well it went."""
    if moves not in ("left", "right"):
        raise ValueError("the robot moves left or right in the picture")
    times, spots, seen, lost = [], [], 0, 0
    for t, rgb in frames(video):
        seen += 1
        s = stickers(rgb, colour)
        if s is None:
            lost += 1
            continue
        times.append(t)
        spots.append(s)
    if len(times) < 10:
        raise ValueError(f"the two stickers were found in {len(times)} of {seen} pictures: check the colour and the light")
    p = np.array(spots)                                         # picture, sticker, (x right, y down)
    apart_px = np.linalg.norm(p[:, 1] - p[:, 0], axis=1)
    good = np.abs(apart_px / np.median(apart_px) - 1) < 0.08    # a wrong spot changes the distance
    p, t = p[good], np.array(times)[good]
    scale = apart_mm / 1000 / float(np.median(apart_px[good]))
    # the camera's own tilt and the stickers' are one constant: pitch is measured from the first tenth of a second
    ang = np.unwrap(np.arctan2(-(p[:, 1, 1] - p[:, 0, 1]), p[:, 1, 0] - p[:, 0, 0]))
    level = float(np.median(ang[t <= t[0] + 0.1]))
    mid = p.mean(axis=1)
    sign = 1.0 if moves == "right" else -1.0
    x = sign * (mid[:, 0] - mid[0, 0]) * scale
    z = height_mm / 1000 - (mid[:, 1] - mid[0, 1]) * scale
    pitch = -sign * (ang - level)                               # nose down is positive
    quality = {"seen": float(good.sum() / seen), "scale_mm_per_px": scale * 1000,
               "scale_spread": float(np.std(apart_px[good]) / np.median(apart_px[good]))}
    with RunWriter(out, robot, "track", meta={"video": Path(video).name, "quality": quality}) as w:
        for i in range(len(t)):
            w.write("truth", t[i] - t[0], {"x": x[i], "z": z[i], "pitch": pitch[i]})
    return quality
