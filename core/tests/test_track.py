"""The camera as an instrument: film the simulated robot, and compare the film with the simulator's truth."""

import subprocess

import mujoco
import numpy as np
import pytest

from olivaw_twin.links.track import Colour, track
from olivaw_twin.log import read
from olivaw_twin.robots.potro.model import Model
from olivaw_twin.sim import LIBRARY, Params

APART = 0.07      # wider than this and the legs cover them for part of every step


def film(path, seconds=3.0, fps=30, w=960, h=320):
    """POTRO walking past a still camera, with two magenta stickers on the near side of the hull."""
    r = Model(Params.load("potro", {"drive_efficiency": 0.8}), LIBRARY["flat"])
    ren = mujoco.Renderer(r.m, h, w)
    cam = mujoco.MjvCamera()
    cam.azimuth, cam.elevation, cam.distance, cam.lookat[:] = 90, 0, 4.0, [0.12, 0, 0.1]
    r.m.vis.global_.fovy = 5.5
    truth, raw = [], []
    for i in range(round(seconds / r.timestep) + 1):
        if i % round(1 / fps / r.timestep) == 0:
            ren.update_scene(r.d, cam)
            for s in (-1, 1):
                g = ren.scene.geoms[ren.scene.ngeom]
                at = r.d.xpos[r.body] + r.d.xmat[r.body].reshape(3, 3) @ np.array([s * APART / 2, -0.040, 0.029])
                mujoco.mjv_initGeom(g, mujoco.mjtGeom.mjGEOM_SPHERE, np.full(3, 0.005), at, np.eye(3).ravel(),
                                    np.array([1, 0, 0.8, 1], np.float32))
                g.emission = 1
                ren.scene.ngeom += 1
            raw.append(ren.render().tobytes())
            truth.append((r.t, r.truth()["x"], r.truth()["z"], r.truth()["pitch"]))
        if i % 40 == 0:
            r.control(r.scenario.command(r.t))
        r.actuate()
        mujoco.mj_step(r.m, r.d)
    subprocess.run(["ffmpeg", "-v", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{w}x{h}", "-r", str(fps),
                    "-i", "-", "-c:v", "libx264", "-crf", "18", "-pix_fmt", "yuv420p", str(path)], input=b"".join(raw), check=True)
    return np.array(truth)


def test_the_film_gives_back_the_motion(tmp_path):
    truth = film(tmp_path / "walk.mp4")
    q = track(tmp_path / "walk.mp4", tmp_path / "walk.mcap", "potro", APART * 1000, Colour.from_hex("ff00cc"))
    run = read(tmp_path / "walk.mcap")
    t = truth[:-1, 0]
    x, z, pitch = (run.at(f"truth.{n}", t) for n in ("x", "z", "pitch"))
    assert run.source == "track" and q["seen"] > 0.98
    assert truth[-1, 1] > 0.15                                                          # it walked
    assert np.nanmax(np.abs(x - (truth[:-1, 1] - truth[0, 1]))) < 0.006                 # millimetres, over the whole path
    assert np.degrees(np.sqrt(np.nanmean((pitch - truth[:-1, 3]) ** 2))) < 0.8
    assert np.nanstd(z) == pytest.approx(np.std(truth[:, 2]), abs=0.002)


def test_a_grey_sticker_is_refused():
    with pytest.raises(ValueError, match="too grey"):
        Colour.from_hex("808080")
