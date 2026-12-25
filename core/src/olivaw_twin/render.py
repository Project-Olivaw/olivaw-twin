"""A video straight from the simulator, through ffmpeg. For a look, or for a screen beside the real robot."""

from __future__ import annotations

import subprocess
from pathlib import Path

import mujoco

from . import robots as registry
from .sim.params import Params
from .sim.scenario import Scenario

SIZE, FPS = (1280, 720), 50


def render(robot: str, scenario: Scenario, changes: dict[str, float], out: Path, camera: str = "side") -> Path:
    """Simulate a scenario and film it with one of the model's cameras."""
    r = registry.load(robot)(Params.load(robot, changes), scenario, 0)
    out.parent.mkdir(parents=True, exist_ok=True)
    film = subprocess.Popen(["ffmpeg", "-v", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{SIZE[0]}x{SIZE[1]}",
                             "-r", str(FPS), "-i", "-", "-c:v", "libx264", "-crf", "18", "-pix_fmt", "yuv420p", str(out)],
                            stdin=subprocess.PIPE)
    assert film.stdin
    every_ctl, every_frame = round(1 / (r.control_hz * r.timestep)), round(1 / (FPS * r.timestep))
    with mujoco.Renderer(r.m, SIZE[1], SIZE[0]) as eye:
        for i in range(round(scenario.seconds / r.timestep)):
            if i % every_frame == 0:
                eye.update_scene(r.d, camera)
                film.stdin.write(eye.render().tobytes())
            if i % every_ctl == 0:
                r.control(scenario.command(r.t))
            r.d.xfrc_applied[r.body, :3] = 0
            for p in scenario.pushes:
                if p.t <= r.t < p.t + p.seconds:
                    r.d.xfrc_applied[r.body, :3] += p.force
            r.actuate()
            mujoco.mj_step(r.m, r.d)
    film.stdin.close()
    if film.wait():
        raise RuntimeError("ffmpeg failed")
    return out
