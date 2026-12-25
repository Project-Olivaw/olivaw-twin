"""ESTEL in MuJoCo: a body on two wheels, held up by its own firmware.

Every 4 ms the firmware (estel/firmware/estel-sitl) gets what the IMU chip would read, in raw counts
on the chip's own axes, and answers with the step pulses for both motors. They play one period later,
as on the robot. The motors are magnetic springs that can lose steps (stepper.py).

The run starts when the hand lets go: before t = 0 the robot has been held still for the gyro's
calibration, armed, and held until the firmware switches the motors on.
"""

from __future__ import annotations

import math

import numpy as np

from ...sim.actuators import Battery
from ...sim.params import Params
from ...sim.robot import MATERIALS, VISUAL, Robot
from ...sim.sitl import Sitl
from .stepper import Stepper

SIDES = ("left", "right")
ORANGE, BLACK, WHITE, GREY = "0.95 0.45 0.10 1", "0.13 0.14 0.16 1", "0.90 0.91 0.92 1", "0.45 0.47 0.50 1"
AXES = {"+x": (0, 1), "-x": (0, -1), "+y": (1, 1), "-y": (1, -1), "+z": (2, 1), "-z": (2, -1)}
G = 9.80665


def _f(*v: float) -> str:
    return " ".join(f"{x:.6f}" for x in v)


class Model(Robot):
    """The bare frame, without the shell."""

    name = "estel"
    control_hz = 250
    log_hz = 125

    def __init__(self, params: Params, *args: object, **kw: object) -> None:
        hw = self.hw = params.hardware
        self.r = hw["wheel"]["diameter_mm"] / 2000
        self.half_track = (hw["frame"]["inner_width_mm"] / 2 + hw["frame"]["plate_mm"] + hw["wheel"]["plate_gap_mm"]
                           + hw["wheel"]["width_mm"] / 2) / 1000
        super().__init__(params, *args, **kw)       # type: ignore[arg-type]
        c, p = hw["control"], self.p
        usteps = hw["motor"]["full_steps_per_rev"] * hw["driver"]["microsteps"]
        self.motors = [Stepper(p["stepper_torque_nm"], p["stepper_speed_share"], c["max_speed_m_s"] / self.r,
                               p["stepper_damping_nms"], usteps) for _ in SIDES]
        self.wiring = (c["left_direction"], c["right_direction"])
        self.wheels = [self.d.joint(s) for s in SIDES]
        self.battery = Battery(p["battery_v"], p["battery_ohm"])
        self.taus = [0.0, 0.0]
        self.tick_t = 0.0           # when the present control period began
        # the chip: which of its axes points where, its scales, and its errors
        fwd, up = AXES[hw["imu"]["forward_axis"]], AXES[hw["imu"]["up_axis"]]
        turn = np.zeros((3, 3))     # robot axes -> chip axes
        turn[fwd[0], 0], turn[up[0], 2] = fwd[1], up[1]
        turn[:, 1] = np.cross(turn[:, 2], turn[:, 0])
        self.to_chip = turn
        self.lsb = np.array([hw["imu"]["accel_range_g"] * G / 32768] * 3 + [np.radians(hw["imu"]["gyro_range_dps"]) / 32768] * 3)
        self.quiet = not self.scenario.noise
        self.bias = np.zeros(3) if self.quiet else self.rng.uniform(-1, 1, 3) * hw["imu"]["gyro_bias_rad_s"]
        self.smooth: np.ndarray | None = None       # after the chip's low-pass
        # the firmware
        self.fw = Sitl("estel", "estel-sitl")
        self.clock_ms = 0           # the firmware's clock when the hand lets go
        self.ready = False
        self.pending: dict | None = None
        self.said: dict = {"tilt": [0.0] * 3, "rate_rad_s": 0.0, "wheel_m_s": 0.0, "mode": "disarmed"}
        self.stick = (0, 0)
        self.lines: list[str] = []
        self.news: list[tuple[str, str]] = []

    # ---- the machine

    def xml(self) -> str:
        p, f, w = self.p, self.hw["frame"], self.hw["wheel"]
        z = lambda mm: mm / 1000 - self.r           # noqa: E731 - from the floor to the axle
        x, plate_y = f["depth_mm"] / 2000, (f["inner_width_mm"] + f["plate_mm"]) / 2000
        inner, top = f["inner_width_mm"] / 2000, f["top_bottom_z_mm"] + f["top_mm"]
        imu_z = z(f["tray_bottom_z_mm"] - self.hw["imu"]["board_thickness_mm"])
        b, e = self.hw["battery"], self.hw["motor"]
        wheel_m, wheel_i = p["wheels_mass_g"] / 2000, p["wheels_inertia_kgm2"] / 2
        side_i = wheel_i / 2 + wheel_m * (w["width_mm"] / 1000) ** 2 / 12     # anything round about its axle

        def box(name: str, half: tuple[float, float, float], at: tuple[float, float, float], rgba: str, extra: str = "") -> str:
            return f'<geom name="{name}" type="box" size="{_f(*half)}" pos="{_f(*at)}" mass="0" rgba="{rgba}" class="shape" {extra}/>'

        def level(name: str, low: float, thick: float, rgba: str) -> str:
            return box(name, (x, inner, thick / 2000), (0, 0, z(low + thick / 2)), rgba)

        frame = "".join((
            *(box(f"plate_{s}", (x, f["plate_mm"] / 2000, (top - f["plate_bottom_z_mm"]) / 2000),
                  (0, y * plate_y, z((top + f["plate_bottom_z_mm"]) / 2)), WHITE) for s, y in zip(SIDES, (1, -1), strict=True)),
            level("tray", f["tray_bottom_z_mm"], f["floor_mm"], WHITE), level("deck", f["deck_bottom_z_mm"], f["floor_mm"], WHITE),
            level("top", f["top_bottom_z_mm"], f["top_mm"], ORANGE),
            box("pack", (b["width_mm"] / 2000, b["length_mm"] / 2000, b["height_mm"] / 2000),
                (0, 0, z(f["tray_bottom_z_mm"] + f["floor_mm"] + b["height_mm"] / 2)), BLACK),
            *(box(f"motor_{s}", (e["face_mm"] / 2000, e["body_length_mm"] / 2000, e["face_mm"] / 2000),
                  (0, y * (inner - e["body_length_mm"] / 2000), 0), GREY) for s, y in zip(SIDES, (1, -1), strict=True)),
            *(box(f"bumper_{s}", (0.0025, plate_y, 0.0055), (y * (x + 0.0025), 0, z(top - 5.5)), BLACK,
                  'contype="2" conaffinity="0"') for s, y in (("front", 1), ("back", -1)))))
        wheels = "".join(f"""
      <body name="wheel_{s}" pos="0 {y * self.half_track:.6f} 0">
        <joint name="{s}" type="hinge" axis="0 1 0" frictionloss="{p['axle_friction_nm']}"/>
        <inertial pos="0 0 0" mass="{wheel_m:.6f}" diaginertia="{side_i:.9f} {wheel_i:.9f} {side_i:.9f}"/>
        <geom name="tyre_{s}" type="cylinder" euler="{math.pi / 2:.6f} 0 0" size="{self.r} {w['tyre_width_mm'] / 2000}" rgba="{BLACK}" class="tyre"/>
        <geom name="rim_{s}" type="cylinder" euler="{math.pi / 2:.6f} 0 0" size="{self.r - 0.006} {w['width_mm'] / 2000}" rgba="{ORANGE}" class="shape" mass="0"/>
        <geom name="mark_{s}" type="box" size="0.003 {w['width_mm'] / 2000 + 0.0005} 0.012" pos="0 0 {self.r - 0.02}" rgba="{WHITE}" class="shape" mass="0"/>
      </body>""" for s, y in zip(SIDES, (1, -1), strict=True))
        # The tyre is soft: it sinks about 0.4 mm. Against a hard one a robot on many contacts chatters, and its
        # scrub comes out wrong. Its values count, not the floor's, only with a priority: then so does its grip.
        grip = p["floor_friction"] if self.scenario.friction is None else self.scenario.friction
        return f"""<mujoco model="estel">
  <compiler angle="radian" autolimits="true"/>
  {VISUAL}
  <option timestep="{self.timestep}" integrator="implicitfast" solver="Newton" iterations="50" tolerance="1e-10" impratio="10" cone="elliptic"/>
  <default>
    <default class="shape"><geom contype="0" conaffinity="0" group="1"/></default>
    <default class="tyre"><geom contype="2" conaffinity="0" group="1" mass="0" condim="3" priority="1" friction="{grip} 0.005 0.0001" solref="0.004 1" solimp="0.02 0.9 0.001"/></default>
  </default>
  <asset>
    {MATERIALS}
  </asset>
  <worldbody>
    <light pos="0 -1 2" dir="0 0.4 -1" diffuse="0.8 0.8 0.8" castshadow="true"/>
    {self.scenario.floor(p["floor_friction"], self.seed)}
    <body name="body" pos="0 0 {self.r:.6f}">
      <freejoint name="root"/>
      <inertial pos="{_f(p['com_x_mm'] / 1000, 0, p['com_z_mm'] / 1000)}" mass="{p['body_mass_g'] / 1000:.6f}" diaginertia="{p['roll_inertia_kgm2']} {p['pitch_inertia_kgm2']} {p['yaw_inertia_kgm2']}"/>
      <camera name="side" pos="0 -0.70 0.10" xyaxes="1 0 0 0 0.08 1" mode="trackcom"/>
      <site name="imu" pos="0 0 {imu_z:.6f}"/>
      {frame}{wheels}
    </body>
  </worldbody>
  <actuator>
    <motor name="left" joint="left"/>
    <motor name="right" joint="right"/>
  </actuator>
  <sensor>
    <accelerometer name="accel" site="imu"/>
    <gyro name="gyro" site="imu"/>
  </sensor>
</mujoco>"""

    # ---- the chip

    def _chip(self, x: np.ndarray, moving: bool) -> np.ndarray:
        """Accelerometer and gyro in the robot's axes, with the noise of hardware.toml, in whole counts of the chip."""
        i, x = self.hw["imu"], x.copy()
        if not self.quiet:
            dt = 1 / self.control_hz
            self.bias += i["gyro_bias_walk_rad_s_sqrt_s"] * math.sqrt(dt) * self.rng.normal(size=3)
            shake = math.hypot(i["accel_noise_m_s2"], i["accel_vibration_m_s2"] if moving else 0.0)
            x[:3] += shake * self.rng.normal(size=3)
            x[3:] += self.bias + i["gyro_noise_rad_s"] * self.rng.normal(size=3)
        chip = np.concatenate([self.to_chip @ x[:3], self.to_chip @ x[3:]])
        counts = np.clip(np.round(chip / self.lsb), -32768, 32767)
        back = counts * self.lsb
        self.reading = np.concatenate([self.to_chip.T @ back[:3], self.to_chip.T @ back[3:]])
        return counts

    def _tick(self, x: np.ndarray, moving: bool, now_ms: int, **more: object) -> dict:
        counts = [int(v) for v in self._chip(x, moving)]
        said = self.fw.ask({"t_ms": now_ms, "accel": counts[:3], "gyro": counts[3:], **more})
        if said["mode"] != self.said["mode"]:
            self.news.append((said["mode"], "fault" if said["mode"].startswith("fault") else "info"))
        self.said = said
        return said

    def _hold(self) -> None:
        """A hand holds the robot as it stands now until the motors come on. Not part of the run."""
        up = self.d.xmat[self.body].reshape(3, 3).T @ np.array([0.0, 0.0, G])
        still, dt_ms = np.concatenate([up, np.zeros(3)]), 1000 // self.control_hz
        more: dict[str, object] = {"battery_mv": round(self.battery.volts * 1000), "driver_ready": True}
        for _ in range(3 * self.control_hz):
            said = self._tick(still, False, self.clock_ms, **more)
            self.clock_ms += dt_ms
            more = {"line": "arm"} if said["calibrated"] and said["mode"] == "disarmed" else {}
            if said["enable"]:
                self.pending = said
                break
        self.smooth, self.ready = still, True

    def console(self, line: str) -> None:
        """A line on the robot's serial console before the next tick: pid, lqr, comp, kalman, ekf, stop."""
        self.lines.append(line)

    # ---- the robot at work

    def control(self, cmd: dict[str, float]) -> None:
        """One turn of the firmware's control task: play the pulses decided last time, read the chip, decide.

        `drive` and `turn` are the stick, -1 to 1. `vx` and `yaw_rate` are what a recorded run asked for.
        """
        c = self.hw["control"]
        if not self.ready:
            self._hold()
        ahead = cmd["vx"] / c["drive_speed_m_s"] if "vx" in cmd else cmd.get("drive", 0.0)
        turn = cmd["yaw_rate"] / c["drive_yaw_rad_s"] if "yaw_rate" in cmd else cmd.get("turn", 0.0)
        self.stick = tuple(round(1000 * min(1.0, max(-1.0, v))) for v in (ahead - turn, ahead + turn))   # the phone's two tracks
        play, self.tick_t = self.pending, self.t
        on = bool(play and play["enable"])
        assert self.smooth is not None
        more = {"line": self.lines.pop(0)} if self.lines else {}
        said = self._tick(self.smooth, on, self.clock_ms + round(self.t * 1000),
                          drive=f"{self.stick[0]},{self.stick[1]}", battery_mv=round(self.battery.volts * 1000), **more)
        for m, wheel, side, sign in zip(self.motors, self.wheels, SIDES, self.wiring, strict=True):
            m.switch(on and said["enable"], float(wheel.qpos[0]))       # a stop does not wait for the next period
            if play and on:
                m.play(play[side], sign)
        self.pending = said

    def actuate(self) -> None:
        raw = np.concatenate([self.d.sensor("accel").data, self.d.sensor("gyro").data])
        if self.smooth is not None and self.t > 0:
            self.smooth = self.smooth + (1 - math.exp(-2 * math.pi * self.hw["imu"]["dlpf_hz"] * self.timestep)) * (raw - self.smooth)
        into = self.t - self.tick_t
        self.taus = [m.step(into, self.timestep, float(w.qpos[0]), float(w.qvel[0])) for m, w in zip(self.motors, self.wheels, strict=True)]
        self.d.ctrl[:] = self.taus
        amps, watts = self.hw["driver"]["run_current_ma"] / 1000, 0.0
        for m, w, tau in zip(self.motors, self.wheels, self.taus, strict=True):
            if m.enabled:       # two coils a motor carry the run current whatever the load is
                watts += 2 * amps ** 2 * self.p["phase_ohm"] + max(0.0, tau * float(w.qvel[0]))
        self.battery.amps = watts / max(self.battery.volts, 1.0) + 0.12      # 0.12 A: ESP32 with its radio on

    def sense(self, dt: float) -> dict[str, dict[str, float]]:
        """The chip as the firmware last read it, and what the firmware makes of it."""
        s = self.said
        comp, kalman, ekf = s["tilt"]
        self.tilt.pitch = ekf
        return {"imu": dict(zip(("ax", "ay", "az", "gx", "gy", "gz"), self.reading.tolist(), strict=True)),
                "est": {"pitch": ekf, "pitch_rate": s["rate_rad_s"], "vx": s["wheel_m_s"] + self.r * s["rate_rad_s"],
                        "pitch_complementary": comp, "pitch_kalman": kalman}}

    def groups(self) -> dict[str, dict[str, float]]:
        c, (left, right) = self.hw["control"], self.stick
        return {
            "cmd": {"vx": (left + right) / 2000 * c["drive_speed_m_s"], "yaw_rate": (right - left) / 2000 * c["drive_yaw_rad_s"]},
            "battery": {"v": self.battery.volts, "a": self.battery.amps},
            "wheel": {f"{k}_{s}": float(v[0]) for s, w in zip(SIDES, self.wheels, strict=True) for k, v in (("angle", w.qpos), ("w", w.qvel))},
            "motor": {f"tau_{s}": t for s, t in zip(SIDES, self.taus, strict=True)},
        }

    def events(self) -> list[tuple[str, str]]:
        news, self.news = self.news, []
        return news

    # ---- checks

    def lean(self, pitch: float) -> None:
        """Stand it leaning forward by this angle, before the run starts."""
        self.d.qpos[3:7] = [math.cos(pitch / 2), 0, math.sin(pitch / 2), 0]

    def lost_steps(self) -> list[int]:
        """Full steps each motor has lost."""
        return [4 * m.notches_lost(float(w.qpos[0])) for m, w in zip(self.motors, self.wheels, strict=True)]
