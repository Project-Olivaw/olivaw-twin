"""The Olivaw car in MuJoCo: two driven wheels and a caster, open loop.

The firmware (olivaw-fw) has no sensor of its own movement: the stick becomes a duty for each side,
capped and ramped by `olivaw-drive`, and the car goes wherever the motors take it. With no duty the
L298N lets the motors run free. Origin of the body: on the floor, in the middle of the driven axle.

The IMU signals are what a chip on the plate would say. The car as listed in the vault has none.
"""

from __future__ import annotations

import math

from ...sim.actuators import Battery, GearMotor, Ramp, rpm
from ...sim.params import Params
from ...sim.robot import MATERIALS, VISUAL, Robot

SIDES = {"left": 1, "right": -1}
MOTOR_AT_V = 6.0        # the voltage of the quoted motor figures
CASTER_R = 0.012
YELLOW, BLACK, GREY, CLEAR = "0.97 0.78 0.10 1", "0.13 0.14 0.16 1", "0.45 0.47 0.50 1", "0.80 0.84 0.88 1"


def _f(*v: float) -> str:
    return " ".join(f"{x:.6f}" for x in v)


class Model(Robot):
    name = "car"

    def __init__(self, params: Params, *args: object, **kw: object) -> None:
        super().__init__(params, *args, **kw)       # type: ignore[arg-type]
        p = self.p
        self.ramps = [Ramp(p["slew_per_tick"], p["max_duty"]) for _ in SIDES]
        self.motor = GearMotor(p["motor_stall_nm"], rpm(p["motor_no_load_rpm"]), p["motor_stall_a"], MOTOR_AT_V)
        self.battery = Battery(p["battery_v"], p["battery_ohm"], p["electronics_a"])
        self.wheels = [self.d.joint(s) for s in SIDES]
        self.duty = [0.0, 0.0]
        self.amps, self.taus = [0.0, 0.0], [0.0, 0.0]

    # ---- the machine

    def xml(self) -> str:
        p = self.p
        r, half, tyre = p["wheel_radius_mm"] / 1000, p["track_mm"] / 2000, p["wheel_width_mm"] / 2000
        wheel_m, total = p["wheel_mass_g"] / 1000, p["total_mass_g"] / 1000
        body_m = total - 2 * wheel_m
        com = [total * p["com_x_mm"] / 1000 / body_m, 0.0, (total * p["com_z_mm"] / 1000 - 2 * wheel_m * r) / body_m]
        spin_i = 0.75 * wheel_m * r ** 2            # between a disc and a ring
        side_i = spin_i / 2 + wheel_m * (2 * tyre) ** 2 / 12
        rotor = p["rotor_inertia_gmm2"] * 1e-9 * p["motor_ratio"] ** 2
        cx, inner = p["caster_x_mm"] / 1000, half - tyre - 0.004
        plate_x, plate_h = (cx - 0.015 + 0.075) / 2, (0.075 - cx + 0.015) / 2

        def box(name: str, size: tuple[float, float, float], at: tuple[float, float, float], rgba: str) -> str:
            return f'<geom name="{name}" type="box" size="{_f(*size)}" pos="{_f(*at)}" mass="0" rgba="{rgba}" class="shape"/>'

        shapes = "".join((
            box("plate", (plate_h, inner, 0.0015), (plate_x, 0, r + 0.0125), CLEAR),
            box("pack", (0.0685, 0.021, 0.012), (-0.02, 0, r + 0.027), BLACK),
            box("esp32", (0.026, 0.014, 0.006), (0.05, 0.022, r + 0.026), GREY),
            box("driver", (0.0215, 0.0215, 0.013), (0.05, -0.028, r + 0.028), "0.70 0.15 0.12 1"),
            *(box(f"motor_{s}", (0.035, 0.0095, 0.011), (-0.022, y * (inner - 0.010), r), YELLOW) for s, y in SIDES.items()),
            f'<geom name="stem" type="cylinder" size="0.006 {(r + 0.011 - 2 * CASTER_R) / 2:.6f}" pos="{_f(cx, 0, (r + 0.011 + 2 * CASTER_R) / 2)}" '
            f'mass="0" rgba="{GREY}" class="shape"/>',
            f'<geom name="caster" type="sphere" size="{CASTER_R}" pos="{_f(cx, 0, CASTER_R)}" mass="0" rgba="{BLACK}" group="1" '
            f'contype="2" conaffinity="0" condim="3" priority="1" friction="{p["caster_friction"]} 0.005 0.0001" solref="0.004 1" solimp="0.02 0.9 0.001"/>'))
        wheels = "".join(f"""
      <body name="wheel_{s}" pos="{_f(0, y * half, r)}">
        <joint name="{s}" type="hinge" axis="0 1 0" armature="{rotor:.9f}" frictionloss="{p['drive_friction_nm']}"/>
        <inertial pos="0 0 0" mass="{wheel_m}" diaginertia="{side_i:.9f} {spin_i:.9f} {side_i:.9f}"/>
        <geom name="tyre_{s}" type="cylinder" euler="{math.pi / 2:.6f} 0 0" size="{r} {tyre}" rgba="{BLACK}" class="tyre"/>
        <geom name="rim_{s}" type="cylinder" euler="{math.pi / 2:.6f} 0 0" size="{r - 0.006} {tyre + 0.0005}" rgba="{YELLOW}" class="shape" mass="0"/>
        <geom name="mark_{s}" type="box" size="0.002 {tyre + 0.001} 0.009" pos="0 0 0.014" rgba="{BLACK}" class="shape" mass="0"/>
      </body>""" for s, y in SIDES.items())
        # The tyre is soft: it sinks about 0.4 mm. Against a hard one a robot on many contacts chatters, and its
        # scrub comes out wrong. Its values count, not the floor's, only with a priority: then so does its grip.
        grip = p["floor_friction"] if self.scenario.friction is None else self.scenario.friction
        return f"""<mujoco model="car">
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
    <body name="body" pos="0 0 0">
      <freejoint name="root"/>
      <inertial pos="{_f(*com)}" mass="{body_m:.6f}" diaginertia="{p['roll_inertia_kgm2']} {p['pitch_inertia_kgm2']} {p['yaw_inertia_kgm2']}"/>
      <camera name="side" pos="-0.02 -0.70 0.15" xyaxes="1 0 0 0 0.16 1" mode="trackcom"/>
      <site name="imu" pos="0 0 {r + 0.02:.6f}"/>
      {shapes}{wheels}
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

    # ---- the robot at work

    def control(self, cmd: dict[str, float]) -> None:
        """One tick of the drive loop: mix, cap, ramp.

        `drive` and `turn` are the stick, -1 to 1. A command with `duty_left` goes straight to the
        motors instead: that is how a recorded run is played again.
        """
        if "duty_left" in cmd:
            self.duty = [cmd["duty_left"], cmd["duty_right"]]
            for ramp, duty in zip(self.ramps, self.duty, strict=True):
                ramp.now = duty
            return
        ahead, turn = cmd.get("drive", 0.0), cmd.get("turn", 0.0)
        sides = (min(1.0, max(-1.0, v)) for v in (ahead - turn, ahead + turn))
        # the governor scales the stick by the cap, it does not clip it: full stick is full cap
        self.duty = [ramp.tick(v * ramp.limit) for ramp, v in zip(self.ramps, sides, strict=True)]

    def actuate(self) -> None:
        live, drawn = max(0.0, self.battery.volts - self.p["driver_drop_v"]), self.p["electronics_a"]
        for i, w in enumerate(self.wheels):
            tau, amps = self.motor.step(self.duty[i] * live, float(w.qvel[0])) if self.duty[i] else (0.0, 0.0)
            self.taus[i], self.amps[i] = tau, amps
            drawn += abs(self.duty[i]) * amps
        self.battery.amps = drawn
        self.d.ctrl[:] = self.taus

    def groups(self) -> dict[str, dict[str, float]]:
        return {
            "cmd": {f"duty_{s}": v for s, v in zip(SIDES, self.duty, strict=True)},
            "battery": {"v": self.battery.volts, "a": self.battery.amps},
            "wheel": {f"w_{s}": float(w.qvel[0]) for s, w in zip(SIDES, self.wheels, strict=True)},
            "motor": {f"{k}_{s}": v[i] for i, s in enumerate(SIDES) for k, v in (("a", self.amps), ("tau", self.taus))},
        }
