"""Sesame: a body on four legs of two hobby servos each, moved by its firmware's own code (`sesame-sitl`).

The firmware plays its gaits from tables and limits how fast a goal may move; it knows nothing of
what the robot does. There is no IMU on this robot, so the simulated one says nothing about it either.
The model is boxes and distances (sim.toml). A run starts with the robot standing.

A joint's angle is the servo's own, minus the 90 degrees at which all legs stick out sideways.
`battery` is the 5 V rail with the bench supply on it, not the 9 V battery.
"""

from __future__ import annotations

import math

import mujoco
import numpy as np

from ...sim.actuators import PositionServo
from ...sim.mjcf import weigh
from ...sim.robot import MATERIALS, VISUAL, Robot
from ...sim.sitl import Sitl

JOINTS = ("R1", "R2", "L1", "L2", "R4", "R3", "L3", "L4")       # the firmware's channel order
# hip, knee, front or rear, left or right, which side of the leg its foot is on, which way its knee servo turns
LEGS = (("R1", "R3", 1, -1, 1, 1), ("R2", "R4", -1, -1, -1, -1), ("L1", "L3", 1, 1, -1, -1), ("L2", "L4", -1, 1, 1, 1))
CENTRE_US = 1616                            # the firmware's pulse for 90 degrees
GAITS = {(1, 0): "forward", (-1, 0): "backward", (0, 1): "left", (0, -1): "right"}
LIE_S, RISE_S = 0.3, 1.5


class Model(Robot):
    """Eight MG90S, 50 Hz."""

    name = "sesame"
    control_hz = 50

    # ---- the model

    def _leg(self, hip: str, knee: str, x: int, y: int, foot: int, turn: int) -> str:
        """A hip that turns about the vertical with a femur on it, and a foot that carries its own servo."""
        p = self.p
        a, b, h = p["half_wheelbase_mm"] / 1000 * x, p["half_track_mm"] / 1000 * y, p["knee_height_mm"] / 1000
        femur, long, side = p["femur_mm"] / 1000, p["foot_mm"] / 1000, p["foot_side_mm"] / 1000 * foot
        return f"""
      <body name="hip_{hip}" pos="{a} {b} {h}" euler="0 0 {math.pi / 2 * y}">
        <joint name="{hip}" axis="0 0 1" range="-1.5708 1.5708"/>
        <geom type="box" size="0.018 0.007 0.004" pos="0.0174 {-0.0064 * foot} 0.0135" mass="{p['femur_g'] / 1000}" rgba="1 0.45 0.1 1"/>
        <body name="foot_{knee}" pos="{femur} 0 0" euler="0 {-math.pi / 2} 0">
          <joint name="{knee}" axis="0 {turn} 0" range="-1.5708 1.5708"/>
          <geom type="box" size="0.006 0.0114 0.0114" pos="0 {0.008 * foot} -0.0052" mass="{p['servo_g'] / 1000}" rgba="0.2 0.25 0.35 1"/>
          <geom type="box" size="0.004 0.0045 0.021" pos="-0.0004 {side} -0.021" mass="{p['foot_g'] / 1000}" rgba="1 0.45 0.1 1"/>
          <geom name="sole_{knee}" type="box" size="0.005 0.0048 0.0025" pos="-0.0014 {side} {-long + 0.0025}" mass="0" rgba="0.15 0.15 0.17 1"/>
        </body>
      </body>"""

    def xml(self) -> str:
        p, mu = self.p, self.p["foot_friction"] if self.scenario.friction is None else self.scenario.friction
        damping = p["servo_stall_nm"] / math.radians(p["servo_no_load_dps"])        # the motor's back-EMF
        servos = "".join(f'<geom type="box" size="0.0114 0.006 0.0114" pos="{0.0191 * x} {0.0254 * y} 0.0165" '
                         f'mass="{p["servo_g"] / 1000}" rgba="0.2 0.25 0.35 1"/>' for x in (1, -1) for y in (1, -1))
        return f"""<mujoco model="sesame">
  <option timestep="{self.timestep}" integrator="implicitfast" cone="elliptic" impratio="10"/>
  <compiler angle="radian" autolimits="true"/>
  {VISUAL}
  <default>
    <joint armature="{p['servo_armature_kgm2']}" damping="{damping}" frictionloss="{p['servo_friction_nm']}"/>
    <geom contype="2" conaffinity="0" friction="{mu} 0.005 0.0001"/>
  </default>
  <asset>{MATERIALS}</asset>
  <worldbody>
    <light pos="0 0 2" dir="0 0 -1" diffuse="0.9 0.9 0.9"/>
    {self.scenario.floor(p['foot_friction'], self.seed)}
    <body name="body" pos="0 0 0">
      <freejoint name="root"/>
      <site name="imu" pos="0 0 0.02"/>
      <camera name="side" pos="0 -0.45 0.10" xyaxes="1 0 0 0 0.2 1" mode="trackcom"/>
      <geom name="frame" type="box" size="0.0364 0.027 0.0115" pos="0 0 0.0115" mass="{p['frame_g'] / 1000}" rgba="0.93 0.93 0.95 1"/>
      <geom name="cover" type="box" size="0.0364 0.0187 0.019" pos="0 0 0.0422" mass="{p['cover_g'] / 1000}" rgba="0.93 0.93 0.95 1"/>
      <geom name="inside" type="box" size="0.027 0.013 0.014" pos="0 0 0.021" mass="{p['inside_g'] / 1000}" rgba="0.2 0.2 0.2 1"/>
      {servos}{"".join(self._leg(*leg) for leg in LEGS)}
    </body>
  </worldbody>
  <actuator>{"".join(f'<motor name="{j}" joint="{j}"/>' for j in JOINTS)}</actuator>
  <sensor><accelerometer name="accel" site="imu"/><gyro name="gyro" site="imu"/></sensor>
</mujoco>"""

    def place(self) -> None:
        """Lay it on its belly with the legs out, then let the firmware stand it up. That time does not count."""
        p = self.p
        weigh(self, p["total_mass_g"])
        self.qadr = np.array([self.m.joint(j).qposadr[0] for j in JOINTS])
        self.vadr = np.array([self.m.joint(j).dofadr[0] for j in JOINTS])
        self.soles = {k: self.m.geom(f"sole_{k}").id for _, k, *_ in LEGS}
        stall, full = p["servo_stall_nm"], math.radians(p["servo_full_error_deg"])
        self.no_load = math.radians(p["servo_no_load_dps"])
        self.servo = PositionServo(stall / full, stall, math.inf, deadband=math.radians(p["servo_deadband_deg"]),
                                   latency=p["latency_ms"] / 1000)      # inf: the speed limit is the joint's damping
        self.clock, self.volts, self.amps = 0.0, p["supply_v"], p["board_a"]
        self.goal, self.tau, self.on = np.zeros(8), np.zeros(8), np.zeros(8, dtype=bool)
        self.steps, self.sum_a, self.top_a = 0, 0.0, 0.0
        self.asked: str | None = None
        self.told: list[tuple[str, str]] = []
        self.fw = Sitl("olivaw-twin", "sesame-sitl", "sitl")
        for line, seconds in (("rn rs", LIE_S), ("rn st", RISE_S)):
            for k in range(round(seconds * self.control_hz)):
                self._tick(line if k == 0 else None)
                for _ in range(round(1 / (self.control_hz * self.timestep))):
                    self.actuate()
                    mujoco.mj_step(self.m, self.d)
        self.d.qpos[:2] = 0
        self.d.time = 0
        self.steps, self.sum_a, self.top_a = 0, 0.0, 0.0
        self.told.clear()

    # ---- the robot at work

    def _tick(self, line: str | None = None) -> None:
        """What the ESP32 does every 20 ms: move the goals along the table and set eight pulses."""
        message: dict[str, object] = {"t_ms": round(self.clock * 1000)}
        if line is not None:
            message["cmd"] = line
            self.told.append((line, "info"))
        answer = self.fw.ask(message)
        if answer["reply"].startswith("ERR") or '"ok":false' in answer["reply"]:
            raise RuntimeError(f"the firmware refused {line}: {answer['reply']}")
        us = answer["us"]
        on = np.array([u is not None for u in us])
        goal = np.radians([(u - CENTRE_US) / self.p["servo_us_per_deg"] if u is not None else 0.0 for u in us])
        self._apply(np.where(on, goal, self.goal), on)

    def _apply(self, goal: np.ndarray, on: np.ndarray) -> None:
        self.goal, self.on = goal, on
        self.servo.command(self.clock, goal)

    def control(self, cmd: dict[str, float]) -> None:
        """The largest of `drive` and `turn` chooses the gait, which then repeats until told otherwise. `once`
        is one `rn wf` on the console: ten cycles. A recorded command (`goal_R1`...) goes straight to the servos."""
        if "goal_R1" in cmd:
            goal = np.array([cmd[f"goal_{j}"] for j in JOINTS])
            return self._apply(goal, np.full(8, cmd.get("enable", 1.0) > 0.5))
        drive, turn = cmd.get("drive", 0.0), cmd.get("turn", 0.0)
        way = (0, int(np.sign(turn))) if abs(turn) >= abs(drive) else (int(np.sign(drive)), 0)
        want = "rn wf" if "once" in cmd else GAITS.get(way, "")
        if want == (self.asked or ""):
            return self._tick()
        self.asked = want
        if want.startswith("rn"):
            return self._tick(want)
        return self._tick(f'json {{"seq":1,"op":"command","command":"{want}"}}' if want else 'json {"seq":1,"op":"stop"}')

    def actuate(self) -> None:
        q, w = self.d.qpos[self.qadr], self.d.qvel[self.vadr]
        drive = np.where(self.on, self.servo.torque(self.clock, q, w), 0.0)
        duty = drive / self.p["servo_stall_nm"]
        self.tau = drive * self.volts / self.p["supply_v"]
        self.d.ctrl[:] = self.tau
        pull = np.abs(duty) * np.maximum(np.abs(duty) - np.sign(duty) * w / self.no_load, 0.0)
        self.amps = self.p["board_a"] + self.p["servo_stall_a"] * float(pull.sum())
        self.volts = max(self.p["supply_v"] - self.p["supply_ohm"] * self.amps, 0.0)
        self.clock += self.timestep
        self.steps, self.sum_a, self.top_a = self.steps + 1, self.sum_a + self.amps, max(self.top_a, self.amps)

    # ---- what there is to log

    def sense(self, dt: float) -> dict[str, dict[str, float]]:
        """This robot has no sensor to log."""
        return {}

    def groups(self) -> dict[str, dict[str, float]]:
        q = self.d.qpos[self.qadr]
        return {
            "cmd": {f"goal_{j}": float(g) for j, g in zip(JOINTS, self.goal, strict=True)} | {"enable": float(self.on.all())},
            "battery": {"v": self.volts, "a": self.amps},
            "joint": {f"{k}_{j}": float(v[i]) for k, v in (("q", q), ("tau", self.tau)) for i, j in enumerate(JOINTS)},
            "contact": {k: self.floor_force([g]) for k, g in self.soles.items()},
        }

    def events(self) -> list[tuple[str, str]]:
        out, self.told = self.told, []
        return out

    def extra_metrics(self) -> dict[str, float]:
        return {"current_mean_a": self.sum_a / max(self.steps, 1), "current_max_a": self.top_a}
