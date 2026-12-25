"""Lazaro: its own MuJoCo model (model.xml, a copy), its own firmware and its own policies (`lazaro-sitl`).

The firmware reads the IMU's counts, notices that it has fallen, runs the policy and gives the joint
angles, as on the robot. Here are only the two servos, the chip and the USB port. A run starts with
the robot awake and standing.
"""

from __future__ import annotations

import math
from typing import Any

import mujoco
import numpy as np

from ...sim.actuators import PositionServo
from ...sim.mjcf import adapt, one, section, text, weigh
from ...sim.robot import Robot
from ...sim.sitl import Sitl
from .parts import Chip, Port

CDEG = math.pi / 18000
JOINTS = ("j1", "j2")
SKILLS = ("getup", "getup_gentle", "lie_down", "wave")          # by number, lazaro/policies/manifest.toml
LEVELS = {"fault": "fault", "getup_failed": "warn", "fell": "warn"}
DROP_M, SETTLE_S, STILL_TICKS, AWAKE_S = 0.002, 0.5, 110, 1.0    # its own simulator's start (lazaro_sim.sitl)


class Model(Robot):
    """Two MG90S, 50 Hz."""

    name = "lazaro"
    timestep = 0.002            # the one its policies were trained with
    control_hz = 50

    # ---- the model

    def xml(self) -> str:
        p = self.p
        mu = p["floor_friction"] if self.scenario.friction is None else self.scenario.friction
        side = 'pos="0 -0.42 0.06" xyaxes="1 0 0 0 0.1 1"'
        root = adapt("lazaro", "base", self.scenario.floor(p["floor_friction"], self.seed), side)
        default = section(root, "default")
        one(default, "geom").set("friction", f"{mu} 0.005 0.0001")
        # the motor's back-EMF, solved together with the motion: these joints are light and stiff
        one(default, "joint").set("damping", str(p["servo_stall_nm"] / math.radians(p["servo_no_load_dps"])))
        one(default, "joint").set("frictionloss", str(p["servo_friction_nm"]))
        return text(root)

    def place(self) -> None:
        """Set up the parts, then start the robot."""
        p, hw = self.p, self.p.hardware
        weigh(self, p["total_mass_g"])
        self.qadr = np.array([self.m.joint(j).qposadr[0] for j in JOINTS])
        self.vadr = np.array([self.m.joint(j).dofadr[0] for j in JOINTS])
        stall, full = p["servo_stall_nm"], math.radians(p["servo_full_error_deg"])
        self.no_load = math.radians(p["servo_no_load_dps"]) * np.ones(2)
        self.servo = PositionServo(stall / full, stall, math.inf, deadband=math.radians(p["servo_deadband_deg"]),
                                   latency=p["latency_ms"] / 1000)      # inf: the speed limit is the joint's damping
        self.chip = Chip(hw["imu"], self.rng, noise=float(self.scenario.noise))
        power = hw["power"]
        self.port = Port(power["vbus_v"], p["supply_ohm"], power["mcu_current_a"], p["port_limit_a"], power["brownout_hold_ms"] / 1000)
        self.cable = np.zeros(3)            # N, the USB lead pulling at the base
        self.boot()

    def boot(self) -> None:
        """Stand the robot up, let its firmware settle the gyro and wake. That time does not count."""
        mujoco.mj_resetData(self.m, self.d)
        self.d.qpos[2] = DROP_M
        self.clock, self.ms, self.ratio = 0.0, 0, 1.0
        self.unread = False                 # a physics step the chip has not seen yet
        self.limp, self.goal, self.tau = False, np.zeros(2), np.zeros(2)
        self.asked: dict[str, float] = {}
        self.told: list[tuple[str, str]] = []
        self.state: dict[str, Any] = {}
        self.servo.command(-1.0, self.goal)
        self._run(SETTLE_S)
        self.port.top_a, self.port.over_s, self.port.gave_up = 0.0, 0.0, False
        self.fw = Sitl("lazaro", "lazaro-sitl")
        self.fw.receive()                   # hello
        for _ in range(STILL_TICKS):        # it measures the gyro's bias, lying still
            self._tick()
        self.fw.send({"t": "cmd", "seq": 0, "op": "wake"})
        for _ in range(round(AWAKE_S * self.control_hz)):
            self._tick()
            self._run(1 / self.control_hz)
        if self.state["mode"] != "idle":
            raise RuntimeError(f"the firmware did not wake up: {self.state}")
        self.told.clear()
        self.d.time = 0
        self.d.qpos[:2] = 0

    def _run(self, seconds: float) -> None:
        """Physics outside the run."""
        for _ in range(round(seconds / self.timestep)):
            self.d.xfrc_applied[self.body, :3] = self.cable
            self.actuate()
            mujoco.mj_step(self.m, self.d)
        self._sample()

    # ---- the robot at work

    def _tick(self) -> None:
        """What the ESP32 does every 20 ms: read the chip, decide, set the pulses."""
        self._sample()
        self.ms += round(1000 / self.control_hz)
        raw = self.chip.raw.tolist()
        self.fw.send({"t": "sim", "ms": self.ms, "acc": raw[:3], "gyr": raw[3:]})
        servo = self.fw.receive()
        self.fw.send({"t": "ping"})         # its answer marks the end of the lines of this tick
        while (line := self.fw.receive())["t"] != "pong":
            if line["t"] == "state":
                self.state = line
            elif line["t"] == "event":
                self.told.append((f"{line['kind']} {line['a']}", LEVELS.get(line["kind"], "info")))
        self._apply(np.array(servo["tgt"]) * CDEG, servo["p"] != [None, None])

    def _apply(self, goal: np.ndarray, on: bool) -> None:
        self.limp = not on
        if on:
            self.goal = goal
            self.servo.command(self.clock, goal)

    def _ask(self, cmd: dict[str, float]) -> None:
        """Send to the firmware what is new in the scenario's command."""
        if cmd == self.asked:
            return
        old, self.asked = self.asked, dict(cmd)
        if "auto" in cmd and cmd["auto"] != old.get("auto"):
            self.fw.send({"t": "cmd", "seq": 0, "op": "auto", "on": bool(cmd["auto"])})
        if "skill" in cmd:
            self.fw.send({"t": "cmd", "seq": 0, "op": "skill", "skill": SKILLS[round(cmd["skill"])],
                          "a": round(cmd.get("a", 0.0)), "b": round(cmd.get("b", 0.0))})
        if "pose_j1" in cmd or "pose_j2" in cmd:
            self.fw.send({"t": "cmd", "seq": 0, "op": "pose", "a": round(cmd.get("pose_j1", 0.0) * 100),
                          "b": round(cmd.get("pose_j2", 0.0) * 100)})

    def control(self, cmd: dict[str, float]) -> None:
        """A scenario's command goes through the firmware. A recorded one (`goal_j1`, `goal_j2`, `enable`) is what
        the firmware decided that day, so it goes straight to the servos."""
        if "goal_j1" in cmd:
            self._sample()
            return self._apply(np.array([cmd["goal_j1"], cmd["goal_j2"]]), cmd.get("enable", 1.0) > 0.5)
        self._ask(cmd)
        return self._tick()

    def actuate(self) -> None:
        self._sample()
        drive = self.servo.torque(self.clock, self.d.qpos[self.qadr], self.d.qvel[self.vadr])
        if self.limp:
            self.servo.duty, drive = np.zeros(2), np.zeros(2)
        self.tau = drive * self.ratio
        self.d.ctrl[:] = self.tau
        duty = self.servo.duty
        back = np.sign(duty) * self.d.qvel[self.vadr] / self.no_load
        servo = self.p.hardware["servo"]
        amps = servo["stall_current_a"] * float(np.sum(np.abs(duty) * np.maximum(np.abs(duty) - back, 0.0)))
        self.port.step(amps + 2 * servo["idle_current_a"], self.timestep)
        self.ratio = self.port.v / self.port.volts
        self.clock += self.timestep
        self.unread = True

    def push(self) -> None:
        super().push()
        self.d.xfrc_applied[self.body, :3] += self.cable

    def _sample(self) -> None:
        """Show the chip the physics step that has just ended."""
        if self.unread:
            self.chip.step(self.d.sensor("accel").data, self.d.sensor("gyro").data, self.timestep)
            self.unread = False

    # ---- what it says

    def sense(self, dt: float) -> dict[str, dict[str, float]]:
        """The chip as the firmware reads it, and the tilt the firmware works out, which it sends every 60 ms."""
        self._sample()
        self.reading = self.chip.si()
        self.tilt.pitch = self.state["pitch_cdeg"] * CDEG
        return {"imu": dict(zip(("ax", "ay", "az", "gx", "gy", "gz"), self.reading.tolist(), strict=True)),
                "est": {"pitch": self.tilt.pitch}}

    def groups(self) -> dict[str, dict[str, float]]:
        q, w = self.d.qpos[self.qadr], self.d.qvel[self.vadr]
        return {
            "cmd": {"goal_j1": float(self.goal[0]), "goal_j2": float(self.goal[1]), "enable": float(not self.limp)},
            "battery": {"v": self.port.v, "a": self.port.amps},
            "joint": {f"{k}_{j}": float(v[i]) for k, v in (("q", q), ("w", w), ("tau", self.tau)) for i, j in enumerate(JOINTS)},
        }

    def events(self) -> list[tuple[str, str]]:
        out, self.told = self.told, []
        return out

    def extra_metrics(self) -> dict[str, float]:
        return {"current_max_a": self.port.top_a, "supply_gave_up": float(self.port.gave_up),
                "falls": float(self.state["falls"]), "getups": float(self.state["getups"]), "getup_ms": float(self.state["last_ms"])}

    def fallen(self) -> bool:
        """Falling is what this robot is for: it never ends the run."""
        return False
