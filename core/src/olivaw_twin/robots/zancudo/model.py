"""Zancudo: its own MuJoCo model (model.xml, a copy) walked by its own firmware (`zancudo-sitl`).

The firmware does everything after the command: it stands up, plans the feet, limits, trips. Here
are only the twelve servos, the bus delay and the battery, with the numbers of sim.toml. A run starts
with the robot already standing: it gathers its legs and rises before t = 0.
"""

from __future__ import annotations

import math
from collections import deque

import mujoco
import numpy as np

from ...sim.actuators import Battery, PositionServo
from ...sim.mjcf import adapt, one, section, text, weigh
from ...sim.robot import Robot
from ...sim.sitl import Sitl

LEGS = ("fl", "fr", "rl", "rr")
JOINTS = tuple(f"{leg}_{j}" for leg in LEGS for j in ("abd", "hip", "knee"))        # the firmware's bus order
GAITS = ("walk", "trot")
LIMP_S, RISE_S, GAIT_S = 0.5, 4.0, 0.3      # as its own simulator does before it measures
BUCK_EFFICIENCY = 0.85                      # zancudo_sim.world


class Model(Robot):
    """Twelve STS3215 on one bus, 50 Hz."""

    name = "zancudo"
    timestep = 0.001            # the one its own simulator uses
    control_hz = 50

    # ---- the model

    def xml(self) -> str:
        p, hw = self.p, self.p.hardware
        mu = p["foot_friction"] if self.scenario.friction is None else self.scenario.friction
        side = 'pos="0 -0.75 0.06" xyaxes="1 0 0 0 0.12 1"'
        root = adapt("zancudo", "trunk", self.scenario.floor(p["foot_friction"], self.seed), side)
        default = section(root, "default")
        for key, name in (("armature", "servo_armature_kgm2"), ("frictionloss", "servo_friction_nm"),
                          ("damping", "servo_damping_nm_s")):
            one(default, "joint").set(key, str(p[name]))
        one(default, "motor").set("ctrlrange", f"{-p['servo_stall_nm']} {p['servo_stall_nm']}")
        # MuJoCo takes the larger friction of the two bodies, so the robot's must not be above the scenario's
        one(default, "geom").set("friction", f"{min(0.9, mu)} 0.01 0.001")
        for leg in LEGS:
            one(root, f".//geom[@name='{leg}_foot']").set("friction", f"{mu} 0.01 0.001")
        self.sit_m = (hw["gait"]["sit_height_mm"] + hw["leg"]["foot_radius_mm"]) / 1000
        return text(root)

    def place(self) -> None:
        """Fold the legs, then let the firmware arm and stand up. That time does not count."""
        p, hw = self.p, self.p.hardware
        weigh(self, p["total_mass_g"])
        servo = hw["servo"]
        self.servo = PositionServo(p["servo_kp_nm_rad"], p["servo_stall_nm"], p["servo_no_load_rad_s"],
                                   latency=p["latency_ms"] / 1000, limit=hw["safety"]["torque_limit_permille"] / 1000)
        self.battery = Battery(p["battery_v"], p["battery_ohm"])
        self.logic_a = hw["power"]["logic_current_a"] * hw["power"]["buck_v"] / p["battery_v"] / BUCK_EFFICIENCY
        self.idle_a, self.stall_a = servo["idle_current_a"], servo["stall_current_a"]
        self.qadr = np.array([self.m.joint(j).qposadr[0] for j in JOINTS])
        self.vadr = np.array([self.m.joint(j).dofadr[0] for j in JOINTS])
        self.feet = {leg: self.m.geom(f"{leg}_foot").id for leg in LEGS}
        j = hw["joints"]
        self.sign = np.array([j[k][leg] for leg in range(4) for k in ("abduction_sign", "hip_sign", "knee_sign")], dtype=float)
        self.ticks, self.zero = servo["ticks_per_rev"] / (2 * math.pi), float(j["zero_ticks"])
        g = hw["gait"]
        self.top = {k: g["max_speed_mm_s"][k] / 1000 for k in GAITS}
        self.top_side, self.top_yaw = g["max_lateral_mm_s"] / 1000, math.radians(g["max_yaw_deg_s"])

        self.fw = Sitl("zancudo", "zancudo-sitl")
        self.clock = 0.0                    # the firmware's own time: it started before the run did
        self.last = deque(maxlen=round(1 / (self.log_hz * self.timestep)))      # torques and amps of one log period
        self.steps, self.square, self.top_tau, self.top_a, self.sum_a = 0, np.zeros(12), 0.0, 0.0, 0.0
        self.on = False
        self.goal, self.tau = np.zeros(12), np.zeros(12)
        self.gait = round(self.scenario.command(0.0).get("gait", 0.0))
        self.cmd = {"vx": 0.0, "vy": 0.0, "yaw_rate": 0.0, "gait": float(self.gait)}
        self.answer: dict[str, object] = {}
        self.told: list[tuple[str, str]] = []

        reach = g["sit_height_mm"] + hw["leg"]["hip_dz_mm"]
        fold = math.acos(min(1.0, reach / (2 * hw["leg"]["thigh_mm"])))
        self.d.qpos[self.qadr] = np.concatenate([[0.0, -fore * fold, 2 * fore * fold] for fore in j["fore"]])
        self.d.qpos[2] = self.sit_m + 0.001
        mujoco.mj_forward(self.m, self.d)
        self._wait(LIMP_S)
        self._cycle("arm")
        if self.answer["reply"] != "ok":
            raise RuntimeError(f"the firmware did not arm: {self.answer['reply']}")
        self._run()
        self._wait(RISE_S, "v 0 0 0")
        self._cycle(GAITS[self.gait])
        self._run()
        self._wait(GAIT_S, "v 0 0 0")
        self.d.qpos[:2] = 0
        self.d.time = 0
        self.told.clear()
        self.steps, self.square, self.top_tau, self.top_a, self.sum_a = 0, np.zeros(12), 0.0, 0.0, 0.0

    def _wait(self, seconds: float, line: str | None = None) -> None:
        for _ in range(round(seconds * self.control_hz)):
            self._cycle(line)
            self._run()

    def _run(self) -> None:
        """One control period of physics, outside the run."""
        for _ in range(round(1 / (self.control_hz * self.timestep))):
            self.actuate()
            mujoco.mj_step(self.m, self.d)

    # ---- the robot at work

    def _cycle(self, line: str | None = None) -> None:
        """What the ESP32 does every 20 ms: read the twelve servos, decide, write the goals."""
        q, w = self.d.qpos[self.qadr], self.d.qvel[self.vadr]
        message: dict[str, object] = {
            "t_ms": round(self.clock * 1000),
            "pos": [round(v) for v in self.zero + self.sign * q * self.ticks],
            "speed": [round(v) for v in self.sign * w * self.ticks],
            "load": [round(v) for v in self.sign * self.servo.duty * 1000],
            "voltage_dv": round(self.battery.volts * 10), "temp_c": 30,
            "tilt_ddeg": round(math.degrees(self.tilt_angle()) * 10)}
        if line is not None:
            message["cmd"] = line
        before, self.answer = self.answer, self.fw.ask(message)
        for key, level in (("state", "info"), ("fault", "fault")):
            if self.answer[key] is not None and self.answer[key] != before.get(key):
                self.told.append((f"{key} {self.answer[key]}", level))
        self.on = bool(self.answer["torque"])
        self.goal = self.sign * (np.array(self.answer["goal"], dtype=float) - self.zero) / self.ticks
        self.servo.command(self.clock, self.goal if self.on else None)

    def control(self, cmd: dict[str, float]) -> None:
        """`drive` and `turn` are the stick, -1 to 1; `gait` is 0 for the walk, 1 for the trot. `vx`, `vy` and
        `yaw_rate` are a recorded command, as it was. The firmware changes gait only when it stands still."""
        gait = round(cmd.get("gait", 0.0))
        top = self.top[GAITS[gait]]
        vx, vy, wz = cmd.get("vx", cmd.get("drive", 0.0) * top), cmd.get("vy", 0.0), cmd.get("yaw_rate", cmd.get("turn", 0.0) * self.top_yaw)
        vx, vy, wz = (max(-lim, min(lim, v)) for v, lim in ((vx, top), (vy, self.top_side), (wz, self.top_yaw)))
        self.cmd = {"vx": vx, "vy": vy, "yaw_rate": wz, "gait": float(gait)}
        if gait != self.gait:
            self.gait = gait
            return self._cycle(GAITS[gait])
        return self._cycle(f"v {vx * 1000:.3f} {vy * 1000:.3f} {math.degrees(wz):.3f}")

    def actuate(self) -> None:
        self.tau = self.servo.torque(self.clock, self.d.qpos[self.qadr], self.d.qvel[self.vadr])
        self.d.ctrl[:] = self.tau
        self.battery.amps = self.logic_a + 12 * self.idle_a + self.stall_a * float(np.abs(self.tau).sum()) / self.p["servo_stall_nm"]
        self.clock += self.timestep
        self.last.append(np.append(self.tau, self.battery.amps))
        self.steps += 1
        self.square += self.tau ** 2
        self.sum_a += self.battery.amps
        self.top_tau, self.top_a = max(self.top_tau, float(np.abs(self.tau).max())), max(self.top_a, self.battery.amps)

    def events(self) -> list[tuple[str, str]]:
        """What its firmware prints without being asked: a change of state, a fault."""
        out, self.told = self.told, []
        return out

    def extra_metrics(self) -> dict[str, float]:
        """Torque and current at every physics step: the peaks come just after a goal arrives, between two log samples."""
        n = max(self.steps, 1)
        return {"torque_rms_nm": math.sqrt(float(self.square.max()) / n), "torque_max_nm": self.top_tau,
                "current_mean_a": self.sum_a / n, "current_max_a": self.top_a}

    def groups(self) -> dict[str, dict[str, float]]:
        """Torque and current are means over one log period."""
        q, mean = self.d.qpos[self.qadr], np.mean(self.last, axis=0)
        return {
            "cmd": self.cmd,
            "battery": {"v": self.battery.open_v - self.battery.ohm * float(mean[12]), "a": float(mean[12])},
            "joint": {f"{k}_{j}": float(v[i]) for k, v in (("q", q), ("goal", self.goal), ("tau", mean))
                      for i, j in enumerate(JOINTS)},
            "contact": {leg: self.floor_force([g]) for leg, g in self.feet.items()},
        }
