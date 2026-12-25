"""The Olivaw Rover in MuJoCo: four driven wheels that do not steer, run by the robot's own firmware.

Fifty times a second the firmware (olivaw-rover/firmware/rover-sitl) gets the encoder counts, the raw
gyro and the motor currents, and answers with the duty of both sides and with where it believes it is.
To turn, the tyres must slide sideways: that slip is the friction of the physics, not a number here.
Origin of the body: on the floor, under the centre of the four wheels.
"""

from __future__ import annotations

import math

import numpy as np

from ...sim.actuators import Battery, GearMotor, rpm
from ...sim.params import Params
from ...sim.robot import MATERIALS, VISUAL, Robot
from ...sim.sensors import Imu
from ...sim.sitl import Sitl

WHEELS = {"fl": (1, 1), "rl": (-1, 1), "fr": (1, -1), "rr": (-1, -1)}       # the firmware's order; front, left
SIDES = ("left", "right")
# rover-proto, health.rs
FAULTS = {1: "stall", 2: "overcurrent", 4: "encoder", 8: "no IMU", 16: "computer battery low", 32: "slip"}
REST_S = 2.0                # it stands still this long before the run: the firmware learns the gyro's bias
ORANGE, BLACK, WHITE, GREY = "0.95 0.45 0.10 1", "0.13 0.14 0.16 1", "0.90 0.91 0.92 1", "0.45 0.47 0.50 1"


def _f(*v: float) -> str:
    return " ".join(f"{x:.6f}" for x in v)


class Model(Robot):
    """The bare robot, without the shell."""

    name = "rover"

    def __init__(self, params: Params, *args: object, **kw: object) -> None:
        self.hw = params.hardware
        super().__init__(params, *args, **kw)       # type: ignore[arg-type]
        p, g = self.p, self.hw["imu"]
        self.motor = GearMotor(p["motor_stall_nm"], rpm(p["motor_no_load_rpm"]), p["motor_stall_a"], self.hw["motor"]["rated_voltage_v"])
        self.battery = Battery(p["battery_v"], p["battery_ohm"], p["electronics_a"])
        self.imu = Imu(self.log_hz, self.rng, gyro_noise=math.radians(g["noise_density_dps_rthz"]), gyro_bias=0.0,
                       gyro_range=math.radians(32768 / g["gyro_lsb_per_dps"]), ideal=not self.scenario.noise)
        self.bias, self.scale = (math.radians(p["gyro_bias_dps"]), p["gyro_scale"]) if self.scenario.noise else (0.0, 1.0)
        self.per_count = 2 * math.pi / (4 * self.hw["motor"]["encoder_ppr_motor"] * self.hw["motor"]["gear_ratio"])
        self.wheels = [self.d.joint(w) for w in WHEELS]
        self.amps, self.taus = [0.0] * 4, [0.0] * 4
        self.duty, self.state = [0.0, 0.0], "coast"
        self.stick = [0, 0]
        self.fw = Sitl("olivaw-rover", "rover-sitl")
        self.clock_ms, self.event = 0, None
        self.said: dict = {}
        self.news: list[tuple[str, str]] = []

    # ---- the machine

    def xml(self) -> str:
        p, dr, cad, size = self.p, self.hw["drive"], self.hw["cad"], self.hw["cad"]["size"]
        r, wheel_m = dr["wheel_diameter_mm"] / 2000, p["wheel_mass_g"] / 1000
        total, body_m = p["total_mass_g"] / 1000, p["total_mass_g"] / 1000 - 4 * wheel_m
        # the centre of the body alone: the four wheels sit symmetrically, one radius up
        com = [total * p["com_x_mm"] / 1000 / body_m, total * p["com_y_mm"] / 1000 / body_m,
               (total * p["com_z_mm"] / 1000 - 4 * wheel_m * r) / body_m]
        rotor = p["rotor_inertia_gmm2"] * 1e-9 * self.hw["motor"]["gear_ratio"] ** 2
        side_i = p["wheel_inertia_kgm2"] / 2 + wheel_m * (dr["wheel_width_mm"] / 1000) ** 2 / 12
        tyre = (dr["wheel_width_mm"] - 3.0) / 2000

        def box(name: str, half: tuple[float, float, float], at: tuple[float, float, float], rgba: str) -> str:
            """Sizes and places in millimetres."""
            return (f'<geom name="{name}" type="box" size="{_f(*(v / 1000 for v in half))}" pos="{_f(*(v / 1000 for v in at))}" '
                    f'mass="0" rgba="{rgba}" class="shape"/>')

        def across(length: list[float]) -> tuple[float, float, float]:
            return length[0] / 2, length[1] / 2, length[2] / 2

        low, up = cad["chassis_z_mm"], cad["chassis_z_mm"] + cad["plate_mm"] + cad["deck_gap_mm"]
        jetson, lidar, camera, pack = size["jetson_mm"], self.hw["lidar"]["size_mm"], self.hw["camera"]["size_mm"], size["battery_mm"]
        shapes = "".join((
            box("deck_low", (cad["chassis_size_mm"][0] / 2, cad["chassis_size_mm"][1] / 2, 2), (0, 0, low + 2), WHITE),
            box("deck_up", (cad["upper_size_mm"][0] / 2, cad["upper_size_mm"][1] / 2, 2), (0, 0, up + 2), WHITE),
            *(box(f"post_{i}", (6, 6, cad["deck_gap_mm"] / 2), (x * cad["post_xy_mm"][0], y * cad["post_xy_mm"][1], up - cad["deck_gap_mm"] / 2), GREY)
              for i, (x, y) in enumerate(WHEELS.values())),
            *(box(f"pack_{s}", across(pack), (0, y * cad["battery_y_mm"], low + 4 + pack[2] / 2), BLACK) for s, y in zip(SIDES, (1, -1), strict=True)),
            box("jetson", across(jetson), (cad["jetson_x_mm"], 0, up + 4 + cad["jetson_standoff_mm"] + jetson[2] / 2), GREY),
            box("lidar", across(lidar), (cad["lidar_x_mm"], 0, cad["lidar_platform_z_mm"] + 3 + lidar[2] / 2), BLACK),
            box("camera", (camera[1] / 2, camera[0] / 2, camera[2] / 2), (cad["astra_x_mm"], 0, 150), ORANGE),
            *(f'<geom name="motor_{n}" type="cylinder" euler="{math.pi / 2:.6f} 0 0" size="0.0125 0.030" mass="0" rgba="{GREY}" class="shape" '
              f'pos="{_f(x * dr["wheelbase_mm"] / 2000, y * (cad["motor_face_y_mm"] - 30) / 1000, r)}"/>' for n, (x, y) in WHEELS.items())))
        wheels = ""
        for n, (x, y) in WHEELS.items():
            mine = p["tyre_radius_left_mm" if y > 0 else "tyre_radius_right_mm"] / 1000
            wheels += f"""
      <body name="wheel_{n}" pos="{_f(x * dr["wheelbase_mm"] / 2000, y * dr["track_mm"] / 2000, r)}">
        <joint name="{n}" type="hinge" axis="0 1 0" armature="{rotor:.9f}" frictionloss="{p['drive_friction_nm']}"/>
        <inertial pos="0 0 0" mass="{wheel_m}" diaginertia="{side_i:.9f} {p['wheel_inertia_kgm2']} {side_i:.9f}"/>
        <geom name="tyre_{n}" type="cylinder" euler="{math.pi / 2:.6f} 0 0" size="{mine} {tyre:.5f}" rgba="{BLACK}" class="tyre"/>
        <geom name="hub_{n}" type="cylinder" euler="{math.pi / 2:.6f} 0 0" size="0.0345 {dr['wheel_width_mm'] / 2000}" rgba="{ORANGE}" class="shape" mass="0"/>
        <geom name="mark_{n}" type="box" size="0.003 {dr['wheel_width_mm'] / 2000 + 0.0005} 0.012" pos="0 0 0.02" rgba="{WHITE}" class="shape" mass="0"/>
      </body>"""
        # The tyre is soft: it sinks about 0.4 mm. Against a hard one a robot on many contacts chatters, and its
        # scrub comes out wrong. Its values count, not the floor's, only with a priority: then so does its grip.
        grip = p["floor_friction"] if self.scenario.friction is None else self.scenario.friction
        return f"""<mujoco model="rover">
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
      <camera name="side" pos="0 -0.95 0.22" xyaxes="1 0 0 0 0.14 1" mode="trackcom"/>
      <site name="imu" pos="{_f(p['imu_x_mm'] / 1000, 0, p['imu_z_mm'] / 1000)}"/>
      {shapes}{wheels}
    </body>
  </worldbody>
  <actuator>
    {"".join(f'<motor name="{n}" joint="{n}"/>' for n in WHEELS)}
  </actuator>
  <sensor>
    <accelerometer name="accel" site="imu"/>
    <gyro name="gyro" site="imu"/>
  </sensor>
</mujoco>"""

    # ---- the robot at work

    def counts(self) -> list[int]:
        """What the four encoders have counted."""
        return [math.floor(float(w.qpos[0]) / self.per_count + 1e-9) for w in self.wheels]

    def _tick(self, now_ms: int, gz: float, drive: bool = True) -> None:
        said = self.fw.ask({
            "t_ms": now_ms, "counts": self.counts(), "gyro_z": round(math.degrees(gz) * self.hw["imu"]["gyro_lsb_per_dps"]),
            "current_ma": [round(1000 * (abs(self.amps[i]) + abs(self.amps[i + 1]))) for i in (0, 2)],
            **({"drive": f"{self.stick[0]},{self.stick[1]}"} if drive else {}), **({"event": self.event} if self.event else {})})
        self.event = None
        new = said["faults"] & ~self.said.get("faults", 0)
        self.news += [(f"fault: {name}", "fault") for bit, name in FAULTS.items() if new & bit]
        self.said = said

    def control(self, cmd: dict[str, float]) -> None:
        """One turn of the firmware's control task.

        `drive` and `turn` are the stick, -1 to 1. A command with `duty_left` goes straight to the
        motors instead: that is how a recorded run is played again.
        """
        if not self.said:
            for _ in range(round(REST_S * self.control_hz)):
                self.clock_ms += 1000 // self.control_hz
                self._tick(self.clock_ms, self._gyro(self.imu.read(np.zeros(3), np.zeros(3))[5]), drive=False)
        ahead, turn = cmd.get("drive", 0.0), cmd.get("turn", 0.0)
        if "duty_left" not in cmd:
            self.stick = [round(1000 * min(1.0, max(-1.0, v))) for v in (ahead - turn, ahead + turn)]
        self._tick(self.clock_ms + 20 + round(self.t * 1000), self.reading[5])
        if "duty_left" in cmd:
            self.duty, self.state = [cmd["duty_left"], cmd["duty_right"]], "drive" if cmd.get("enable", 1.0) > 0.5 else "coast"
        else:
            self.duty, self.state = [v / 1000 for v in self.said["duty"]], self.said["actuation"]

    def _gyro(self, gz: float) -> float:
        return gz * self.scale + self.bias

    def actuate(self) -> None:
        volts, drawn = self.battery.volts, self.p["electronics_a"]
        for i, w in enumerate(self.wheels):
            duty = self.duty[i // 2]
            # the BTS7960 shorts the motor in the off part of a period, so it sees the average voltage;
            # standing still it brakes. Switched off, only friction and the cogs' inertia are left.
            tau, amps = self.motor.step(volts * duty, float(w.qvel[0])) if self.state != "coast" else (0.0, 0.0)
            self.taus[i], self.amps[i] = tau, amps
            drawn += abs(duty) * amps
        self.battery.amps = drawn
        self.d.ctrl[:] = self.taus

    def sense(self, dt: float) -> dict[str, dict[str, float]]:
        out = super().sense(dt)
        out["imu"]["gz"] = self.reading[5] = self._gyro(float(self.reading[5]))
        e = self.said.get("ekf")
        if e:
            out["est"] |= {"x": e["x_mm"] / 1000, "y": e["y_mm"] / 1000, "yaw": e["heading_e4rad"] / 1e4, "vx": e["v_mm_s"] / 1000}
        else:
            out["est"] |= {"x": 0.0, "y": 0.0, "yaw": 0.0, "vx": 0.0}
        return out

    def groups(self) -> dict[str, dict[str, float]]:
        x, y, yaw = self.said.get("encoders", (0.0, 0.0, 0.0))
        gyro = self.said["raw"]["gyro_yaw_e4rad"] / 1e4 if self.said else 0.0
        top, track = self.hw["drive"]["max_speed_mm_s"] / 1000, self.hw["drive"]["track_mm"] / 1000 * self.hw["calibration"]["track_factor"]
        left, right = (v / 1000 * top for v in self.stick)
        return {
            "cmd": {"vx": (left + right) / 2, "yaw_rate": (right - left) / track,
                    "duty_left": self.duty[0], "duty_right": self.duty[1], "enable": float(self.state != "coast")},
            "battery": {"v": self.battery.volts, "a": self.battery.amps},
            "wheel": {f"{k}_{n}": float(v[0]) for n, w in zip(WHEELS, self.wheels, strict=True) for k, v in (("angle", w.qpos), ("w", w.qvel))},
            "motor": {f"{k}_{n}": v[i] for i, n in enumerate(WHEELS) for k, v in (("a", self.amps), ("tau", self.taus))},
            "odom": {"x": x, "y": y, "yaw": yaw, "yaw_gyro": gyro},
        }

    def events(self) -> list[tuple[str, str]]:
        news, self.news = self.news, []
        return news

    # ---- checks

    def centre_of_mass(self) -> np.ndarray:
        """Of the whole robot, in its own frame, m."""
        at = self.d.subtree_com[self.body] - self.d.xpos[self.body]
        return self.d.xmat[self.body].reshape(3, 3).T @ at
