"""A quadcopter in MuJoCo: a free body, four thrusts with their drag torque, motors that lag, a pack that sags.

The equations are the ones of docs/derivations/01 in both drone repos, with three things their `plant.py`
leaves out: thrust follows the voltage at the motor, the pack empties, and the floor is a real floor.
The flight controller is the firmware itself, at its own 500 Hz, fed with raw IMU counts and radio frames.

Two levels of command. `control` takes either

  * the sticks, `throttle` (or `height`, for a simulated pilot), `roll`, `pitch`, `yaw_rate`: the firmware
    closes the loop. If a recorded run has them, a replay uses them, and its `duty_*` are ignored;
  * the duties, `duty_m1` to `duty_m4`, when there are no sticks: they go straight to the motors.

A drone is unstable without its controller, so a replay by duties is only worth its first tenths of a second in
free flight. Use it on the tether, for a motor test, or for how it climbs.
"""

from __future__ import annotations

import math
from abc import abstractmethod
from dataclasses import dataclass, fields
from typing import Any, ClassVar

import mujoco
import numpy as np

from .actuators import Battery
from .flight import Autopilot, Flight, Pilot
from .params import Params
from .robot import MATERIALS, VISUAL, Robot
from .scenario import Scenario
from .sensors import Imu

G = 9.80665                             # the g of the repos' params.py, so that both models weigh the same
MOTORS = ("m1", "m2", "m3", "m4")
STICKS = ("throttle", "height", "drive", "turn", "roll", "pitch", "yaw_rate")
STICK_HZ = 50                           # how often a ground station sends the sticks
PACK_HZ = 10                            # how often the firmware reads its pack
WHITE, ORANGE, RED, DARK = "0.93 0.94 0.95 1", "0.95 0.45 0.10 1", "0.80 0.12 0.10 1", "0.13 0.14 0.16 1"


@dataclass
class Rotors:
    """Four brushed motors with their propellers.

    A PWM duty d at a voltage V is, for the motor, d V. The thrust stand's curve is measured at one voltage, so
    the curve is entered with x = d V / that voltage: thrust = most (a x + (1 - a) x^2). The current of a motor
    goes with its torque and so with its thrust; the pack gives it only while the transistor is on.
    """

    most_n: np.ndarray                  # thrust of each motor at full duty and `at_v`
    linear: float                       # a
    at_v: float
    lag_s: float
    a_per_n: float                      # motor current per newton
    thrust: np.ndarray                  # now

    def settled(self, duty: np.ndarray, volts: float) -> np.ndarray:
        """Thrust once the propellers have reached their speed."""
        x = duty * (volts / self.at_v)
        return self.most_n * (self.linear * x + (1.0 - self.linear) * x * x)

    def duty_for(self, thrust: np.ndarray | float, volts: float) -> np.ndarray:
        """The duty that gives a thrust. More than 1: it cannot."""
        a, b = self.linear, 1.0 - self.linear
        x = (np.sqrt(a * a + 4.0 * b * np.asarray(thrust) / self.most_n) - a) / (2.0 * b)
        return x * self.at_v / volts

    def step(self, duty: np.ndarray, volts: float, dt: float) -> np.ndarray:
        self.thrust = self.thrust + (self.settled(duty, volts) - self.thrust) * -math.expm1(-dt / self.lag_s)
        return self.thrust

    def amps(self, duty: np.ndarray) -> float:
        """What the four take from the pack."""
        return float(duty @ self.thrust) * self.a_per_n


@dataclass
class Pack(Battery):
    """A cell that empties. Its open voltage falls along five points of charge."""

    coulombs: float = math.inf
    charge: float = 1.0
    curve: tuple[tuple[float, ...], tuple[float, ...]] = ((0.0, 1.0), (3.7, 3.7))

    def step(self, amps: float, dt: float) -> None:
        self.amps = amps
        self.charge = max(0.0, self.charge - amps * dt / self.coulombs)
        self.open_v = float(np.interp(self.charge, *self.curve))


class Multirotor(Robot):
    """What the two drones share. A subclass says which firmware it runs, what it looks like and where its feet are."""

    control_hz = 500
    repo: ClassVar[str]
    crate: ClassVar[str]
    magic: ClassVar[int]

    def __init__(self, params: Params, scenario: Scenario, seed: int = 0) -> None:
        hw = params.hardware
        same = {f.name: getattr(scenario, f.name) for f in fields(Scenario)}
        self.flight = scenario if isinstance(scenario, Flight) else Flight(**same)
        self.half = hw["frame"]["motor_square_mm"] / 2000
        self.spin = np.array([m["spin"] for m in hw["motor"]], dtype=float)
        self.at = np.array([m["sign_xy"] for m in hw["motor"]], dtype=float) * self.half
        self.c = hw["motors"]["torque_to_thrust_m"] * params["drag_torque_scale"]
        self.rotors = rotors(params)
        self.pack = pack(params, self.flight.charge)
        self.duty = np.zeros(4)                 # what the motors get now
        self.next_duty = np.zeros(4)            # decided in this tick, on the pins in the next: the repos' sitl.py
        self.sticks = {"throttle": 0.0, "roll": 0.0, "pitch": 0.0, "yaw_rate": 0.0}
        self.landings: list[float] = []         # speed of every touchdown, m/s
        self._high, self._vz, self._ticks, self._seen_v = False, 0.0, 0, 0.0
        self._gyro, self._accel = np.zeros(3), np.array([0.0, 0.0, G])
        self.answer = "ok"                      # what the firmware said to `arm`
        super().__init__(params, scenario, seed)
        sensor = hw["imu"]
        self.to_chip = np.array(sensor["mount_rotation"], dtype=float).T        # the firmware turns it back
        band = math.sqrt(self.control_hz / 2)
        self.imu = Imu(self.control_hz, self.rng, ideal=not scenario.noise,
                       accel_noise=sensor["accel_noise_g_rms"] * G / band,
                       gyro_noise=math.radians(sensor["gyro_noise_dps_rms"]) / band,
                       accel_bias=params["accel_bias_g"] * G, gyro_bias=math.radians(sensor["gyro_bias_dps"]) / 2,
                       accel_range=sensor["accel_range_g"] * G, gyro_range=math.radians(sensor["gyro_range_dps"]))
        self._lsb = np.array([self.imu.accel_range] * 3 + [self.imu.gyro_range] * 3) / 32768
        self._filter = -math.expm1(-self.timestep / (sensor["dlpf_delay_ms"] / 1000))
        aero = hw["aero"]
        self.m.dof_damping[:3] = aero["linear_drag_n_per_m_s"] * params["drag_scale"]
        self.m.dof_damping[3:6] = aero["angular_drag_nm_per_rad_s"] * params["drag_scale"]
        self.pilot = Pilot(params["total_mass_g"] / 1000 * G / (4 * hw["motors"]["max_thrust_n"]))
        self.fc = Autopilot(self.repo, self.crate, self.magic)
        self._boot(hw["safety"]["gyro_calibration_ms"] / 1000 + 0.3)

    # ---- the body

    @abstractmethod
    def looks(self) -> str:
        """The shapes, without mass. Those that may touch the floor are of class `skin`."""

    @property
    @abstractmethod
    def foot(self) -> float:
        """From the body origin (the top face of the board) down to the floor, m."""

    @property
    def weight(self) -> float:
        """N, with the payload."""
        return float(self.m.body_mass[self.body]) * G

    def xml(self) -> str:
        p = self.p
        rig = self.p.hardware["rig"]
        ixx, iyy = p["ixx_kg_m2"], p["iyy_kg_m2"]
        izz = min(p["izz_kg_m2"], ixx + iyy)    # no body has more than that; a random draw of the three can ask for it
        high = rig["axis_height_mm"] / 1000 if self.flight.tether else self.foot
        feet = "".join(f'<geom name="foot_{m}" type="capsule" fromto="{x} {y} -0.002 {x} {y} {-self.foot + 0.002}" '
                       f'size="0.002" rgba="{WHITE}" class="skin"/><site name="{m}" pos="{x} {y} 0"/>'
                       for m, (x, y) in zip(MOTORS, self.at, strict=True))
        cradle = weld = ""              # it goes after the drone, whose free joint must be the first one
        if self.flight.tether:          # the repo's one-axis rig: a hinge along x, bearing drag, a little pendulum, two pegs
            stop = math.radians(rig["stop_angle_deg"])
            cradle = (f'<body name="cradle" pos="0 0 {high}"><joint name="rig" type="hinge" axis="1 0 0" range="{-stop} {stop}" '
                      f'limited="true" frictionloss="{rig["pivot_friction_nm"]}" stiffness="{rig["pendulum_nm_per_rad"]}"/>'
                      f'<inertial pos="0 0 0" mass="0.0355" diaginertia="{" ".join([str(rig["cradle_ixx_kg_m2"])] * 3)}"/>'
                      f'<geom type="capsule" fromto="{-rig["upright_x_mm"] / 1000} 0 0 {rig["upright_x_mm"] / 1000} 0 0" '
                      f'size="0.003" rgba="{DARK}" class="shape"/></body>')
            weld = '<equality><weld body1="cradle" body2="body" solref="0.002 1" solimp="0.99 0.999 0.0001"/></equality>'
        return f"""<mujoco model="{self.name}">
  <compiler angle="radian" autolimits="true"/>
  {VISUAL}
  <option timestep="{self.timestep}" gravity="0 0 {-G}" integrator="implicitfast" cone="elliptic"/>
  <default>
    <default class="shape"><geom contype="0" conaffinity="0" group="1" mass="0"/></default>
    <default class="skin"><geom contype="2" conaffinity="0" group="1" mass="0"
      friction="{p['foot_friction']} 0.005 0.0001" solref="0.006 1"/></default>
  </default>
  <asset>{MATERIALS}</asset>
  <worldbody>
    <light pos="0 -1 3" dir="0 0.3 -1" diffuse="0.8 0.8 0.8" castshadow="true"/>
    {self.scenario.floor(p["foot_friction"], self.seed)}
    <body name="body" pos="0 0 {high:.6f}" simple="false">
      <freejoint name="root"/>
      <inertial pos="{p['com_x_mm'] / 1000} {p['com_y_mm'] / 1000} {p['com_z_mm'] / 1000}"
        mass="{p['total_mass_g'] / 1000}" diaginertia="{ixx} {iyy} {izz}"/>
      <camera name="side" pos="0 -0.55 0.12" xyaxes="1 0 0 0 0.2 1" mode="trackcom"/>
      <site name="imu" pos="0 0 0"/>
      {feet}{self.looks()}
    </body>
    {cradle}
  </worldbody>
  {weld}
  <actuator>
    {"".join(f'<motor name="{m}" site="{m}" gear="0 0 1 0 0 {-s * self.c:.6f}"/>' for m, s in zip(MOTORS, self.spin, strict=True))}
  </actuator>
  <sensor>
    <accelerometer name="accel" site="imu"/>
    <gyro name="gyro" site="imu"/>
  </sensor>
</mujoco>"""

    # ---- power-on: still on the floor while the firmware learns the gyro's bias, then `arm`

    def _boot(self, seconds: float) -> None:
        fly = self.flight
        for i in range(round(seconds * self.control_hz)):
            if i % (self.control_hz // STICK_HZ) == 0:
                self.fc.setpoint(0.0, 0.0, 0.0, 0.0)
            self._firmware()
            for _ in range(round(1 / (self.control_hz * self.timestep))):
                self.actuate()
                mujoco.mj_step(self.m, self.d)
        if fly.cap is not None:
            self.fc.cap(fly.cap)
        self.answer = self.fc.arm()
        self.d.time = 0.0
        mujoco.mj_forward(self.m, self.d)

    # ---- the robot at work

    @property
    def volts(self) -> float:
        """At the motors and at the firmware's divider."""
        return self.pack.volts if self.flight.volts is None else self.flight.volts

    def control(self, cmd: dict[str, float]) -> None:
        """One tick of the firmware, with the sticks or with recorded duties (see the top of this file)."""
        sticks = {k: v for k, v in cmd.items() if k in STICKS}
        fly = self.flight
        talking = fly.silent_from is None or self.t < fly.silent_from
        if self._ticks % (self.control_hz // STICK_HZ) == 0 and talking:
            self.sticks = self.fc.setpoint(*self._stick(sticks))
        self._ticks += 1
        self._firmware()
        if not sticks and "duty_m1" in cmd:
            self.duty = self.next_duty = np.array([cmd[f"duty_{m}"] for m in MOTORS])

    def _stick(self, cmd: dict[str, float]) -> tuple[float, float, float, float]:
        """`drive` and `turn` are fractions of full stick, as for every robot; the height is then held at 1 m."""
        limit = self.p.hardware["control"]
        roll, pitch, yaw = cmd.get("roll", 0.0), cmd.get("pitch", 0.0), cmd.get("yaw_rate", 0.0)
        pitch += cmd.get("drive", 0.0) * math.radians(limit["max_angle_deg"])
        yaw += cmd.get("turn", 0.0) * math.radians(limit["max_yaw_rate_dps"])
        throttle = cmd.get("throttle")
        if throttle is None and cmd:
            z, vz = float(self.d.qpos[2]) - self.foot, float(self.d.qvel[2])
            throttle = self.pilot.throttle(cmd.get("height", 1.0), z, vz, 1 / STICK_HZ)
        return throttle or 0.0, roll, pitch, yaw

    def _firmware(self) -> None:
        """Raw counts in the chip's axes in, duties out. A duty reaches the motors one tick after it was decided."""
        self.reading = self.imu.read(self._accel, self._gyro)
        body = self.reading / self._lsb
        accel, gyro = (np.clip(np.round(self.to_chip @ v), -32768, 32767).astype(int).tolist() for v in (body[:3], body[3:]))
        if self.fc.ms % (1000 // PACK_HZ) == 0:
            self._seen_v = self.volts
        self.duty = self.next_duty
        self.next_duty = self.fc.tick(1000 // self.control_hz, accel, gyro, self._seen_v)
        self.tilt.roll, self.tilt.pitch = self.fc.rpy[0], self.fc.rpy[1]

    def actuate(self) -> None:
        t, dt, d = self.t, self.timestep, self.d
        thrust = self.rotors.step(self.duty, self.volts, dt)
        d.ctrl[:] = thrust * self.flight.health(t) if self.flight.faults else thrust
        self.pack.step(self.rotors.amps(self.duty) + self.p["electronics_a"], dt)
        if self.flight.knocks:
            d.qfrc_applied[3:6] = self.flight.knock(t)
        # the chip's own low-pass filter
        self._accel += self._filter * (d.sensor("accel").data - self._accel)
        self._gyro += self._filter * (d.sensor("gyro").data - self._gyro)
        self._touchdown()

    def _touchdown(self) -> None:
        vz = float(self.d.qvel[2])
        if self.d.ncon:
            if self._high:
                self.landings.append(-min(vz, self._vz))
            self._high = False
        elif float(self.d.qpos[2]) > self.foot + 0.05:
            self._high = True
        self._vz = vz

    def fallen(self) -> bool:
        """Upside down, or it hit the floor hard after it had taken off."""
        if self.flight.tether:
            return False
        return self.tilt_angle() > math.pi / 2 or any(v > self.p["hard_landing_m_s"] for v in self.landings)

    # ---- the log

    def sense(self, dt: float) -> dict[str, dict[str, float]]:
        """The IMU in body axes as the chip gives it, and the attitude the firmware believes."""
        return {"imu": dict(zip(("ax", "ay", "az", "gx", "gy", "gz"), self.reading.tolist(), strict=True)),
                "est": dict(zip(("roll", "pitch", "yaw"), self.fc.rpy, strict=True))}

    def groups(self) -> dict[str, dict[str, float]]:
        return {
            "cmd": self.sticks | {f"duty_{m}": float(v) for m, v in zip(MOTORS, self.duty, strict=True)},
            "battery": {"v": self.volts, "a": self.pack.amps},
            "motor": {f"f_{m}": float(v) for m, v in zip(MOTORS, self.d.ctrl, strict=True)},
            "fc": {"state": self.fc.state, "reason": self.fc.reason, "flags": self.fc.flags},
        }


# ---- the parts on their own, so that a table or a test can use them without flying


def rotors(p: Params) -> Rotors:
    """The four motors as the files describe them."""
    mo = p.hardware["motors"]
    most = mo["max_thrust_n"] * p["thrust_scale"] * np.array([p[f"motor_{m}"] for m in MOTORS])
    return Rotors(most, mo["thrust_linear_fraction"], p["thrust_at_v"], mo["time_constant_s"] * p["motor_lag_scale"],
                  p["motor_a_per_n"], np.zeros(4))


def pack(p: Params, charge: float = 1.0) -> Pack:
    """The battery as the files describe it."""
    b = p.hardware["battery"]
    curve = ((0.0, 0.2, 0.5, 0.8, 1.0), (p["cell_empty_v"], p["cell_20_v"], p["cell_50_v"], p["cell_80_v"], b["full_v"]))
    return Pack(float(np.interp(charge, *curve)), p["pack_ohm"], coulombs=3.6 * b["capacity_mah"], charge=charge, curve=curve)


def endurance(p: Params, until_v: float, dt: float = 1.0) -> dict[str, Any]:
    """A level hover from a full pack, without the dynamics: seconds until the pack reads `until_v` under load.
    A pack that cannot do it at all is a ValueError."""
    r, b = rotors(p), pack(p)
    r.thrust = np.full(4, p["total_mass_g"] / 1000 * G / 4)

    def asked() -> float:
        """The largest duty of the four, once current and sag have settled on each other."""
        duty = np.zeros(4)
        for _ in range(20):
            if b.volts <= until_v:
                return math.inf
            duty = r.duty_for(r.thrust, b.volts)
            b.amps = r.amps(duty) + p["electronics_a"]
        return float(duty.max())

    rows = []
    while b.charge > 0 and (most := asked()) <= 1.0:
        rows.append((len(rows) * dt, b.volts, most, b.amps, b.charge))
        b.step(b.amps, dt)
    if not rows:
        raise ValueError(f"a fresh pack is already under {until_v} V, or asks for more than full duty, at a hover")
    t, volts, duty, amps, charge = (np.array(c) for c in zip(*rows, strict=True))
    return {"seconds": float(t[-1]), "t": t, "volts": volts, "duty": duty, "amps": amps, "charge_left": float(charge[-1])}
