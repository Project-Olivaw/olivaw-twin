"""POTRO in MuJoCo: the real mechanism, link by link, with the loops closed by constraints.

Each leg is a crank pin, three bars and two triangles. Two bars hang from the crank pin, one bar and
the upper triangle from the fixed post; three point constraints close the loops. Nothing tells a
foot where to go: it goes where the crank and the floor push it.

Crank angle 0 is the pose of the CAD. A positive crank angle walks forward. Both axles are tied by
the two chains, so the robot has one degree of freedom of its own and no steering.
"""

from __future__ import annotations

import math

import mujoco
import numpy as np

from ...sim.actuators import Battery, GearMotor, Ramp, rpm
from ...sim.params import Params
from ...sim.robot import MATERIALS, VISUAL, Robot
from .linkage import Point, solve

LEGS = {"fl": (1, 1), "fr": (1, -1), "rl": (-1, 1), "rr": (-1, -1)}      # front/rear, left/right
MOTOR_AT_V = 6.0            # the voltage the motor's numbers are given at
SOLE_M = 0.009              # CAD: the sole is an arc of this radius about the foot pivot G
PAD_WIDTH_M = 0.032
SLEW_PER_TICK, TICK_HZ = 0.060, 50      # olivaw-fw: 60 per mille each 20 ms
ORANGE, BLACK, WHITE = "0.95 0.45 0.10 1", "0.13 0.14 0.16 1", "0.90 0.91 0.92 1"


def _f(*v: float) -> str:
    return " ".join(f"{x:.6f}" for x in v)


def _angle(a: Point, b: Point) -> float:
    return math.atan2(b[1] - a[1], b[0] - a[0])


class Model(Robot):
    """The coupled version (V1): two TT motors, four cranks, one duty."""

    name = "potro"
    control_hz = TICK_HZ

    def __init__(self, params: Params, *args: object, **kw: object) -> None:
        hw = params.hardware
        self.axle_x = hw["chassis"]["axle_spacing_mm"] / 2000
        lay = hw["layers"]
        wall = hw["chassis"]["inner_width_mm"] / 2 + hw["chassis"]["wall_mm"]
        x_layer = wall + lay["wall_to_crank_gap_mm"] + lay["crank_arm_thickness_mm"] + lay["layer_gap_mm"]
        step = lay["layer_thickness_mm"] + lay["layer_gap_mm"]
        # the middle of each layer, from the robot's centre line
        self.y = {n: (x_layer + i * step + lay["layer_thickness_mm"] / 2) / 1000 for i, n in enumerate("XYZ")}
        self.y["pad"] = (x_layer + 2 * step + lay["layer_thickness_mm"]) / 1000 - PAD_WIDTH_M / 2 + 0.0005
        self.y["wall"] = wall / 1000
        self.ground = 0.0
        super().__init__(params, *args, **kw)       # type: ignore[arg-type]
        v = hw["electronics"]["max_duty_permille"] / 1000
        self.ramp = Ramp(SLEW_PER_TICK, v)
        self.motor = GearMotor(self.p["motor_stall_nm"], rpm(self.p["motor_no_load_rpm"]), self.p["motor_stall_a"],
                               MOTOR_AT_V, self.p["drive_efficiency"])
        self.battery = Battery(self.p["battery_v"], self.p["battery_ohm"])
        self.duty = 0.0
        self.amps = (0.0, 0.0)
        self.taus = (0.0, 0.0)
        self.feet = {leg: self.m.geom(f"{leg}_pad").id for leg in LEGS}
        self.axle_dofs = [int(self.m.joint(f"axle_{s}").dofadr[0]) for s in ("front", "rear")]

    # ---- the mechanism

    def joints(self, leg: str, crank: float, rear_phase: float | None = None) -> dict[str, Point]:
        """World-side (x, z) of a leg's joints, robot frame, for a front-left crank angle."""
        fore, side = LEGS[leg]
        own = crank + (0.0 if side > 0 else math.pi)            # left and right cranks are opposed
        if fore < 0:
            own += math.radians(self.p["rear_phase_deg"] if rear_phase is None else rear_phase)     # teeth the chains were moved
        p = solve(self.p.hardware["linkage"], own if fore > 0 else math.pi - own)
        return {n: (fore * (self.axle_x - q[0]), q[1]) for n, q in p.items()}

    def _bar(self, name: str, a: Point, b: Point, y: float, grams: float, rgba: str, r: float = 0.004) -> str:
        """A bar as a body at `a` with its hinge there; the caller closes the tag."""
        return (f'<joint name="{name}" type="hinge" axis="0 1 0" class="pivot"/>'
                f'<geom type="capsule" fromto="{_f(0, y, 0, b[0] - a[0], y, b[1] - a[1])}" size="{r}" '
                f'mass="{grams / 1000:.6f}" rgba="{rgba}" class="shape"/>'
                f'<site name="{name}_end" pos="{_f(b[0] - a[0], y, b[1] - a[1])}"/>')

    def _leg(self, leg: str) -> tuple[str, str, str]:
        """(bodies on the axle, bodies on the chassis, loop closures)."""
        side = LEGS[leg][1]
        j = self.joints(leg, 0.0)
        y = {k: side * v for k, v in self.y.items()}
        axle = (self.axle_x * LEGS[leg][0], 0.0)
        rel = lambda p, o: (p[0] - o[0], p[1] - o[1])       # noqa: E731
        ax, az = rel(j["A"], axle)
        p = self.p

        def tri(corners: str, origin: str, layer: str, grams: float) -> str:
            pts = [rel(j[c], j[origin]) for c in corners]
            return "".join(
                f'<geom type="capsule" fromto="{_f(q0[0], y[layer], q0[1], q1[0], y[layer], q1[1])}" size="0.004" '
                f'mass="{grams / 3000:.6f}" rgba="{ORANGE}" class="shape"/>'
                for q0, q1 in ((pts[0], pts[1]), (pts[1], pts[2]), (pts[2], pts[0])))

        crank_mid = side * (self.y["wall"] + 0.0035)
        on_axle = f"""
        <geom type="capsule" fromto="{_f(0, crank_mid, 0, ax, crank_mid, az)}" size="0.005" mass="{p['crank_g'] / 1000:.6f}" rgba="{BLACK}" class="shape"/>
        <body name="{leg}_k" pos="{_f(ax, 0, az)}">{self._bar(f"{leg}_k", j["A"], j["E"], y["X"], p["bar_k_g"], ORANGE)}</body>
        <body name="{leg}_j" pos="{_f(ax, 0, az)}">{self._bar(f"{leg}_j", j["A"], j["C"], y["Y"], p["bar_j_g"], ORANGE)}</body>"""
        cx, cz = rel(j["C"], j["B"])
        ex, ez = rel(j["E"], j["B"])
        dx, dz = rel(j["D"], j["B"])
        fx, fz = rel(j["F"], j["E"])
        gx, gz = rel(j["G"], j["E"])
        on_chassis = f"""
      <geom type="cylinder" fromto="{_f(j['B'][0], y['wall'], j['B'][1], j['B'][0], y['Z'], j['B'][1])}" size="0.004" mass="0" rgba="{BLACK}" class="shape"/>
      <body name="{leg}_upper" pos="{_f(j['B'][0], 0, j['B'][1])}">
        <joint name="{leg}_upper" type="hinge" axis="0 1 0" class="pivot"/>
        {tri("BCD", "B", "Z", p["upper_triangle_g"])}
        <site name="{leg}_C" pos="{_f(cx, y['Y'], cz)}"/>
        <body name="{leg}_f" pos="{_f(dx, 0, dz)}">{self._bar(f"{leg}_f", j["D"], j["F"], y["Y"], p["bar_f_g"], ORANGE)}</body>
      </body>
      <body name="{leg}_c" pos="{_f(j['B'][0], 0, j['B'][1])}">{self._bar(f"{leg}_c", j["B"], j["E"], y["Y"], p["bar_c_g"], ORANGE)}
        <site name="{leg}_E" pos="{_f(ex, y['X'], ez)}"/>
        <body name="{leg}_lower" pos="{_f(ex, 0, ez)}">
          <joint name="{leg}_lower" type="hinge" axis="0 1 0" class="pivot"/>
          {tri("EFG", "E", "Z", p["lower_triangle_g"])}
          <site name="{leg}_F" pos="{_f(fx, y['Y'], fz)}"/>
          <site name="{leg}_G" pos="{_f(gx, y['pad'], gz)}"/>
          <geom name="{leg}_pad" type="cylinder" pos="{_f(gx, y['pad'], gz)}" euler="{math.pi / 2:.6f} 0 0" size="{SOLE_M} {PAD_WIDTH_M / 2}" mass="0" rgba="{BLACK}" class="foot"/>
        </body>
      </body>"""
        loops = "".join(f'<connect name="{leg}_{n}" site1="{leg}_{bar}_end" site2="{leg}_{n}"/>'
                        for bar, n in (("k", "E"), ("j", "C"), ("f", "F")))
        return on_axle, on_chassis, loops

    def height(self, crank: float = 0.0) -> float:
        """Axle height with the lowest sole on the floor."""
        return SOLE_M - min(self.joints(leg, crank)["G"][1] for leg in LEGS)

    def xml(self) -> str:
        p, ch = self.p, self.p.hardware["chassis"]
        legs = {leg: self._leg(leg) for leg in LEGS}
        moving = 4 * sum(p[k] for k in ("crank_g", "bar_k_g", "bar_j_g", "bar_c_g", "bar_f_g",
                                       "upper_triangle_g", "lower_triangle_g"))
        mass = (p["total_mass_g"] - moving) / 1000
        size = [(ch["axle_spacing_mm"] + ch["front_overhang_mm"] + ch["rear_overhang_mm"]) / 1000, 0.070, 0.075]
        inertia = [mass / 12 * (size[1] ** 2 + size[2] ** 2), mass / 12 * (size[0] ** 2 + size[2] ** 2),
                   mass / 12 * (size[0] ** 2 + size[1] ** 2)]
        com = [0.0, 0.0, 0.0]        # set in _balance, when the legs' own weight is known
        rotor = p["rotor_inertia_gmm2"] * 1e-9 * 48 ** 2
        axles = "".join(f"""
      <body name="axle_{name}" pos="{_f(s * self.axle_x, 0, 0)}">
        <joint name="axle_{name}" type="hinge" axis="0 1 0" armature="{rotor:.8f}" frictionloss="{p['drive_friction_nm']}" damping="1e-5"/>
        {legs[left][0]}{legs[right][0]}
      </body>""" for name, s, left, right in (("front", 1, "fl", "fr"), ("rear", -1, "rl", "rr")))
        grip = p["foot_friction"] if self.scenario.friction is None else self.scenario.friction
        return f"""<mujoco model="potro">
  <compiler angle="radian" autolimits="true"/>
  {VISUAL}
  <option timestep="{self.timestep}" integrator="implicitfast" solver="Newton" iterations="50" tolerance="1e-10" impratio="10" cone="elliptic"/>
  <default>
    <equality solref="0.0015 1" solimp="0.98 0.999 0.0001"/>
    <default class="pivot"><joint armature="2e-7" frictionloss="{p['pivot_friction_nm']}" damping="2e-6"/></default>
    <default class="shape"><geom contype="0" conaffinity="0" group="1"/></default>
    <default class="foot"><geom contype="2" conaffinity="0" group="1" condim="3" friction="{grip} 0.005 0.0001" solref="0.006 1" priority="0"/></default>
  </default>
  <asset>
    {MATERIALS}
  </asset>
  <worldbody>
    <light pos="0 -1 2" dir="0 0.4 -1" diffuse="0.8 0.8 0.8" castshadow="true"/>
    {self.scenario.floor(p["foot_friction"], self.seed)}
    <body name="body" pos="0 0 {self.height():.6f}">
      <freejoint name="root"/>
      <inertial pos="{_f(*com)}" mass="{mass:.6f}" diaginertia="{inertia[0]:.8f} {inertia[1]:.8f} {inertia[2]:.8f}"/>
      <camera name="side" pos="0 -0.62 0.10" xyaxes="1 0 0 0 0.12 1" mode="trackcom"/>
      <site name="imu" pos="{_f(p['imu_x_mm'] / 1000, 0, p['imu_z_mm'] / 1000)}"/>
      <geom name="hull_low" type="box" size="{_f(size[0] / 2, 0.035, 0.019)}" pos="0 0 0" mass="0" rgba="{BLACK}" class="shape"/>
      <geom name="hull_top" type="box" size="{_f(size[0] / 2 - 0.012, 0.033, 0.010)}" pos="0 0 0.029" mass="0" rgba="{WHITE}" class="shape"/>
      <geom name="belly" type="box" size="{_f(size[0] / 2, 0.035, 0.002)}" pos="0 0 -0.047" mass="0" rgba="{BLACK}" contype="2" conaffinity="0" group="1" friction="0.4 0.005 0.0001"/>
      {"".join(legs[leg][1] for leg in LEGS)}{axles}
    </body>
  </worldbody>
  <equality>
    {"".join(legs[leg][2] for leg in LEGS)}
    <joint name="chain" joint1="axle_rear" joint2="axle_front" polycoef="0 1 0 0 0" solref="0.003 1"/>
  </equality>
  <actuator>
    <motor name="front" joint="axle_front"/>
    <motor name="rear" joint="axle_rear"/>
  </actuator>
  <sensor>
    <accelerometer name="accel" site="imu"/>
    <gyro name="gyro" site="imu"/>
  </sensor>
</mujoco>"""

    def place(self) -> None:
        """Move the hull's centre of mass until the whole robot balances where sim.toml says."""
        if self.scenario.payload_g:
            return self._balance(self.scenario.payload_g / 1000)
        return self._balance(0.0)

    def _balance(self, payload: float) -> None:
        mujoco.mj_forward(self.m, self.d)
        whole = float(sum(self.m.body_mass))
        now = (self.d.subtree_com[self.body] - self.d.xpos[self.body]) * whole
        want = np.array([self.p["com_x_mm"], 0.0, self.p["com_z_mm"]]) / 1000 * (whole - payload)
        want += payload * np.array(self.scenario.payload_mm) / 1000
        self.m.body_ipos[self.body] += (want - now) / float(self.m.body_mass[self.body])
        mujoco.mj_setConst(self.m, self.d)

    def scene_mesh(self) -> str:
        return "potro"

    def mesh_turn(self) -> dict[str, float]:
        """The CAD has front and rear in step. With the chains moved, the rear parts start turned."""
        now, out = self.p["rear_phase_deg"], {}
        if now:
            drawn = {leg: self.joints(leg, 0.0, 0.0) for leg in ("rl", "rr")}
            for leg, was in drawn.items():
                j = self.joints(leg, 0.0)
                for body, (a, b) in {"k": "AE", "j": "AC", "c": "BE", "upper": "BC", "lower": "EF", "f": "DF"}.items():
                    out[f"{leg}_{body}"] = _angle(was[a], was[b]) - _angle(j[a], j[b])
            out["axle_rear"] = math.radians(-now)
        return {k: round(math.remainder(v, math.tau), 5) for k, v in out.items()}

    # ---- the robot at work

    def control(self, cmd: dict[str, float]) -> None:
        """`drive` is the stick, -1 to 1, through the firmware's ramp and cap. `duty` is a recorded duty, as it was."""
        if "duty" in cmd:
            self.duty = self.ramp.now = float(cmd["duty"])
        else:
            self.duty = self.ramp.tick(cmd.get("drive", 0.0) * self.ramp.limit)

    def actuate(self) -> None:
        live = max(0.0, self.battery.volts - self.p["driver_drop_v"])
        out = [self.motor.step(self.duty * live, float(j.qvel[0])) if self.duty else (0.0, 0.0)
               for j in (self.d.joint("axle_front"), self.d.joint("axle_rear"))]
        self.taus = (out[0][0], out[1][0])
        self.amps = (out[0][1], out[1][1])
        self.d.ctrl[:] = self.taus
        for dof, tau in zip(self.axle_dofs, self.taus, strict=True):
            self.m.dof_frictionloss[dof] = self.p["drive_friction_nm"] + self.motor.friction(tau)
        self.battery.amps = abs(self.duty) * sum(self.amps) + 0.12      # 0.12 A: ESP32 with its radio on

    def groups(self) -> dict[str, dict[str, float]]:
        front = self.d.joint("axle_front")
        return {
            "cmd": {"duty": self.duty},
            "battery": {"v": self.battery.volts, "a": self.battery.amps},
            "crank": {"angle": float(front.qpos[0]), "speed": float(front.qvel[0])},
            "motor": {"tau_front": self.taus[0], "tau_rear": self.taus[1], "a_front": self.amps[0], "a_rear": self.amps[1]},
            "contact": {leg: self.floor_force([g]) for leg, g in self.feet.items()},
        }

    # ---- checks

    def loop_error(self) -> float:
        """The largest gap in a closed loop, metres. The real gap is the play of a pivot."""
        return max(float(np.linalg.norm(self.d.site(f"{leg}_{bar}_end").xpos - self.d.site(f"{leg}_{n}").xpos))
                   for leg in LEGS for bar, n in (("k", "E"), ("j", "C"), ("f", "F")))

    def foot(self, leg: str) -> Point:
        """Foot pivot G in the robot frame, (x, z)."""
        world = self.d.site(f"{leg}_G").xpos - self.d.xpos[self.body]
        x, _, z = self.d.xmat[self.body].reshape(3, 3).T @ world
        return float(x), float(z)

