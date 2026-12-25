"""What a robot has to say about itself to be simulated, logged, compared and calibrated."""

from __future__ import annotations

import math
from abc import ABC, abstractmethod
from typing import Any, ClassVar

import mujoco
import numpy as np

from .params import Params
from .scenario import Scenario
from .sensors import Imu, Tilt

# Parts of the model every robot shares: a picture size that `render` can use, and the floor.
VISUAL = '<visual><global offwidth="1920" offheight="1080"/><quality shadowsize="4096"/></visual>'
MATERIALS = """<texture name="grid" type="2d" builtin="checker" width="256" height="256"
      rgb1="0.86 0.88 0.90" rgb2="0.78 0.81 0.84"/>
    <material name="floor" texture="grid" texrepeat="60 30"/>"""


def quat_to_rpy(q: np.ndarray) -> tuple[float, float, float]:
    """Roll, pitch, yaw of a unit quaternion, w first: x forward, y left, z up, pitch positive nose down."""
    w, x, y, z = (float(v) for v in q)
    return (math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)),
            math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x)))),
            math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))


class Robot(ABC):
    """One robot in MuJoCo. A subclass gives the model and the actuators; the rest is shared.

    The model must have a free body called `body` with a site `imu`, sensors `accel` and `gyro`, and
    floor geoms called floor*. Robot geoms use contype="2" conaffinity="0", so they touch the floor and
    not each other.
    """

    name: ClassVar[str]
    timestep: ClassVar[float] = 0.0005      # s
    control_hz: ClassVar[int] = 50          # the robot's own control loop
    log_hz: ClassVar[int] = 100
    max_tilt: ClassVar[float] = math.radians(60)

    def __init__(self, params: Params, scenario: Scenario, seed: int = 0) -> None:
        self.p = params
        self.scenario = scenario
        self.seed = seed
        self.rng = np.random.default_rng(seed)
        self.m = mujoco.MjModel.from_xml_string(self.xml())
        self.m.opt.timestep = self.timestep
        self.d = mujoco.MjData(self.m)
        self.body = self.m.body("body").id
        self.imu = Imu(self.log_hz, self.rng, ideal=not scenario.noise)
        self.tilt = Tilt()
        self.reading = np.zeros(6)
        self.floors = [i for i in range(self.m.ngeom) if self.m.geom(i).name.startswith("floor")]
        self._payload()
        self.place()
        mujoco.mj_forward(self.m, self.d)

    # ---- what a robot must give

    @abstractmethod
    def xml(self) -> str:
        """The whole model, with `self.scenario.floor(...)` in the world body."""

    @abstractmethod
    def control(self, cmd: dict[str, float]) -> None:
        """One tick of the robot's control loop, at `control_hz`, with a command from a policy."""

    @abstractmethod
    def actuate(self) -> None:
        """Set `d.ctrl` before every physics step."""

    @abstractmethod
    def groups(self) -> dict[str, dict[str, float]]:
        """The robot's own signals at this moment, by group: cmd, battery, crank, joint..."""

    def place(self) -> None:        # noqa: B027 - optional, not forgotten
        """Put the robot at its starting pose, if the model's own is not it."""

    def events(self) -> list[tuple[str, str]]:
        """What the robot's own firmware has announced since the last call: (text, level)."""
        return []

    def extra_metrics(self) -> dict[str, float]:
        """Numbers of the whole run that the robot adds up at every physics step.

        A signal that repeats at the control rate looks different in a log of twice that rate: every
        sample falls on the same two moments of the cycle. Peaks and RMS values belong here.
        """
        return {}

    def scene_mesh(self) -> str | None:
        """Name of the mesh set the viewer may draw instead of the simple shapes."""
        return None

    def mesh_turn(self) -> dict[str, float]:
        """Bodies whose mesh was drawn in another pose of the mechanism: how far to turn it about y, in radians."""
        return {}

    # ---- shared

    def _payload(self) -> None:
        if self.scenario.payload_g:
            add, at = self.scenario.payload_g / 1000, np.array(self.scenario.payload_mm) / 1000
            m0, c0 = float(self.m.body_mass[self.body]), self.m.body_ipos[self.body].copy()
            self.m.body_mass[self.body] = m0 + add
            self.m.body_ipos[self.body] = (m0 * c0 + add * at) / (m0 + add)
            # a point mass: the parallel axis term about the new centre, on every axis
            self.m.body_inertia[self.body] += m0 * add / (m0 + add) * float(np.sum((at - c0) ** 2))
            mujoco.mj_setConst(self.m, self.d)

    def push(self) -> None:
        """Put the scenario's pushes of this moment on the body."""
        self.d.xfrc_applied[self.body] = 0
        for p in self.scenario.pushes:
            if p.t <= self.t < p.t + p.seconds:
                self.d.xfrc_applied[self.body, :3] += p.force
                if p.at_mm is not None:
                    arm = self.d.xpos[self.body] + np.array(p.at_mm) / 1000 - self.d.xipos[self.body]
                    self.d.xfrc_applied[self.body, 3:] += np.cross(arm, p.force)

    @property
    def t(self) -> float:
        return float(self.d.time)

    def rpy(self) -> tuple[float, float, float]:
        """True roll, pitch, yaw of the body."""
        return quat_to_rpy(self.d.xquat[self.body])

    def tilt_angle(self) -> float:
        """Angle between the body's up and the world's up."""
        return math.acos(max(-1.0, min(1.0, float(self.d.xmat[self.body][8]))))

    def truth(self) -> dict[str, float]:
        """What really happens, for the `truth` group."""
        x, y, z = (float(v) for v in self.d.xpos[self.body])
        roll, pitch, yaw = self.rpy()
        v = np.zeros(6)
        mujoco.mj_objectVelocity(self.m, self.d, mujoco.mjtObj.mjOBJ_XBODY, self.body, v, 0)
        vx, vy = float(v[3]), float(v[4])
        return {"x": x, "y": y, "z": z, "roll": roll, "pitch": pitch, "yaw": yaw,
                "vx": vx * math.cos(yaw) + vy * math.sin(yaw), "vy": -vx * math.sin(yaw) + vy * math.cos(yaw),
                "vz": float(v[5]), "wz": float(v[2])}

    def sense(self, dt: float) -> dict[str, dict[str, float]]:
        """The IMU and the tilt the robot works out from it."""
        self.reading = self.imu.read(self.d.sensor("accel").data, self.d.sensor("gyro").data)
        roll, pitch = self.tilt.update(self.reading, dt)
        return {"imu": dict(zip(("ax", "ay", "az", "gx", "gy", "gz"), self.reading.tolist(), strict=True)),
                "est": {"roll": roll, "pitch": pitch}}

    def observe(self) -> dict[str, float]:
        """What a policy may see: the robot's own signals and estimates, never the truth."""
        out = {"est.roll": self.tilt.roll or 0.0, "est.pitch": self.tilt.pitch,
               "imu.gx": self.reading[3], "imu.gy": self.reading[4], "imu.gz": self.reading[5]}
        for group, values in self.groups().items():
            out |= {f"{group}.{k}": v for k, v in values.items()}
        return out

    def floor_force(self, geoms: list[int]) -> float:
        """Total normal force between these geoms and the floor."""
        total, force = 0.0, np.zeros(6)
        for i, c in enumerate(self.d.contact[:self.d.ncon]):
            if (c.geom1 in geoms and c.geom2 in self.floors) or (c.geom2 in geoms and c.geom1 in self.floors):
                mujoco.mj_contactForce(self.m, self.d, i, force)
                total += float(force[0])
        return total

    def fallen(self) -> bool:
        """The run is over: the robot is on its side."""
        return self.tilt_angle() > self.max_tilt

    # ---- for the viewer

    def scene(self) -> dict[str, Any]:
        """Every visible shape, by body, in metres. Enough to draw a run without this program."""
        kinds = {mujoco.mjtGeom.mjGEOM_PLANE: "plane", mujoco.mjtGeom.mjGEOM_SPHERE: "sphere",
                 mujoco.mjtGeom.mjGEOM_CAPSULE: "capsule", mujoco.mjtGeom.mjGEOM_CYLINDER: "cylinder",
                 mujoco.mjtGeom.mjGEOM_BOX: "box", mujoco.mjtGeom.mjGEOM_ELLIPSOID: "ellipsoid"}
        geoms = []
        for i in range(self.m.ngeom):
            kind = kinds.get(mujoco.mjtGeom(self.m.geom_type[i]))
            if kind is None or self.m.geom_group[i] > 2:
                continue
            geoms.append({"body": int(self.m.geom_bodyid[i]), "kind": kind, "name": self.m.geom(i).name,
                          "size": np.round(self.m.geom_size[i], 5).tolist(),
                          "pos": np.round(self.m.geom_pos[i], 5).tolist(),
                          "quat": np.round(self.m.geom_quat[i], 5).tolist(),
                          "rgba": np.round(self.m.geom_rgba[i], 3).tolist()})
        return {"robot": self.name, "bodies": [self.m.body(i).name for i in range(self.m.nbody)], "geoms": geoms,
                "follow": self.body, "mesh": self.scene_mesh(), "mesh_turn": self.mesh_turn()}

    def poses(self) -> np.ndarray:
        """Position and quaternion of every body, flat."""
        return np.hstack([self.d.xpos, self.d.xquat]).ravel()
