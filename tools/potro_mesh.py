"""POTRO's real parts for the viewer: the CAD assembly, simplified, each part on the body that carries it.

    python ../potro/docs/manual/tools/step2mesh.py ../potro/hardware/cad/model/walker-assembly-hull.step <dir>
    python tools/potro_mesh.py <dir>

The first needs cadquery-ocp and pyvista (see potro/docs/manual/build.sh), this one pyvista and mujoco:
`uv run --project core --with pyvista python tools/potro_mesh.py <dir>`. It writes
core/src/olivaw_twin/robots/potro/mesh.json, and stops if a part is not where the simulator has it.
"""

import json
import re
import sys
from pathlib import Path

import mujoco
import numpy as np
import pyvista as pv

from olivaw_twin.robots.potro.model import LEGS, Model
from olivaw_twin.sim import LIBRARY, Params

ORANGE, RED, BLACK, WHITE, STEEL = "#f28c28", "#c8322b", "#22252a", "#eef0f2", "#a9b0b8"
OWN = {"bar_k": "k", "bar_j": "j", "bar_c": "c", "bar_f": "f", "upper_triangle": "upper", "lower_triangle": "lower",
       "foot_pad": "lower"}
# which body a small part at a joint turns with, by the joint nearest to it
AT = {"A": "axle", "B": "body", "C": "upper", "D": "upper", "E": "lower", "F": "lower", "G": "lower"}
ENDS = {"bar_k": "AE", "bar_j": "AC", "bar_c": "BE", "bar_f": "DF", "upper_triangle": "BCD", "lower_triangle": "EFG"}
SKIP = re.compile(r"chain_pin|hull_battery_spacer|bearing_")
LIMIT = {"chain_link": 40, "hull": 900, "bar": 200, "upper": 300, "lower": 300, "crank": 200, "coupler": 160, "brg": 90,
         "pin_spacer": 60, "foot_pad": 148, "chassis": 900, "sprocket": 300}
COLOUR = {"bar": ORANGE, "upper": ORANGE, "lower": ORANGE, "brg": STEEL, "hull_keel": BLACK, "hull_bezel": BLACK,
          "hull_chin": BLACK, "hull_mast": BLACK, "hull_caps": BLACK, "hull_inlay": RED, "hull_status": RED,
          "hull_spine": RED, "hull": WHITE}


def pick(table, name, default):
    """The entry with the longest name that starts this part's."""
    found = [k for k in table if name.startswith(k)]
    return table[max(found, key=len)] if found else default


def main(folder: Path) -> None:
    robot = Model(Params.load("potro", {"rear_phase_deg": 0.0}), LIBRARY["stand"], 0)      # the pose of the CAD
    m, d = robot.m, robot.d
    mujoco.mj_kinematics(m, d)
    root, turn = d.xpos[robot.body].copy(), d.xmat[robot.body].reshape(3, 3).copy()
    joints = {leg: robot.joints(leg, 0.0) for leg in LEGS}

    def carrier(name: str, at: np.ndarray) -> str:
        leg = ("f" if at[0] > 0 else "r") + ("l" if at[1] > 0 else "r")
        axle = "axle_front" if at[0] > 0 else "axle_rear"
        stem = re.sub(r"(_[LR])?_\d+$", "", name)
        if stem in OWN:
            return f"{leg}_{OWN[stem]}"
        if stem in ("crank", "coupler", "sprocket"):
            return axle
        if stem in ("brg_623", "pin_spacer"):
            near = min(AT, key=lambda n: np.hypot(joints[leg][n][0] - at[0], joints[leg][n][1] - at[2]))
            return axle if near == "A" else "body" if near == "B" else f"{leg}_{AT[near]}"
        return "body"

    parts, triangles, checked = [], 0, 0
    for entry in json.loads((folder / "index.json").read_text()):
        name = entry["name"]
        if SKIP.search(name):
            continue
        mesh = pv.read(folder / entry["file"]).triangulate()
        lo_hi = np.array(mesh.bounds).reshape(3, 2)
        limit = pick(LIMIT, name, 200)
        if mesh.n_cells > limit:
            mesh = mesh.decimate(1 - limit / mesh.n_cells)
        body = carrier(name, lo_hi.mean(1) / 1000)
        b = m.body(body).id
        v = np.asarray(mesh.points) / 1000 @ turn.T + root            # the CAD's frame is the robot's
        v = (v - d.xpos[b]) @ d.xmat[b].reshape(3, 3)
        ends = ENDS.get(re.sub(r"(_[LR])?_\d+$", "", name))
        if ends:
            # the bosses reach 6 to 8 mm past the joints they turn on: anything else is another pose or another leg
            leg = body.split("_")[0]
            at = np.array([joints[leg][n] for n in ends]) * 1000
            past = np.concatenate([at.min(0) - lo_hi[[0, 2], 0], lo_hi[[0, 2], 1] - at.max(0)])
            if past.min() < 5.5 or past.max() > 8.5:
                sys.exit(f"{name} is not where the simulator has it ({np.round(past, 1)} mm past its joints): nothing written")
            checked += 1
        parts.append({"name": name, "body": body, "color": pick(COLOUR, name, BLACK),
                      "v": [round(float(x), 5) for x in v.ravel()],
                      "f": [int(i) for i in np.asarray(mesh.faces).reshape(-1, 4)[:, 1:].ravel()]})
        triangles += mesh.n_cells
    out = Path(sys.modules[Model.__module__].__file__ or "").parent / "mesh.json"
    out.write_text(json.dumps({"unit": "m", "source": "potro/hardware/cad/model/walker-assembly-hull.step", "parts": parts},
                              separators=(",", ":")))
    print(f"{len(parts)} parts, {triangles} triangles, {out.stat().st_size / 1e6:.2f} MB; "
          f"{checked} parts checked against the simulator's joints")


if __name__ == "__main__":
    main(Path(sys.argv[1]))
