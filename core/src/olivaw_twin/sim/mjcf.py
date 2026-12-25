"""A model that another repo generates, made to fit the base class `Robot`.

`zancudo` and `lazaro` print their own MuJoCo model. The copy here (`robots/<name>/model.xml`, kept
fresh by `twin sync`) stays exactly as they print it. What the base class needs is changed in memory:
the name of the free body, the floor of the scenario, the contact bits, the camera.
"""

from __future__ import annotations

import xml.etree.ElementTree as ET

import mujoco

from .params import ROBOTS
from .robot import MATERIALS, VISUAL, Robot


def adapt(robot: str, body: str, floor: str, side: str) -> ET.Element:
    """The robot's model with `body` called "body", `floor` under it and a camera called side.

    `side` is the camera's attributes. A geom that touched other parts of its own robot still does.
    """
    root = ET.fromstring((ROBOTS / robot / "model.xml").read_text())
    world, assets = section(root, "worldbody"), section(root, "asset")
    old = one(world, "geom[@name='floor']")
    material = one(assets, f"material[@name='{old.get('material')}']")
    assets.remove(one(assets, f"texture[@name='{material.get('texture')}']"))
    assets.remove(material)
    assets.extend(ET.fromstring(f"<asset>{MATERIALS}</asset>"))
    world.remove(old)
    world[:0] = list(ET.fromstring(f"<worldbody>{floor}</worldbody>"))
    for e in root.findall("visual/global"):
        section(root, "visual").remove(e)
    root.append(ET.fromstring(VISUAL))

    default = section(root, "default").find("geom")
    if default is None:
        default = ET.SubElement(section(root, "default"), "geom")
    for name in ("contype", "conaffinity"):     # MuJoCo's own default is 1
        default.set(name, default.get(name, "1"))
    ours = [default, *(g for b in world.findall("body") for g in b.iter("geom"))]
    for geom in ours:
        for name in ("contype", "conaffinity"):
            if geom.get(name, "0") != "0":
                geom.set(name, "2")

    for e in root.iter():
        for key in ("name", "body1", "body2", "body"):
            if e.get(key) == body and (e.tag == "body" or key != "name"):
                e.set(key, "body")
    one(world, "body[@name='body']").append(ET.fromstring(f'<camera name="side" {side} mode="trackcom"/>'))
    return root


def section(root: ET.Element, tag: str) -> ET.Element:
    """A top section of the model, made if it is not there."""
    found = root.find(tag)
    return ET.SubElement(root, tag) if found is None else found


def one(root: ET.Element, path: str) -> ET.Element:
    """The element at `path`. A model without it has changed too much to adapt."""
    found = root.find(path)
    if found is None:
        raise ValueError(f"the copied model has no {path}: its generator changed, look at sim/mjcf.py")
    return found


def text(root: ET.Element) -> str:
    """The model as MuJoCo reads it."""
    return ET.tostring(root, encoding="unicode")


def weigh(r: Robot, total_g: float) -> None:
    """Give the body what the scales say is missing. The scenario's payload comes on top of `total_g`."""
    extra = (total_g + r.scenario.payload_g) / 1000 - float(sum(r.m.body_mass))
    k = 1 + extra / float(r.m.body_mass[r.body])
    r.m.body_mass[r.body] *= k
    r.m.body_inertia[r.body] *= k
    mujoco.mj_setConst(r.m, r.d)
