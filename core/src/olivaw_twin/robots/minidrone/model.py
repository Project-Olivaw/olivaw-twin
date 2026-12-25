"""The solder kit with an ESP32 DevKit on its back: `olivaw-minidrone`, flown by its own `mini-sitl`. Everything
it shares with the drone is in sim/multirotor.py."""

from __future__ import annotations

from ...sim.multirotor import DARK, ORANGE, RED, WHITE, Multirotor


class Model(Multirotor):
    name = "minidrone"
    repo, crate, magic = "olivaw-minidrone", "mini-sitl", 0xD8

    @property
    def foot(self) -> float:
        f = self.p.hardware["frame"]
        return (f["pcb_thickness_mm"] + f["foot_below_pcb_mm"]) / 1000

    def looks(self) -> str:
        hw = self.p.hardware
        core, arm, pcb = (hw["frame"][k] / 2000 for k in ("core_size_mm", "arm_width_mm", "pcb_thickness_mm"))
        bx, by, bz = (v / 2000 for v in hw["battery"]["size_mm"])
        dx, dy, dz = (v / 2000 for v in hw["devkit"]["size_mm"])
        can, top, long = (hw["motors"][k] / 1000 for k in ("can_diameter_mm", "can_top_above_pcb_mm", "can_length_mm"))
        disc, hub = hw["props"]["diameter_mm"] / 2000, hw["props"]["hub_above_pcb_mm"] / 1000
        ring = disc + (hw["guard"]["prop_clearance_mm"] + hw["guard"]["ring_width_mm"]) / 1000
        h, under = self.half, -2 * pcb - hw["battery"]["top_below_pcb_mm"] / 1000 - bz
        out = [f'<geom type="box" size="{core} {core} {pcb}" pos="0 0 {-pcb}" rgba="{WHITE}" class="shape"/>',
               f'<geom name="devkit" type="box" size="{dx} {dy} {dz}" pos="0 0 {hw["devkit"]["standoff_mm"] / 1000 + dz}" rgba="{DARK}" class="skin"/>',
               f'<geom name="pack" type="box" size="{bx} {by} {bz}" pos="0 0 {under}" rgba="{ORANGE}" class="skin"/>']
        out += [f'<geom type="capsule" fromto="{-s * h} {-h} {-pcb} {s * h} {h} {-pcb}" size="{arm / 2}" rgba="{WHITE}" class="shape"/>' for s in (1, -1)]
        for i, (x, y) in enumerate(self.at):
            blade = ORANGE if x > 0 else RED            # the nose is orange
            out.append(f'<geom type="cylinder" size="{can / 2} {long / 2}" pos="{x} {y} {top - long / 2}" rgba="{DARK}" class="shape"/>'
                       f'<geom type="cylinder" size="{disc} 0.0008" pos="{x} {y} {hub}" rgba="{blade[:-1]}0.45" class="shape"/>'
                       f'<geom name="ring_{i}" type="cylinder" size="{ring} 0.0012" pos="{x} {y} {top - 0.002}" rgba="0.9 0.9 0.92 0.25" class="skin"/>')
        return "".join(out)
