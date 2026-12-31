"""Build the 20-axis MJCF for a rig. python -m slim.simulation.model --out hand.xml"""
import argparse
from pathlib import Path
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np

from simulation.model import quat, vec, xml
from . import rig as rigs
from .inertia import load_snapshot, read_manifest, resolve
from .rig import CONTACT, MM, SERVO

COLORS = ("0.38 0.62 0.77", "0.34 0.66 0.59", "0.80 0.62 0.36", "0.73 0.46 0.44", "0.59 0.53 0.75")


def bits(rig):
    """Bit zero is the environment, then one per link, so only the two shapes
    sharing a pivot ignore each other. Other parent-child contacts stay on."""
    return {name: 2 << i for i, name in enumerate(rig.sk.LINKS)}


def every(rig):
    return sum(bits(rig).values()) | 1


def cad_bit(rig):
    return every(rig) + 1


class _Shapes:
    def __init__(self, rig):
        self.rig, self.bits, self.all = rig, bits(rig), every(rig)

    def geom(self, body, name, color, skip=None, **attrs):
        mask = self.all ^ self.bits.get(skip, 0)
        ET.SubElement(body, "geom", name=name, rgba=color + " 1", contype=str(self.bits[body.get("name")]),
                      conaffinity=str(mask), **attrs)

    def capsule(self, body, name, color, start, end, radius, skip=None):
        if np.linalg.norm(end - start) < 1e-6:
            self.geom(body, name, color, skip, type="sphere", pos=vec(start * MM), size=vec(radius * MM))
        else:
            self.geom(body, name, color, skip, type="capsule", fromto=vec(np.r_[start, end] * MM),
                      size=vec(radius * MM))

    def palm(self, body):
        cfg, color = self.rig.proxy, "0.74 0.74 0.72"
        for name in ("palm", "wrist"):
            self.geom(body, "palm_core" if name == "palm" else name, color, type="box",
                      pos=vec(np.multiply(cfg[name + "_center_mm"], MM)),
                      size=vec(np.multiply(cfg[name + "_half_extents_mm"], MM)))
        for j in self.rig.joints:
            if j.parent == "palm" and j.digit != "thumb":
                x, y, z = j.origin[:3, 3]
                self.capsule(body, j.digit + "_rail", color, np.array([x * 0.8, 40, z]),
                             np.array([x, y - 7, z]), cfg["bone_radius_mm"])

    def joint(self, parent, child, j, color):
        """Rounded drive housing on the parent, pad on the moving child."""
        rig, cfg = self.rig, self.rig.proxy
        t, (lo, hi) = rig.stators[j.name], rig.sk.drive_stack()
        r = cfg["housing_radius_mm"]
        c, half = t[:3, 3], max(0., min(-lo, hi) - r)
        self.capsule(parent, j.name + "_housing", "0.46 0.49 0.52", c - t[:3, 0] * half, c + t[:3, 0] * half,
                     r, j.child)
        tip = rig.is_tip(j)
        r = cfg[("thumb_" if j.digit == "thumb" else "") + ("tip" if tip else "bone") + "_radius_mm"]
        end = rig.endpoint(j)
        start = end.copy()
        start[1] = min(13., end[1] / 2)
        stop = end.copy()
        stop[1] -= r if tip else start[1]
        self.capsule(child, j.name + "_pad", color, start, stop, r, j.parent)
        if tip:
            ET.SubElement(child, "site", name=j.digit + "_tip", pos=vec(end * MM), size="0.0012",
                          rgba="0.98 0.95 0.85 1", group="3")


def hand(rig, inertials, *, keyframes=True):
    """One hinge and one torque-capped position servo per profile joint."""
    root = ET.Element("mujoco", model=f"HAND20 {rig.name}")
    root.append(ET.Comment(" SI, radians. Assumed servos and contact proxies. See slim/simulation/README.md "))
    ET.SubElement(root, "compiler", angle="radian", autolimits="true")
    option = ET.SubElement(root, "option", timestep="0.001", integrator="implicitfast", cone="elliptic",
                           impratio="3", gravity="0 0 -9.81")
    ET.SubElement(option, "flag", filterparent="disable")
    ET.SubElement(root, "statistic", center="0 0.08 -0.02", extent="0.28")
    defaults = ET.SubElement(root, "default")
    ET.SubElement(defaults, "geom", condim="3", solimp="0.9 0.97 0.002",
                  friction=vec([CONTACT["sliding_friction"], 0, 0]), solref=vec([CONTACT["time_constant_s"], 1]))
    servos = ET.SubElement(defaults, "default", {"class": "output"})
    ET.SubElement(servos, "joint", type="hinge", armature=vec(SERVO["reflected_inertia_kg_m2"]),
                  damping=vec(SERVO["passive_damping_Nm_s_rad"]), frictionloss=vec(SERVO["breakaway_Nm"]),
                  solreflimit="0.004 1")
    cap = SERVO["torque_cap_Nm"]
    ET.SubElement(servos, "position", kp=vec(SERVO["kp_Nm_rad"]), kv=vec(SERVO["kv_Nm_s_rad"]), gear="1",
                  forcerange=vec([-cap, cap]), group="0")
    world, actuators = ET.SubElement(root, "worldbody"), ET.SubElement(root, "actuator")
    bodies, shapes = {}, _Shapes(rig)

    def add(name, parent, **attrs):
        bodies[name] = body = ET.SubElement(parent, "body", name=name, **attrs)
        ET.SubElement(body, "inertial", {k: vec(v) for k, v in inertials["links"][name].items()})
        return body

    shapes.palm(add("palm", world))
    for j in rig.joints:
        child = add(j.child, bodies[j.parent], pos=vec(j.origin[:3, 3] * MM), quat=quat(j.origin[:3, :3]))
        limits = vec(np.deg2rad(j.limits))
        ET.SubElement(child, "joint", {"class": "output"}, name=j.name, axis=vec(j.axis), range=limits)
        ET.SubElement(actuators, "position", {"class": "output"}, name=j.name + "_target", joint=j.name,
                      ctrlrange=limits)
        shapes.joint(bodies[j.parent], child, j, COLORS[rig.sk.DIGITS.index(j.digit)])
    if keyframes:
        keys = ET.SubElement(root, "keyframe")
        for name in dict.fromkeys(("rest", "neutral", *rig.sk.POSES)):
            q = vec(rig.angles(name))
            ET.SubElement(keys, "key", name=name, qpos=q, ctrl=q)
    return root


def options(parser):
    parser.add_argument("--rig", choices=("slim", "baseline"), default="slim")
    source = parser.add_mutually_exclusive_group()
    source.add_argument("--manifest", type=Path, help="neutral all-module export manifest.json")
    source.add_argument("--snapshot", type=Path, help="saved inertials.json for the same geometry")
    parser.add_argument("--provisional", action="store_true",
                        help="accept a diagnostic, partial or stand-in manifest and label the results")


def calibration(args):
    """(rig, inertia, manifest or None). No source means the assumed structure."""
    rig = rigs.load(args.rig)
    if args.snapshot:
        return rig, load_snapshot(rig, args.snapshot), None
    data = read_manifest(rig, args.manifest, provisional=args.provisional) if args.manifest else None
    return rig, resolve(rig, data), data


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    options(parser)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    rig, inertia, _ = calibration(args)
    text = xml(hand(rig, inertia))
    model = mj.MjModel.from_xml_string(text)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(text)
    print(f"{model.njnt} hinges, {model.nu} controls, {inertia['info']['total_g']} g, {inertia['info']['source']}")


if __name__ == "__main__":
    main()
