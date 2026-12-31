"""Build HAND20 MJCF. From hands/hand20 run python -m simulation.model."""
import argparse
from pathlib import Path
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from handcad import skeleton as sk
from .mass import HERE, MM, PARAM, endpoint, load_snapshot, resolve, stator_frame

# Bit zero is for the environment. A bit per link lets the two overlapping
# shapes at a pivot ignore one another, retaining other parent-child contacts.
BITS = {name: 2 << i for i, name in enumerate(sk.LINKS)}
ALL = sum(BITS.values()) | 1
COLORS = ("0.38 0.62 0.77", "0.34 0.66 0.59", "0.80 0.62 0.36",
          "0.73 0.46 0.44", "0.59 0.53 0.75")


def vec(a):
    return " ".join(f"{x:.13g}" for x in np.ravel(a))


def quat(r):
    return vec(Rotation.from_matrix(r).as_quat(scalar_first=True))


def angles(pose):
    q = sk.pose(pose, check_limits=True)
    return np.deg2rad([q[n] for n in sk.JOINTS])


def _geom(body, name, color, skip=None, **attrs):
    mask = ALL ^ BITS.get(skip, 0)
    return ET.SubElement(body, "geom", name=name, rgba=color + " 1",
                         contype=str(BITS[body.get("name")]), conaffinity=str(mask), **attrs)


def _capsule(body, name, color, start, end, radius, skip=None):
    if np.linalg.norm(end - start) < 1e-6:
        _geom(body, name, color, skip, type="sphere", pos=vec(start * MM), size=vec(radius * MM))
    else:
        _geom(body, name, color, skip, type="capsule",
              fromto=vec(np.r_[start, end] * MM), size=vec(radius * MM))


def _palm(body):
    cfg = PARAM["contact"]
    color = "0.74 0.74 0.72"
    _geom(body, "palm_core", color, type="box", pos=vec(np.multiply(cfg["palm_center_mm"], MM)),
          size=vec(np.multiply(cfg["palm_half_extents_mm"], MM)))
    _geom(body, "wrist", color, type="box",
          pos=vec([0, np.mean(sk.CONFIG["interface"]["wrist_y"]) * MM, 0]),
          size=vec(np.multiply(cfg["wrist_half_extents_mm"], MM)))
    for j in sk.joints():
        if j.parent == "palm" and j.digit in sk.FINGERS:
            x, y, z = j.origin[:3, 3]
            _capsule(body, j.digit + "_rail", color,
                     np.array([x * 0.8, 40, z]), np.array([x, y - 7, z]), cfg["radius_mm"])


def _surfaces(parent, child, j, color):
    """Rounded drive housing, moving pad and CAD skin-tip landmark."""
    cfg = PARAM["contact"]
    interface = sk.CONFIG["interface"]
    t = stator_frame(j)
    r = interface["motor_diameter"] / 2 + cfg["motor_cover_mm"]
    half_span = min(abs(interface["rear_keepout_x"][0]), interface["head_limit_x"])
    extension = t[:3, 0] * max(0., half_span - r)
    c = t[:3, 3]
    _capsule(parent, j.name + "_housing", "0.46 0.49 0.52", c - extension, c + extension, r, j.child)

    r = cfg["thumb_radius_mm"] if j.digit == "thumb" else cfg["radius_mm"]
    end = endpoint(j)
    tip = not any(k.parent == j.child for k in sk.joints())
    # Stop short of the next housing. The opposition output exits palmarly,
    # then turns toward the CMC. Keep the pad on that second span.
    start = end.copy()
    start[1] = min(13., end[1] / 2)
    stop = end.copy()
    stop[1] -= r if tip else start[1]
    _capsule(child, j.name + "_pad", color, start, stop, r, j.parent)
    if tip:
        ET.SubElement(child, "site", name=j.digit + "_tip", pos=vec(end * MM),
                      size="0.0012", rgba="0.98 0.95 0.85 1", group="3")


def hand(inertials, *, keyframes=True):
    """An MJCF tree with one hinge and one capped output servo per CAD joint."""
    drive = PARAM["output_servo"]
    cfg = PARAM["contact"]
    root = ET.Element("mujoco", model="HAND20")
    root.append(ET.Comment(" SI, radian setpoints. Assumed servos and contact proxies. See simulation/README.md. "))
    ET.SubElement(root, "compiler", angle="radian", autolimits="true")
    option = ET.SubElement(root, "option", timestep="0.001", integrator="implicitfast",
                           cone="elliptic", impratio="3", gravity="0 0 -9.81")
    ET.SubElement(option, "flag", filterparent="disable")
    ET.SubElement(root, "statistic", center="0 0.08 -0.02", extent="0.28")
    defaults = ET.SubElement(root, "default")
    ET.SubElement(defaults, "geom", condim="3", solimp="0.9 0.97 0.002",
                  friction=vec([cfg["sliding_friction"], 0, 0]),
                  solref=vec([cfg["time_constant_s"], 1]))
    servos = ET.SubElement(defaults, "default", {"class": "output"})
    ET.SubElement(servos, "joint", type="hinge", armature=vec(drive["reflected_inertia_kg_m2"]),
                  damping=vec(drive["passive_damping_Nm_s_rad"]),
                  frictionloss=vec(drive["breakaway_Nm"]), solreflimit="0.004 1")
    cap = drive["torque_cap_Nm"]
    ET.SubElement(servos, "position", kp=vec(drive["kp_Nm_rad"]), kv=vec(drive["kv_Nm_s_rad"]),
                  gear=vec(drive["adapter_ratio"]), forcerange=vec([-cap, cap]), group="0")

    world = ET.SubElement(root, "worldbody")
    actuators = ET.SubElement(root, "actuator")
    bodies = {}

    def add(name, parent, **attrs):
        body = ET.SubElement(parent, "body", name=name, **attrs)
        bodies[name] = body
        ET.SubElement(body, "inertial", {k: vec(v) for k, v in inertials["links"][name].items()})
        return body

    _palm(add("palm", world))
    for j in sk.joints():
        parent = bodies[j.parent]
        child = add(j.child, parent, pos=vec(j.origin[:3, 3] * MM), quat=quat(j.origin[:3, :3]))
        limits = vec(np.deg2rad(j.limits))
        ET.SubElement(child, "joint", {"class": "output"}, name=j.name, axis=vec(j.axis), range=limits)
        ET.SubElement(actuators, "position", {"class": "output"}, name=j.name + "_target",
                      joint=j.name, ctrlrange=limits)
        _surfaces(parent, child, j, COLORS[sk.DIGITS.index(j.digit)])
    if keyframes:
        keys = ET.SubElement(root, "keyframe")
        for name in dict.fromkeys(("rest", "neutral", "spread", *sk.POSES)):
            q = vec(angles(name))
            ET.SubElement(keys, "key", name=name, qpos=q, ctrl=q)
    return root


def xml(tree):
    ET.indent(tree, space="  ")
    return ET.tostring(tree, encoding="unicode") + "\n"


def mass_options(parser):
    source = parser.add_mutually_exclusive_group()
    source.add_argument("--manifest", type=Path, help="Strict neutral, all-module export manifest.json")
    source.add_argument("--snapshot", type=Path, help="Reuse resolved inertials.json")
    source.add_argument("--estimate", action="store_true", help="Assume link masses before CAD exists")


def calibration(args):
    if args.estimate or args.manifest:
        return resolve(args.manifest)
    return load_snapshot(args.snapshot or HERE / "results" / "inertials.json")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mass_options(parser)
    parser.add_argument("--out", type=Path, default=HERE / ".work" / "hand.xml")
    args = parser.parse_args()
    inertia = calibration(args)
    text = xml(hand(inertia))
    model = mj.MjModel.from_xml_string(text)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(text)
    print(f"{model.njnt} hinges, {model.nu} controls, {inertia['info']['total_g']} g, {args.out}")


if __name__ == "__main__":
    main()
