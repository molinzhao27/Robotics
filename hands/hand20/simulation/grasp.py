"""Open-loop, gravity-on grasp trials. Objects are always free on the table."""
from dataclasses import dataclass
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from handcad import skeleton as sk
from .mass import MM, PARAM
from .model import ALL, angles, hand, quat, vec, xml
from .loads import Reactions


@dataclass(frozen=True)
class Trial:
    name: str
    shape: str
    size_mm: tuple     # MuJoCo convention, radius and/or half dimensions
    mass_g: float
    center_mm: tuple   # Desired object centre in palm frame after approach
    pre: tuple         # Digit rows, degrees in skeleton order
    grip: tuple
    across: bool = True    # +X down for cylinder and sphere, +Y down for key
    stand_mm: float = 0.0  # Optional fixed plinth under the sphere


CYLINDER = Trial(
    "cylinder", "cylinder", (20, 72), 95, (0, 95, -41),
    ((0, 4, 6, 3), (0, 4, 6, 3), (0, 4, 6, 3), (0, 4, 6, 3), (55, 48, 73, 15)),
    ((0, 44, 53, 50), (0, 48, 63, 48), (0, 41, 55, 55), (0, 22, 13, 53), (47, 35, 57, 12)),
)
KEY = Trial(
    "lateral", "box", (5, 12, 45), 32, (-58.5, 118, -56),
    ((2, 65, 52, 24), (4, 54, 42, 30), (5, 55, 45, 32), (7, 53, 49, 34), (-13, 20, 30, 0)),
    ((-1, 65, 52, 24), (4, 54, 42, 30), (5, 55, 45, 32), (7, 53, 49, 34), (3, 20, 28, 4)),
    across=False,
)
SPHERE = Trial(
    "sphere", "sphere", (20,), 32, (-27, 108, -67),
    ((0, 20.6, 46.9, 50.6), (0, 17.8, 56.4, 58.4), (1, 9, 14, 6),
     (2, 11, 17, 8), (7.9, 58.5, 38.2, 31.8)),
    ((0, 27.1, 50.8, 51.9), (0, 25, 59.4, 58.7), (1, 9, 14, 6),
     (2, 11, 17, 8), (13.2, 47.6, 38.2, 29.5)),
    stand_mm=95,
)
SIDE = Trial(
    "sphere_side", "sphere", (18,), 32, (-40, 108, -70),
    ((0, 20, 48, 40), (0, 5, 8, 4), (1, 6, 10, 4), (2, 8, 13, 5), (15, 57, 25, 20)),
    ((0, 22, 54, 55), (0, 7, 10, 6), (1, 9, 14, 6), (2, 11, 17, 8), (15, 44, 25, 20)),
    stand_mm=95,
)
TRIALS = (CYLINDER, KEY, SPHERE, SIDE)
APPROACH = 0.045
LIFT = 0.060
# Settle, approach, close, preload, lift, hold.
START, CLOSE, PRELOAD, RAISE, HOLD, END = 0.20, 0.75, 1.50, 1.80, 2.55, 4.55


def _pose(rows):
    return angles(dict(zip(sk.JOINTS, np.ravel(rows), strict=True)))


def scene(inertials, trial, mu=None, torsion=0.):
    tree = hand(inertials, keyframes=False)
    world = tree.find("worldbody")
    actuators = tree.find("actuator")
    if mu is None:
        mu = PARAM["contact"]["sliding_friction"]
    surface = tree.find("default/geom")
    surface.set("friction", vec([mu, torsion, 0]))
    surface.set("condim", "4" if torsion else "3")
    r = Rotation.from_euler("y" if trial.across else "x", 90 if trial.across else -90,
                            degrees=True).as_matrix()
    # A physical servo carriage translates the wrist. Gravity and contact
    # reactions act on both slides. The carriage has no collision geometry.
    obj = np.array([0., 0., (trial.stand_mm + trial.size_mm[-1]) * MM])
    axis = r[:, 2]
    pos = obj - r @ (np.array(trial.center_mm) * MM) + APPROACH * axis
    palm = world.find("body")
    world.remove(palm)
    stage = ET.SubElement(world, "body", name="carriage", pos=vec(pos))
    ET.SubElement(stage, "inertial", mass="0.2", pos="0 0 0", diaginertia="0.0002 0.0002 0.0002")
    for name, direction in (("approach", axis), ("lift", [0, 0, 1])):
        ET.SubElement(stage, "joint", name=name, type="slide", axis=vec(direction))
        ET.SubElement(actuators, "position", name=name, group="1", joint=name, kp="25000",
                      kv="300", forcerange="-50 50", ctrlrange="-0.06 0.08")
    palm.set("quat", quat(r))
    stage.append(palm)

    support = dict(contype="1", conaffinity=str(ALL), friction="0.65 0 0",
                   condim="3", rgba="0.65 0.66 0.66 1")
    ET.SubElement(world, "geom", name="table", type="plane", size="0.35 0.35 0.01", **support)
    if trial.stand_mm:
        h = trial.stand_mm * MM / 2
        ET.SubElement(world, "geom", name="stand", type="cylinder", pos=vec([0, 0, h]),
                      size=vec([0.016, h]), **support)
    body = ET.SubElement(world, "body", name="object", pos=vec(obj))
    ET.SubElement(body, "freejoint", name="object")
    ET.SubElement(body, "geom", name="object", type=trial.shape,
                  size=vec(np.array(trial.size_mm) * MM), mass=vec(trial.mass_g / 1000),
                  contype="1", conaffinity=str(ALL), rgba="0.94 0.52 0.18 1")
    return tree


def _ramp(t, start, end):
    f = np.clip((t - start) / (end - start), 0., 1.)
    return f * f * (3 - 2 * f)


def simulate(inertials, trial, *, unpowered=False, mu=None, torsion=0., dt=0.001,
             measure_loads=False, cad_contacts=None):
    """Integrate the scene and return the full-rate measurement history."""
    tree = scene(inertials, trial, mu, torsion)
    if cad_contacts is not None:
        cad_contacts(tree)
    m = mj.MjModel.from_xml_string(xml(tree))
    if m.neq or m.joint("object").type[0] != mj.mjtJoint.mjJNT_FREE:
        raise ValueError("Requires an unconstrained free object")
    m.opt.timestep = dt
    if unpowered:
        m.opt.disableactuator = 1   # Group 0 only. The external stage still moves.
    d = mj.MjData(m)
    pre, grip = _pose(trial.pre), _pose(trial.grip)
    hand_q = np.array([m.joint(j).qposadr[0] for j in sk.JOINTS])
    hand_v = np.array([m.joint(j).dofadr[0] for j in sk.JOINTS])
    d.qpos[hand_q] = pre     # Initial condition. All further motion is integrated.
    t = np.arange(round(END / dt)) * dt
    targets = pre + _ramp(t, CLOSE, PRELOAD)[:, None] * (grip - pre)
    controls = np.column_stack((targets, -APPROACH * _ramp(t, START, CLOSE),
                                LIFT * _ramp(t, RAISE, HOLD)))
    palm, obj = m.body("palm").id, m.body("object").id
    object_geom = m.geom("object").id
    supports = {m.geom("table").id}
    if trial.stand_mm:
        supports.add(m.geom("stand").id)
    groups = (*sk.DIGITS, "palm")
    group_idx = {}
    for i in range(m.ngeom):
        if i not in supports and i != object_geom:
            group_idx[i] = groups.index(m.body(m.geom_bodyid[i]).name.split("_")[0])
    mj.mj_forward(m, d)
    gap = min(mj.mj_geomDistance(m, d, i, object_geom, 0.3, None) for i in group_idx
              if ((m.geom_contype[i] & m.geom_conaffinity[object_geom])
                  or (m.geom_contype[object_geom] & m.geom_conaffinity[i])))
    n = len(t)
    q, speed, torque = [np.empty_like(targets) for _ in range(3)]
    wrist, center = np.empty((n, 3)), np.empty((n, 3))
    rotation = np.empty((n, 4))
    normal = np.zeros((n, len(groups)))
    supported, table_touch, self_depth, object_depth, hand_up = np.zeros((5, n))
    force = np.zeros(6)
    contacts = {}
    reactions = Reactions(m)
    loads = np.empty((n, len(sk.JOINTS), 3)) if measure_loads else None
    for i, ctrl in enumerate(controls):
        d.ctrl[:] = ctrl
        # mj_step leaves forward quantities at the *start* of the interval.
        q[i], speed[i] = d.qpos[hand_q], d.qvel[hand_v]
        mj.mj_step(m, d)
        wrist[i], center[i], rotation[i] = d.xpos[palm], d.xpos[obj], d.xquat[obj]
        torque[i] = d.actuator_force[:m.nu - 2]
        if measure_loads:
            loads[i] = reactions(m, d)
        for k, c in enumerate(d.contact):
            a, b = c.geom1, c.geom2
            if a == object_geom or b == object_geom:
                other = b if a == object_geom else a
                mj.mj_contactForce(m, d, k, force)
                if other in supports:
                    supported[i] += force[0]
                else:
                    normal[i, group_idx[other]] += force[0]
                    object_depth[i] = max(object_depth[i], -c.dist)
                    # Contact axes point from geom 1 to geom 2. Rotate force
                    # into world, and the contact patch into the owning link.
                    frame = c.frame.reshape(3, 3) * (1 if b == object_geom else -1)
                    hand_up[i] += frame[:, 2] @ force[:3]
                    if t[i] >= HOLD and force[0] > 0:
                        link = m.geom_bodyid[other]
                        local = d.xmat[link].reshape(3, 3).T
                        row = contacts.setdefault(other, np.zeros(7))
                        row[0] += force[0]
                        row[1:4] += force[0] * (local @ (c.pos - d.xpos[link])) / MM
                        row[4:] += force[0] * (local @ frame[0])
            elif a in supports or b in supports:
                table_touch[i] = 1
            else:
                self_depth[i] = max(self_depth[i], -c.dist)
    if np.any(d.warning.number) or not np.isclose(d.time, END, atol=dt):
        raise RuntimeError(f"{trial.name}: MuJoCo warning or reset {d.warning.number}")
    patches = []
    for g, row in sorted(contacts.items()):
        mean_n = row[0] / np.count_nonzero(t >= HOLD)
        if mean_n >= 0.01:
            patches.append(dict(geom=m.geom(g).name, link=m.body(m.geom_bodyid[g]).name,
                                mean_N=round(mean_n, 4), point_mm=(row[1:4] / row[0]).round(3).tolist(),
                                outward=(row[4:] / row[0]).round(4).tolist()))
    return dict(t=t, q=q, speed=speed, torque=torque, wrist=wrist, center=center,
                rotation=rotation, normal=normal, supported=supported, table_touch=table_touch,
                self_depth=self_depth, object_depth=object_depth, start_gap=gap,
                hand_up=hand_up, palm_quat=d.xquat[palm].copy(), patches=patches, loads=loads)
