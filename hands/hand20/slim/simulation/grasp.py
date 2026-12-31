"""Open-loop, gravity-on pickups. The object is always free and starts supported.

No weld, prescribed object path, adhesion, external object force, moving
support or state reset exists here. The only scripted things are 20 joint
targets and a force-limited two-slide wrist stage.
"""
from dataclasses import asdict, dataclass, replace
import json
from pathlib import Path
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from simulation.loads import Reactions
from simulation.model import quat, vec, xml
from .model import every, hand
from .rig import CONTACT, HERE, MM

APPROACH, LIFT = 0.045, 0.060
# Settle, approach, close, preload, lift, hold. Optional release opens grip -> pre.
START, CLOSE, PRELOAD, RAISE, HOLD, END = 0.20, 0.75, 1.50, 1.80, 2.55, 4.55
RELEASE_START, RELEASE_END = 3.30, 3.75


@dataclass(frozen=True)
class Trial:
    name: str
    shape: str
    size_mm: tuple      # MuJoCo convention, radius and/or half dimensions
    mass_g: float
    center_mm: tuple    # Object centre in the palm frame after the approach
    pre: tuple          # Digit rows, degrees in skeleton order
    grip: tuple
    digits: tuple       # Digits that must carry the object
    across: bool = True  # +X down for cylinder and spheres, +Y down for the key
    stand_mm: float = 0.0
    geometry_id: str = ""


OPTION_C_PRESETS_PATH = HERE / "grasps_option_c.json"


def load(rig, path=None):
    """Tuned trials for this exact geometry. Another skeleton's poses are refused."""
    rows = json.loads(Path(path or HERE / "grasps.json").read_text())["trials"][rig.name]
    trials = tuple(Trial(**{k: _tuple(v) for k, v in row.items()}) for row in rows)
    for t in trials:
        check(rig, t)
    return trials


def load_presets(rig, path=None):
    """Return current preset joint targets. Use load_r120_spec for tilt and timing."""
    if path is not None:
        return load(rig, path)
    from .search.ball_cmc60.seeds import load_r120_spec
    return (load_r120_spec(rig).trial,)


def _tuple(v):
    return tuple(_tuple(x) for x in v) if isinstance(v, list) else v


def dump(trial):
    """Serialize the commanded angles exactly. Rounding is for display only."""
    row = asdict(trial)
    for k in ("center_mm", "pre", "grip"):
        row[k] = np.asarray(row[k]).tolist()
    return row


def check(rig, trial):
    if trial.geometry_id != rig.geometry_id():
        raise ValueError(f"{trial.name}: tuned for another geometry. Run python -m slim.simulation.plan")
    # Joint commands ramp together, so the angles between the two poses must pass as well.
    for f in (0., .25, .5, .75, 1.):
        rows = (1 - f) * np.array(trial.pre) + f * np.array(trial.grip)
        rig.pose(rig.named(rows))
        if flags := rig.warnings(rows):
            raise ValueError(f"{trial.name}: " + "; ".join(flags))


def stage_rotation(trial):
    return Rotation.from_euler("y" if trial.across else "x", 90 if trial.across else -90, degrees=True).as_matrix()


def placement(trial):
    """World metres of the resting object and of the wrist before the approach."""
    r = stage_rotation(trial)
    obj = np.array([0., 0., (trial.stand_mm + trial.size_mm[-1]) * MM])
    return obj, obj - r @ (np.array(trial.center_mm) * MM) + APPROACH * r[:, 2]


def scene(rig, inertials, trial, *, mu=None, torsion=0., soft_mu=None, solref_t=None, cad=None):
    tree = hand(rig, inertials, keyframes=False)
    world, actuators = tree.find("worldbody"), tree.find("actuator")
    mu = CONTACT["sliding_friction"] if mu is None else mu
    surface = tree.find("default/geom")
    surface.set("friction", vec([mu, torsion, 0]))
    surface.set("condim", "4" if torsion else "3")
    if solref_t is not None:
        surface.set("solref", vec([solref_t, 1]))
    r = stage_rotation(trial)
    obj, start = placement(trial)
    axis = r[:, 2]
    palm = world.find("body")
    world.remove(palm)
    stage = ET.SubElement(world, "body", name="carriage", pos=vec(start))
    ET.SubElement(stage, "inertial", mass="0.2", pos="0 0 0", diaginertia="0.0002 0.0002 0.0002")
    for name, direction in (("approach", axis), ("lift", [0, 0, 1])):
        ET.SubElement(stage, "joint", name=name, type="slide", axis=vec(direction))
        ET.SubElement(actuators, "position", name=name, group="1", joint=name, kp="25000", kv="300",
                      forcerange="-50 50", ctrlrange="-0.06 0.08")
    palm.set("quat", quat(r))
    stage.append(palm)
    support = dict(contype="1", conaffinity=str(every(rig)), friction="0.65 0 0", condim="3",
                   rgba="0.65 0.66 0.66 1")
    ET.SubElement(world, "geom", name="table", type="plane", size="0.35 0.35 0.01", **support)
    if trial.stand_mm:
        h = trial.stand_mm * MM / 2
        ET.SubElement(world, "geom", name="stand", type="cylinder", pos=vec([0, 0, h]), size=vec([0.016, h]), **support)
    body = ET.SubElement(world, "body", name="object", pos=vec(obj))
    ET.SubElement(body, "freejoint", name="object")
    ET.SubElement(body, "geom", name="object", type=trial.shape, size=vec(np.array(trial.size_mm) * MM),
                  mass=vec(trial.mass_g / 1000), contype="1", conaffinity=str(every(rig)), rgba="0.94 0.52 0.18 1")
    if cad is not None:
        cad(tree)
    if soft_mu is not None:
        # Contact friction is the larger of the pair, so this touches soft pads only.
        tips = {j.name + "_pad" for j in rig.joints if rig.is_tip(j)}
        for g in world.iter("geom"):
            name = g.get("name")
            if ("_soft_" in name) if cad is not None else (name in tips):
                g.set("friction", vec([soft_mu, 0, 0]))
    return tree


def _ramp(t, start, end):
    f = np.clip((t - start) / (end - start), 0., 1.)
    return f * f * (3 - 2 * f)


def _shake(t, peak):
    """Equivalent sideways acceleration of the wrist while holding, m/s2.

    One 2 Hz sine burst along each horizontal axis, applied to hand and
    object alike as inertial load. Vertical gravity never changes.
    """
    a = np.zeros((len(t), 3))
    for axis, start in ((0, HOLD + .3), (1, HOLD + .9)):
        on = (t >= start) & (t < start + .5)
        a[on, axis] = peak * np.sin(4 * np.pi * (t[on] - start))
    return a


class Dropped(RuntimeError):
    """Planning only. The object stayed behind, so the hold is not integrated."""


def compiled(rig, inertials, trial, **options):
    return mj.MjModel.from_xml_string(xml(scene(rig, inertials, trial, **options)))


def simulate(rig, inertials, trial, *, unpowered=False, release=False, mu=None, torsion=0., soft_mu=None,
             solref_t=None, shake=0., dt=0.001, measure_loads=False, cad=None, model=None, give_up=False):
    """Integrate the scene and return the full-rate measurement history.

    `model` reuses a compiled scene of the same object, contacts and friction
    with a new wrist placement. `give_up` raises `Dropped` on a failed lift.
    Planning uses both, reported runs neither.
    """
    check(rig, trial)
    if model is None:
        m = compiled(rig, inertials, trial, mu=mu, torsion=torsion, soft_mu=soft_mu, solref_t=solref_t, cad=cad)
    else:
        m = model
        m.body_pos[m.body("carriage").id] = placement(trial)[1]
    if m.neq or m.joint("object").type[0] != mj.mjtJoint.mjJNT_FREE:
        raise ValueError("Requires an unconstrained free object")
    m.opt.timestep = dt
    if unpowered:
        m.opt.disableactuator = 1   # Group 0 only. The external stage still moves.
    d = mj.MjData(m)
    joints, digits = rig.sk.JOINTS, rig.sk.DIGITS
    pre, grip = np.deg2rad(np.ravel(trial.pre)), np.deg2rad(np.ravel(trial.grip))
    hand_q = np.array([m.joint(j).qposadr[0] for j in joints])
    hand_v = np.array([m.joint(j).dofadr[0] for j in joints])
    d.qpos[hand_q] = pre     # Initial condition. All further motion is integrated.
    n = round(END / dt)
    t = np.arange(n) * dt
    close_f = _ramp(t, CLOSE, PRELOAD)
    if release:
        close_f = close_f * (1.0 - _ramp(t, RELEASE_START, RELEASE_END))
    targets = pre + close_f[:, None] * (grip - pre)
    controls = np.column_stack((targets, -APPROACH * _ramp(t, START, CLOSE), LIFT * _ramp(t, RAISE, HOLD)))
    gravity = m.opt.gravity.copy()
    sway = _shake(t, shake)
    palm, obj, object_geom = m.body("palm").id, m.body("object").id, m.geom("object").id
    supports = {m.geom("table").id} | ({m.geom("stand").id} if trial.stand_mm else set())
    groups = (*digits, "palm")
    group_idx = {i: groups.index(m.body(m.geom_bodyid[i]).name.split("_")[0])
                 for i in range(m.ngeom) if i not in supports and i != object_geom}
    mj.mj_forward(m, d)
    gap = min(mj.mj_geomDistance(m, d, i, object_geom, 0.3, None) for i in group_idx
              if ((m.geom_contype[i] & m.geom_conaffinity[object_geom])
                  or (m.geom_contype[object_geom] & m.geom_conaffinity[i])))
    initial_self_depth = max((max(0., -c.dist) for c in d.contact
                              if c.geom1 not in supports and c.geom2 not in supports
                              and object_geom not in (c.geom1, c.geom2)), default=0.)
    q, speed, torque = [np.empty((n, 20)) for _ in range(3)]
    wrist, center, rotation = np.empty((n, 3)), np.empty((n, 3)), np.empty((n, 4))
    normal = np.zeros((n, len(groups)))
    supported, table_touch, self_depth, object_depth, hand_up = np.zeros((5, n))
    force, touches, self_pairs, brushed = np.zeros(6), [], {}, {}
    every_40ms = round(0.04 / dt)
    reactions = Reactions(m) if measure_loads else None
    loads = np.empty((n, 20, 3)) if measure_loads else None
    for i, ctrl in enumerate(controls):
        d.ctrl[:] = ctrl
        m.opt.gravity[:] = gravity - sway[i]
        # mj_step leaves forward quantities at the *start* of the interval.
        q[i], speed[i] = d.qpos[hand_q], d.qvel[hand_v]
        mj.mj_step(m, d)
        wrist[i], center[i], rotation[i] = d.xpos[palm], d.xpos[obj], d.xquat[obj]
        torque[i] = d.actuator_force[:m.nu - 2]
        if give_up and t[i] >= HOLD and center[i, 2] - center[0, 2] < LIFT / 2:
            m.opt.gravity[:] = gravity
            raise Dropped(round(float((center[:i, 2] - center[0, 2]).max() / MM), 3))
        if measure_loads:
            loads[i] = reactions(m, d)
        for k, c in enumerate(d.contact):
            a, b = c.geom1, c.geom2
            if a == object_geom or b == object_geom:
                other = b if a == object_geom else a
                mj.mj_contactForce(m, d, k, force)
                if other in supports:
                    supported[i] += force[0]
                    continue
                normal[i, group_idx[other]] += force[0]
                object_depth[i] = max(object_depth[i], -c.dist)
                # Contact axes point from geom 1 to geom 2. Turn them outward
                # from the hand, and the patch into the owning link.
                frame = c.frame.reshape(3, 3) * (1 if b == object_geom else -1)
                hand_up[i] += frame[:, 2] @ force[:3]
                if i % every_40ms == 0 and force[0] > 1e-4:
                    link = m.geom_bodyid[other]
                    local = d.xmat[link].reshape(3, 3).T
                    touches.append((t[i], m.geom(other).name, m.body(link).name, force[0],
                                    local @ (c.pos - d.xpos[link]) / MM, local @ frame[0],
                                    float(np.linalg.norm(force[1:3]) / force[0])))
            elif a in supports or b in supports:
                table_touch[i] = 1
                brushed.setdefault(m.geom(b if a in supports else a).name, round(float(t[i]), 3))
            else:
                self_depth[i] = max(self_depth[i], -c.dist)
                pair = tuple(sorted((m.geom(a).name, m.geom(b).name)))
                self_pairs[pair] = max(self_pairs.get(pair, 0.), -c.dist / MM)
    m.opt.gravity[:] = gravity
    if np.any(d.warning.number) or not np.isclose(d.time, END, atol=dt):
        raise RuntimeError(f"{trial.name}: MuJoCo warning or reset {d.warning.number}")
    return dict(t=t, q=q, speed=speed, torque=torque, wrist=wrist, center=center, rotation=rotation, normal=normal,
                supported=supported, table_touch=table_touch, self_depth=self_depth, object_depth=object_depth,
                start_gap=gap, initial_self_depth=initial_self_depth, hand_up=hand_up, palm_quat=d.xquat[palm].copy(),
                touches=touches, self_pairs=self_pairs, brushed=brushed, loads=loads)


def patches(v):
    """Force-weighted mean contact per hand geometry over the hold."""
    frames, rows = {x[0] for x in v["touches"] if x[0] >= HOLD}, {}
    for t, geom, link, f, point, outward, _ in v["touches"]:
        if t >= HOLD:
            row = rows.setdefault((geom, link), np.zeros(7))
            row += np.r_[f, f * point, f * outward]
    return [dict(geom=g, link=link, mean_N=round(row[0] / len(frames), 4), point_mm=(row[1:4] / row[0]).round(3).tolist(),
                 outward=(row[4:] / row[0]).round(4).tolist())
            for (g, link), row in sorted(rows.items()) if row[0] / len(frames) >= 0.01]


def shifted(trial, *, up=0., along=0., depth=0.):
    """Same commands with the object misplaced, mm along world up, the fingers or away from the palm."""
    center = np.array(trial.center_mm, float)
    center[1 if trial.across else 0] += along
    center[0 if trial.across else 1] -= up      # +X or +Y of the palm points down.
    center[2] -= depth
    return replace(trial, center_mm=tuple(center.tolist()))
