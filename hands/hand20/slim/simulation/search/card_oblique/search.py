"""Top/oblique wrist-orientation strategy for the standing 10x24x90 mm card (separate from lateral key pinch).

Re-orients ONLY the whole hand's world orientation (`R_world_from_palm`) and 45 mm linear approach
axis (`approach_axis_world`, descending from above / oblique top-side) so two opposing distal soft
pulps (`plate_index_dip_cup` [+ `plate_middle_dip_cup`] vs `thumb_ip_pad`) meet the thin card faces
horizontally (`dZ = Z_thumb - Z_index = 0.0 mm`, zero vertical tipping couple).

Preserves untouched:
  - Standing card (`10x24x90 mm`, `32 g`, `stand_mm=0`, freejoint on table `z=0`)
  - Gravity (`-9.81 Z`), torque cap (`0.21 N*m`), calibrated friction (`mu=0.25`), timing envelope
    (`START=0.20, CLOSE=0.75, PRELOAD=1.50, RAISE=1.80, HOLD=2.55, END=4.55`), `45 mm` free linear
    approach, `60 mm` lift, and all `1000 Hz` `whole_pickup` + `score.score` criteria.
  - Explicitly isolated from baseline `across=False` lateral results (never mixed).

    OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 NUMEXPR_NUM_THREADS=1 \
    nice -n 15 python -m slim.simulation.search.card_oblique.search \
      --plate-manifest <mechanical/manifest.json> \
      --robust93-json <robust_select_summary.json> \
      --jobs 2 --out <out_dir> --scratch <scratch_dir>
"""
from __future__ import annotations

import argparse
from collections import defaultdict
from concurrent.futures import ProcessPoolExecutor
import csv
from dataclasses import dataclass, replace
from hashlib import sha256
import json
from pathlib import Path
from time import monotonic
from xml.etree import ElementTree as ET

import fcl
import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from simulation.model import quat, vec, xml
from ... import audit as audits, grasp, inertia, model as models, replay, rig as rigs, score
from ...comparative import clean_grasp_verdict
from ...grasp import (
    APPROACH, CLOSE, END, HOLD, LIFT, PRELOAD, RAISE, RELEASE_END, RELEASE_START, START,
    Trial, _ramp, dump,
)
from ...rig import CONTACT, MM, SERVO
from ...tips_only.compare import classify_tips_only_verdict
from ...trial_replay.recorder import _validate_manifest_header, phase_at
from ...trial_replay.whole_pickup import StepContactAccumulator, evaluate_whole_pickup
from ..geometry import object_fcl
from ..robustness import build_reference_loom_fcl


@dataclass(frozen=True)
class ObliqueSpec:
    """Explicit world wrist orientation + 45 mm free approach axis + grab height on standing card."""
    name: str
    trial: Trial
    r_world_from_palm: tuple  # 3x3 nested tuples
    approach_axis_world: tuple  # unit 3-vector pointing AWAY from card (approach moves along -axis)
    wrist_arrived_world_mm: tuple  # palm origin in world mm after 45 mm approach
    tilt_deg: float
    z_grab_mm: float


# Predeclared training offsets (in world mm on the free card / wrist relative placement)
TRAIN_WORLD_2MM: tuple[tuple[str, tuple[float, float, float]], ...] = (
    ("x_-2mm", (-2.0, 0.0, 0.0)),
    ("x_+2mm", (2.0, 0.0, 0.0)),
    ("y_-2mm", (0.0, -2.0, 0.0)),
    ("y_+2mm", (0.0, 2.0, 0.0)),
    ("z_-2mm", (0.0, 0.0, -2.0)),
    ("z_+2mm", (0.0, 0.0, 2.0)),
)

# Brand-new disjoint held-out oblique world offsets (NEVER seen during training)
HELD_OUT_WORLD: tuple[tuple[str, tuple[float, float, float]], ...] = (
    ("ho_x+1.5_y+1.5", (1.5, 1.5, 0.0)),
    ("ho_x-1.5_y+1.5", (-1.5, 1.5, 0.0)),
    ("ho_x+1.5_z-1.5", (1.5, 0.0, -1.5)),
    ("ho_y-1.5_z-1.5", (0.0, -1.5, -1.5)),
    ("ho_x-1.5_y-1.5_z+1.0", (-1.5, -1.5, 1.0)),
    ("ho_x+1.0_y-1.5_z+1.5", (1.0, -1.5, 1.5)),
)


def compute_level_wrist_orientation(
    p_ix_palm: np.ndarray,
    p_th_palm: np.ndarray,
    *,
    tilt_deg: float = 0.0,
) -> tuple[np.ndarray, np.ndarray]:
    """Compute exact orthogonal R_world_from_palm aligning (p_ix - p_th) -> world +X (zero dZ couple)
    and palm-to-tip axis -> world -Z (or oblique top-side by tilt_deg around world X)."""
    u_pinch = p_ix_palm - p_th_palm
    u_pinch = u_pinch / np.linalg.norm(u_pinch)
    # Palm-to-midpoint direction points from wrist (0,0,0) toward fingertips
    mid = 0.5 * (p_ix_palm + p_th_palm)
    u_down = mid - np.dot(mid, u_pinch) * u_pinch
    u_down = u_down / np.linalg.norm(u_down)
    # Ensure right-handed basis in palm frame: [u_pinch, u_side, -u_down] -> world [X, Y, Z]
    u_up = -u_down
    u_side = np.cross(u_up, u_pinch)
    u_side = u_side / np.linalg.norm(u_side)
    # R_base maps u_pinch -> +X, u_side -> +Y, u_up -> +Z (so fingertips point straight down -Z)
    R_base = np.vstack((u_pinch, u_side, u_up))
    if abs(tilt_deg) > 1e-6:
        R_tilt = Rotation.from_euler("x", tilt_deg, degrees=True).as_matrix()
        R = R_tilt @ R_base
    else:
        R = R_base
    # Approach axis points from card toward wrist start (world +Z tilted by tilt_deg)
    app_axis = R @ u_up
    app_axis = app_axis / np.linalg.norm(app_axis)
    return R, app_axis


def _rows_allowed(rig, vec20: np.ndarray) -> tuple:
    ok = np.rad2deg(rig.allowed(np.deg2rad(vec20))).reshape(5, 4).round(3).tolist()
    return tuple(tuple(r) for r in ok)


def _trial_from_dict(d: dict) -> Trial:
    def _tup(v):
        return tuple(_tup(x) for x in v) if isinstance(v, list) else v
    return Trial(**{k: _tup(v) for k, v in d.items()})


def spec_fingerprint(spec: ObliqueSpec) -> str:
    payload = json.dumps(dict(
        trial=dump(spec.trial),
        r=np.asarray(spec.r_world_from_palm).round(6).tolist(),
        app=np.asarray(spec.approach_axis_world).round(6).tolist(),
        w=np.asarray(spec.wrist_arrived_world_mm).round(3).tolist(),
    ), sort_keys=True, separators=(",", ":")).encode()
    return sha256(payload).hexdigest()


def generate_oblique_candidates(rig, solids: audits.Solids, bare_rob_sphere: Trial) -> list[ObliqueSpec]:
    """Generate physics-grounded top-down / oblique distal-pulp candidates for the 10x24x90 mm standing card."""
    b_pre = np.ravel(bare_rob_sphere.pre).astype(float)
    b_grip = np.ravel(bare_rob_sphere.grip).astype(float)
    c_ix = solids.mesh["plate_index_dip_cup"].centroid
    c_md = solids.mesh["plate_middle_dip_cup"].centroid
    c_th = solids.mesh["thumb_ip_pad"].centroid

    # Standing card target: exact unmodified lateral card (size_mm=(5, 12, 45), mass=32g, stand_mm=0)
    card_template = Trial(
        name="lateral",
        shape="box",
        size_mm=(5.0, 12.0, 45.0),
        mass_g=32.0,
        center_mm=(0.0, 0.0, 0.0),
        pre=bare_rob_sphere.pre,
        grip=bare_rob_sphere.grip,
        digits=("index", "middle", "thumb"),
        across=False,
        stand_mm=0.0,
        geometry_id=rig.geometry_id(),
    )

    specs: list[ObliqueSpec] = []
    # Two pulp-opposition families closed into the actual 10 mm card squeeze band (surface_gap ~0..7 mm):
    # 1) 3-digit tripod (index + middle soft cups vs thumb_ip_pad)
    # 2) 2-digit index + thumb distal pinch (middle tucked back)
    # Keep wide-open pre pose from bare_rob_sphere (>30 mm aperture) for clean 45 mm top/oblique straddle.
    for family, use_mid, tighten_deg in (
        ("tripod_t24", True, 24.0),
        ("tripod_t28", True, 28.0),
        ("tripod_t32", True, 32.0),
        ("pinch2_t24", False, 24.0),
        ("pinch2_t28", False, 28.0),
        ("pinch2_t32", False, 32.0),
    ):
        grip = b_grip.copy()
        pre = b_pre.copy()
        for idx in (1, 2):
            grip[idx] += 0.5 * tighten_deg
        grip[3] += 0.4 * tighten_deg
        if use_mid:
            for idx in (5, 6):
                grip[idx] += 0.5 * tighten_deg
            grip[7] += 0.4 * tighten_deg
        else:
            # Tuck middle out of the way for 2-digit pinch
            grip[5], grip[6], grip[7] = 15.0, 20.0, 10.0
            pre[5], pre[6], pre[7] = 15.0, 20.0, 10.0
        # Open thumb pre wide for clean top-down straddle
        pre[16] = max(0.0, grip[16] - 8.0)
        pre[17] = grip[17] + 6.0

        pre_rows = _rows_allowed(rig, pre)
        grip_rows = _rows_allowed(rig, grip)
        digits = ("index", "middle", "thumb") if use_mid else ("index", "thumb")
        tr = replace(card_template, pre=pre_rows, grip=grip_rows, digits=digits)
        try:
            grasp.check(rig, tr)
        except ValueError:
            continue

        fg = rig.sk.frames(rig.named(np.ravel(grip_rows)))
        p_ix = fg["index_dip"][:3, :3] @ c_ix + fg["index_dip"][:3, 3]
        p_th = fg["thumb_ip"][:3, :3] @ c_th + fg["thumb_ip"][:3, 3]
        if use_mid:
            p_md = fg["middle_dip"][:3, :3] @ c_md + fg["middle_dip"][:3, 3]
            p_opp = 0.5 * (p_ix + p_md)
        else:
            p_opp = p_ix
        mid_palm = 0.5 * (p_opp + p_th)

        for tilt_deg in (0.0, 15.0, 30.0):
            R, app_axis = compute_level_wrist_orientation(p_opp, p_th, tilt_deg=tilt_deg)
            for z_grab in (74.0,):
                # Arrived palm position in world mm so mid_palm lands at [0, 0, z_grab]
                wrist_arr = np.array([0.0, 0.0, z_grab]) - R @ mid_palm
                specs.append(ObliqueSpec(
                    name=f"{family}_tilt{int(tilt_deg)}_z{int(z_grab)}",
                    trial=tr,
                    r_world_from_palm=tuple(tuple(float(v) for v in row) for row in R),
                    approach_axis_world=tuple(float(v) for v in app_axis),
                    wrist_arrived_world_mm=tuple(round(float(v), 3) for v in wrist_arr),
                    tilt_deg=tilt_deg,
                    z_grab_mm=z_grab,
                ))
    return specs


def screen_oblique_entry_fcl(rig, data: dict, solids: audits.Solids, spec: ObliqueSpec) -> dict:
    """Stage-1 pure FK/FCL/loom entry check BEFORE any MuJoCo physics."""
    ref_names, ref_bodies, ref_bvhs, ref_radii = build_reference_loom_fcl(data)
    neutral_frames = rig.sk.frames()
    solids.place(neutral_frames)
    mated_solids = solids.meeting()

    R = np.asarray(spec.r_world_from_palm, dtype=float)
    app_axis = np.asarray(spec.approach_axis_world, dtype=float)
    w_arr = np.asarray(spec.wrist_arrived_world_mm, dtype=float)
    card_w = np.array([0.0, 0.0, 45.0])  # standing 10x24x90 mm card center on table z=0
    card_fcl = object_fcl(spec.trial)
    req = fcl.DistanceRequest(enable_nearest_points=False)

    # 1. Cross-link self-clashes & warnings along pre -> grip
    pre = np.ravel(spec.trial.pre).astype(float)
    grip = np.ravel(spec.trial.grip).astype(float)
    max_self_clashes = 0
    for f in (0.0, 0.5, 1.0):
        qf = (1.0 - f) * pre + f * grip
        solids.place(rig.sk.frames(rig.named(qf)))
        max_self_clashes = max(max_self_clashes, len(solids.meeting() - mated_solids))

    # 2. Check 45 mm linear approach at pre pose (slide = 45, 22.5, 0 mm) against card AND table (z>=0)
    frames_pre = rig.sk.frames(rig.named(pre))
    solids.place(frames_pre)
    min_app_card_mm = float("inf")
    min_table_z_mm = float("inf")
    for s_mm in (45.0, 22.5, 0.0):
        w_s = w_arr + s_mm * app_axis
        # Card in palm frame at wrist pose (R, w_s)
        x_card_palm = R.T @ (card_w - w_s)
        obj = fcl.CollisionObject(card_fcl, fcl.Transform(R.T, x_card_palm))
        for i, name in enumerate(solids.names):
            res = fcl.DistanceResult()
            d = float(fcl.distance(solids.bvh[name], obj, req, res))
            if d < min_app_card_mm:
                min_app_card_mm = d
        # Lowest solid Z in world frame at arrived pre pose
        if s_mm == 0.0:
            for name in solids.names:
                tf = frames_pre[solids.parts[name]]
                # Fast bounding-box check
                pts = solids.mesh[name].bounds
                corners = np.array([[pts[ix, 0], pts[iy, 1], pts[iz, 2]]
                                    for ix in (0, 1) for iy in (0, 1) for iz in (0, 1)])
                cw = (corners @ tf[:3, :3].T + tf[:3, 3]) @ R.T + w_s
                min_table_z_mm = min(min_table_z_mm, float(cw[:, 2].min()))

    # 3. Reference 55-part wire/loom clearance at arrived grip pose
    frames_grip = rig.sk.frames(rig.named(grip))
    x_card_grip = R.T @ (card_w - w_arr)
    obj_grip = fcl.CollisionObject(card_fcl, fcl.Transform(R.T, x_card_grip))
    min_loom_mm = float("inf")
    nearest_loom = ""
    for rn in ref_names:
        tf = frames_grip[ref_bodies[rn]]
        ref_bvhs[rn].setTransform(fcl.Transform(tf[:3, :3], tf[:3, 3]))
        res = fcl.DistanceResult()
        d = float(fcl.distance(ref_bvhs[rn], obj_grip, req, res))
        if d < min_loom_mm:
            min_loom_mm, nearest_loom = d, rn

    # 4. World vertical couple dZ at grip
    p_ix = R @ (frames_grip["index_dip"][:3, :3] @ solids.mesh["plate_index_dip_cup"].centroid + frames_grip["index_dip"][:3, 3])
    p_th = R @ (frames_grip["thumb_ip"][:3, :3] @ solids.mesh["thumb_ip_pad"].centroid + frames_grip["thumb_ip"][:3, 3])
    dz_mm = float(p_th[2] - p_ix[2])

    passed = (max_self_clashes == 0 and min_app_card_mm >= 2.0 and min_table_z_mm >= 3.0 and min_loom_mm >= 1.0)
    return dict(
        candidate=spec.name, passed=passed, tilt_deg=spec.tilt_deg, z_grab_mm=spec.z_grab_mm,
        self_clashes=max_self_clashes, approach_min_card_mm=round(min_app_card_mm, 3),
        min_table_z_mm=round(min_table_z_mm, 2), min_loom_mm=round(min_loom_mm, 3),
        nearest_loom=nearest_loom, pad_dZ_mm=round(dz_mm, 2),
    )


def build_oblique_scene(rig, inertials, spec: ObliqueSpec, *, world_offset_mm=(0.0, 0.0, 0.0), mu=None, cad=None):
    """Exact same MuJoCo scene as grasp.scene(), differing ONLY in explicit world wrist orientation & approach axis."""
    tree = models.hand(rig, inertials, keyframes=False)
    world, actuators = tree.find("worldbody"), tree.find("actuator")
    mu = CONTACT["sliding_friction"] if mu is None else mu
    surface = tree.find("default/geom")
    surface.set("friction", vec([mu, 0.0, 0.0]))
    surface.set("condim", "3")

    R = np.asarray(spec.r_world_from_palm, dtype=float)
    app_axis = np.asarray(spec.approach_axis_world, dtype=float)
    w_arr = (np.asarray(spec.wrist_arrived_world_mm, dtype=float) - np.asarray(world_offset_mm, dtype=float)) * MM
    start = w_arr + APPROACH * app_axis

    palm = world.find("body")
    world.remove(palm)
    stage = ET.SubElement(world, "body", name="carriage", pos=vec(start))
    ET.SubElement(stage, "inertial", mass="0.2", pos="0 0 0", diaginertia="0.0002 0.0002 0.0002")
    for name, direction in (("stage_x", [1, 0, 0]), ("stage_y", [0, 1, 0]), ("stage_z", [0, 0, 1])):
        ET.SubElement(stage, "joint", name=name, type="slide", axis=vec(direction))
        ET.SubElement(actuators, "position", name=name, group="1", joint=name, kp="25000", kv="300",
                      forcerange="-50 50", ctrlrange="-0.08 0.08")
    palm.set("quat", quat(R))
    stage.append(palm)

    support = dict(contype="1", conaffinity=str(models.every(rig)), friction="0.65 0 0", condim="3",
                   rgba="0.65 0.66 0.66 1")
    ET.SubElement(world, "geom", name="table", type="plane", size="0.35 0.35 0.01", **support)
    # Exact unmodified standing 10x24x90 mm card on table z=0
    body = ET.SubElement(world, "body", name="object", pos=vec([0.0, 0.0, 45.0 * MM]))
    ET.SubElement(body, "freejoint", name="object")
    ET.SubElement(body, "geom", name="object", type="box", size=vec(np.array(spec.trial.size_mm) * MM),
                  mass=vec(spec.trial.mass_g / 1000.0), contype="1", conaffinity=str(models.every(rig)),
                  rgba="0.94 0.52 0.18 1")
    if cad is not None:
        cad(tree)
    return tree


def simulate_oblique(
    rig, inertials, data, spec: ObliqueSpec, *, cad, solids: audits.Solids,
    world_offset_mm=(0.0, 0.0, 0.0), unpowered: bool = False, release: bool = False,
    mu=None, dt: float = 0.001, case_label: str = "nominal", record_frames: bool = False, fps: int = 30,
) -> tuple[dict, dict, dict | None]:
    """Run unmodified MuJoCo physics on the oblique-entry scene with full 1000 Hz whole_pickup audit."""
    grasp.check(rig, spec.trial)
    m = mj.MjModel.from_xml_string(xml(build_oblique_scene(rig, inertials, spec, world_offset_mm=world_offset_mm, mu=mu, cad=cad)))
    m.opt.timestep = dt
    if unpowered:
        m.opt.disableactuator = 1
    d = mj.MjData(m)
    joints, digits = rig.sk.JOINTS, rig.sk.DIGITS
    pre, grip = np.deg2rad(np.ravel(spec.trial.pre)), np.deg2rad(np.ravel(spec.trial.grip))
    hand_q = np.array([m.joint(j).qposadr[0] for j in joints])
    hand_v = np.array([m.joint(j).dofadr[0] for j in joints])
    d.qpos[hand_q] = pre
    n = round(END / dt)
    t = np.arange(n) * dt
    close_f = _ramp(t, CLOSE, PRELOAD)
    if release:
        close_f = close_f * (1.0 - _ramp(t, RELEASE_START, RELEASE_END))
    targets = pre + close_f[:, None] * (grip - pre)
    app_axis = np.asarray(spec.approach_axis_world, dtype=float)
    stage_xyz = (
        -APPROACH * _ramp(t, START, CLOSE)[:, None] * app_axis[None, :]
        + LIFT * _ramp(t, RAISE, HOLD)[:, None] * np.array([[0.0, 0.0, 1.0]])
    )
    controls = np.column_stack((targets, stage_xyz))
    palm, obj, object_geom = m.body("palm").id, m.body("object").id, m.geom("object").id
    supports = {m.geom("table").id}
    groups = (*digits, "palm")
    group_idx = {i: groups.index(m.body(m.geom_bodyid[i]).name.split("_")[0])
                 for i in range(m.ngeom) if i not in supports and i != object_geom}
    part_materials = {p["name"]: str(p.get("material") or "") for p in data["parts"]}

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
    stride = max(1, round((1.0 / fps) / dt))
    capture_steps = (set(range(0, n, stride)) | {n - 1}) if record_frames else set()
    acc = StepContactAccumulator(dt, release=release)
    raw_frames = []

    for i, ctrl in enumerate(controls):
        d.ctrl[:] = ctrl
        q[i], speed[i] = d.qpos[hand_q], d.qvel[hand_v]
        mj.mj_step(m, d)
        wrist[i], center[i], rotation[i] = d.xpos[palm], d.xpos[obj], d.xquat[obj]
        torque[i] = d.actuator_force[:20]

        capture = i in capture_steps
        step_obj: dict[str, list] = {}
        step_fix: list[tuple[str, str, float, float]] = []
        step_self: list[tuple[str, str, str, str, float, float]] = []
        f_patches = defaultdict(lambda: dict(f=0.0, fric=np.zeros(3), depth=0.0, pos_w=np.zeros(3), body="")) if capture else None

        for k, c in enumerate(d.contact):
            a, b = c.geom1, c.geom2
            if a == object_geom or b == object_geom:
                other = b if a == object_geom else a
                mj.mj_contactForce(m, d, k, force)
                if other in supports:
                    supported[i] += force[0]
                    continue
                normal[i, group_idx[other]] += force[0]
                depth_mm = max(0.0, -float(c.dist) / MM)
                object_depth[i] = max(object_depth[i], -c.dist)
                sign = 1.0 if b == object_geom else -1.0
                frame = c.frame.reshape(3, 3) * sign
                hand_up[i] += frame[:, 2] @ force[:3]
                if i % every_40ms == 0 and force[0] > 1e-4:
                    link = m.geom_bodyid[other]
                    local = d.xmat[link].reshape(3, 3).T
                    touches.append((t[i], m.geom(other).name, m.body(link).name, force[0],
                                    local @ (c.pos - d.xpos[link]) / MM, local @ frame[0],
                                    float(np.linalg.norm(force[1:3]) / force[0])))
                if force[0] > 1e-4:
                    gname = m.geom(other).name
                    part_name = audits.part_of(gname) if gname.startswith("cad_") else gname
                    link = m.geom_bodyid[other]
                    bname = m.body(link).name
                    mat = part_materials.get(part_name, "")
                    bucket = audits.classify_contact_part(part_name, mat)
                    cur = step_obj.get(part_name)
                    if cur is None:
                        step_obj[part_name] = [bname, mat, bucket, float(force[0]), depth_mm]
                    else:
                        cur[3] += float(force[0])
                        if depth_mm > cur[4]:
                            cur[4] = depth_mm
                    if capture:
                        rec = f_patches[part_name]
                        rec["f"] += float(force[0])
                        rec["fric"] += force[1] * frame[1] + force[2] * frame[2]
                        rec["depth"] = max(rec["depth"], depth_mm)
                        rec["pos_w"] += float(force[0]) * (c.pos / MM)
                        rec["body"] = bname
            elif a in supports or b in supports:
                table_touch[i] = 1
                hand_id = b if a in supports else a
                fix_id = a if a in supports else b
                hname, fname = m.geom(hand_id).name, m.geom(fix_id).name
                brushed.setdefault(hname, round(float(t[i]), 3))
                mj.mj_contactForce(m, d, k, force)
                step_fix.append((hname, fname, float(force[0]), max(0.0, -float(c.dist) / MM)))
            else:
                depth_mm = max(0.0, -float(c.dist) / MM)
                self_depth[i] = max(self_depth[i], -c.dist)
                ga, gb = m.geom(a).name, m.geom(b).name
                ba, bb = m.body(m.geom_bodyid[a]).name, m.body(m.geom_bodyid[b]).name
                pair = tuple(sorted((ga, gb)))
                self_pairs[pair] = max(self_pairs.get(pair, 0.), depth_mm)
                mj.mj_contactForce(m, d, k, force)
                step_self.append((ga, gb, ba, bb, float(force[0]), depth_mm))

        acc.record_step(float(t[i]), {k: tuple(val) for k, val in step_obj.items()}, step_fix, step_self)
        if capture:
            total_f = sum(r["f"] for r in f_patches.values())
            c_out = [
                dict(
                    part=pname, body=rec["body"], material=part_materials.get(pname, ""),
                    bucket=audits.classify_contact_part(pname, part_materials.get(pname, "")),
                    normal_N=round(rec["f"], 4),
                    friction_world_N=[round(float(x), 4) for x in rec["fric"]],
                    max_depth_mm=round(rec["depth"], 4),
                    load_fraction=round(rec["f"] / total_f, 4) if total_f > 1e-9 else 0.0,
                    pos_world_mm=[round(float(x), 3) for x in (rec["pos_w"] / rec["f"])],
                )
                for pname, rec in sorted(f_patches.items())
            ]
            raw_frames.append(dict(
                step=int(i), t_s=round(float(t[i]), 4), phase=phase_at(float(t[i]), release=release),
                q_deg=[round(float(x), 3) for x in np.rad2deg(q[i])],
                palm_pos_mm=[round(float(x / MM), 3) for x in wrist[i]],
                palm_quat_wxyz=[round(float(x), 6) for x in d.xquat[palm]],
                object_pos_mm=[round(float(x / MM), 3) for x in center[i]],
                object_quat_wxyz=[round(float(x), 6) for x in rotation[i]],
                support_N=round(float(supported[i]), 4), contacts=c_out,
            ))

    if np.any(d.warning.number) or not np.isclose(d.time, END, atol=dt):
        raise RuntimeError(f"{spec.name}: MuJoCo warning or reset {d.warning.number}")
    v = dict(
        t=t, q=q, speed=speed, torque=torque, wrist=wrist, center=center, rotation=rotation, normal=normal,
        supported=supported, table_touch=table_touch, self_depth=self_depth, object_depth=object_depth,
        start_gap=gap, initial_self_depth=initial_self_depth, hand_up=hand_up, palm_quat=d.xquat[palm].copy(),
        touches=touches, self_pairs=self_pairs, brushed=brushed, loads=None,
    )
    sc = score.score(rig, spec.trial, case_label, v)
    ta = audits.audit(rig, solids, spec.trial, v, samples=12)
    hc = clean_grasp_verdict(sc, ta)
    ht = classify_tips_only_verdict(sc, ta)
    wp = evaluate_whole_pickup(v, acc, sc, hc, ht, ta["path"], release=release)
    return sc, wp, (dict(frames=raw_frames) if record_frames else None)


_W = {}


def _init_worker(mp_str: str):
    rig = rigs.load("slim")
    data = inertia.read_manifest(rig, Path(mp_str), provisional=False)
    inert = inertia.resolve(rig, data)
    solids = audits.Solids(data)
    cad = replay.contacts(rig, replay.pieces(data, "slab"))
    _W.update(rig=rig, data=data, inert=inert, solids=solids, cad=cad)


def _eval_one(task: tuple) -> dict:
    spec_dict, split, cname, off_mm, kw = task
    spec = ObliqueSpec(
        name=spec_dict["name"],
        trial=_trial_from_dict(spec_dict["trial"]),
        r_world_from_palm=tuple(tuple(r) for r in spec_dict["r_world_from_palm"]),
        approach_axis_world=tuple(spec_dict["approach_axis_world"]),
        wrist_arrived_world_mm=tuple(spec_dict["wrist_arrived_world_mm"]),
        tilt_deg=spec_dict["tilt_deg"],
        z_grab_mm=spec_dict["z_grab_mm"],
    )
    sc, wp, _ = simulate_oblique(
        _W["rig"], _W["inert"], _W["data"], spec, cad=_W["cad"], solids=_W["solids"],
        world_offset_mm=off_mm, case_label=cname, **kw,
    )
    b = wp["full_sequence_contacts"]["buckets"]
    return dict(
        candidate=spec.name, split=split, case=cname,
        sim_retained=bool(sc["retained"]),
        whole_pickup_class=wp["whole_pickup_class"],
        clean_whole_pickup_full_soft=bool(wp["clean_whole_pickup_full_soft"]),
        no_go_reasons="; ".join(wp["no_go_reasons"]),
        end_lift_mm=sc["end_lift_mm"], max_slip_mm=sc["max_slip_mm"],
        max_rotation_deg=sc["max_rotation_deg"], peak_torque_Nm=sc["peak_torque_Nm"],
        end_normal_N=sc["end_normal_N"],
        prelift_rot_deg=wp["prelift_kinematics"]["prelift_max_rotation_deg"],
        prelift_disp_mm=wp["prelift_kinematics"]["prelift_max_displacement_mm"],
        support_lost_first_s=wp["prelift_kinematics"]["support_lost_first_s"],
        soft_impulse_frac=b.get("soft_elastomer_pad", {}).get("impulse_fraction", 0.0),
        hood_peak_N=b.get("clearance_hood", {}).get("peak_normal_N", 0.0),
        stator_peak_N=b.get("backing_or_hardware", {}).get("peak_normal_N", 0.0),
        nail_peak_N=b.get("nail", {}).get("peak_normal_N", 0.0),
        metal_peak_N=b.get("other_hard_part", {}).get("peak_normal_N", 0.0),
        fixture_hits=len(wp["full_sequence_contacts"]["hand_fixture_contacts"]),
    )


def _spec_to_dict(s: ObliqueSpec) -> dict:
    return dict(
        name=s.name, trial=dump(s.trial),
        r_world_from_palm=[list(r) for r in s.r_world_from_palm],
        approach_axis_world=list(s.approach_axis_world),
        wrist_arrived_world_mm=list(s.wrist_arrived_world_mm),
        tilt_deg=s.tilt_deg, z_grab_mm=s.z_grab_mm,
    )


def _write_csv(path: Path, rows: list[dict]):
    if not rows:
        return
    with path.open("w", newline="") as f:
        w = csv.DictWriter(f, list(rows[0].keys()), lineterminator="\n")
        w.writeheader()
        w.writerows(rows)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--plate-manifest", type=Path, required=True)
    p.add_argument("--robust93-json", type=Path, required=True)
    p.add_argument("--jobs", type=int, default=2)
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--scratch", type=Path, required=True)
    args = p.parse_args()

    jobs = max(1, min(2, args.jobs))
    t0 = monotonic()
    rig = rigs.load("slim")
    data = inertia.read_manifest(rig, args.plate_manifest, provisional=False)
    minfo = _validate_manifest_header(args.plate_manifest, data)
    solids = audits.Solids(data)
    bare_rob = _trial_from_dict(json.loads(args.robust93_json.read_text())["selected_trial"])

    args.out.mkdir(parents=True, exist_ok=True)
    args.scratch.mkdir(parents=True, exist_ok=True)

    # Stage 1: Pure FK/FCL/loom entry screen BEFORE any MuJoCo physics
    specs = generate_oblique_candidates(rig, solids, bare_rob)
    s1_rows, survivors = [], []
    for sp in specs:
        sr = screen_oblique_entry_fcl(rig, data, solids, sp)
        s1_rows.append(sr)
        if sr["passed"]:
            survivors.append((sp, sr))
    _write_csv(args.out / "stage1_oblique_fcl_screen.csv", s1_rows)
    print(f"Stage 1 FK/FCL/Loom Entry: {len(survivors)}/{len(specs)} passed", flush=True)
    if not survivors:
        raise SystemExit("No oblique entry candidates passed Stage-1 FK/FCL/Loom screening")

    spec_map = {sp.name: sp for sp, _ in survivors}
    sr_map = {sp.name: sr for sp, sr in survivors}

    with ProcessPoolExecutor(jobs, initializer=_init_worker, initargs=(str(args.plate_manifest),)) as pool:
        # Stage 2a: Nominal 1000 Hz evaluation on all Stage-1 survivors
        nom_tasks = [(_spec_to_dict(sp), "train_nominal", "nominal", (0.0, 0.0, 0.0), {}) for sp, _ in survivors]
        nom_res = list(pool.map(_eval_one, nom_tasks))

        def _rank(r):
            forb = r["hood_peak_N"] + r["stator_peak_N"] + r["nail_peak_N"] + r["metal_peak_N"]
            return (int(r["clean_whole_pickup_full_soft"]), int(r["sim_retained"]), -forb, -r["prelift_rot_deg"], -r["max_slip_mm"])
        nom_res.sort(key=_rank, reverse=True)
        n_clean = sum(r["clean_whole_pickup_full_soft"] for r in nom_res)
        print(f"Stage 2a Nominal: {n_clean}/{len(nom_res)} clean_whole_pickup_full_soft | top={nom_res[0]['candidate']} ({nom_res[0]['whole_pickup_class']}, lift={nom_res[0]['end_lift_mm']}mm, slip={nom_res[0]['max_slip_mm']}mm, pre_rot={nom_res[0]['prelift_rot_deg']}deg)", flush=True)

        # Stage 2b: Predeclared training (+/-2mm world offsets) on top 4 nominal candidates
        top_names = [r["candidate"] for r in nom_res[:4]]
        t2_tasks = [
            (_spec_to_dict(spec_map[nm]), "train_2mm", cname, off, {})
            for nm in top_names for cname, off in TRAIN_WORLD_2MM
        ]
        t2_res = list(pool.map(_eval_one, t2_tasks))

        nom_by = {r["candidate"]: r for r in nom_res}
        best_nm, best_key = None, None
        for nm in top_names:
            sub = [nom_by[nm]] + [r for r in t2_res if r["candidate"] == nm]
            n_soft = sum(r["clean_whole_pickup_full_soft"] for r in sub)
            n_ret = sum(r["sim_retained"] for r in sub)
            forb = sum(r["hood_peak_N"] + r["stator_peak_N"] + r["nail_peak_N"] + r["metal_peak_N"] for r in sub)
            slips = [r["max_slip_mm"] for r in sub if r["clean_whole_pickup_full_soft"]]
            m_slip = float(np.mean(slips)) if slips else 999.0
            key = (n_soft, n_ret, -forb, -m_slip)
            print(f"  [TRAIN] {nm:24s} clean_soft={n_soft}/7 ret={n_ret}/7 forb_N={forb:.2f} slip={m_slip:.2f}mm loom={sr_map[nm]['min_loom_mm']}mm", flush=True)
            if best_key is None or key > best_key:
                best_key, best_nm = key, nm

        # FREEZE winner + SHA-256 fingerprint before touching held-out
        w_spec = spec_map[best_nm]
        fp = spec_fingerprint(w_spec)
        print(f"FROZEN OBLIQUE WINNER: {best_nm} fp={fp[:16]} (train_clean_soft={best_key[0]}/7)", flush=True)

        # Stage 3: Disjoint held-out oblique world offsets + 4 mandatory controls + half_step
        ho_tasks = [(_spec_to_dict(w_spec), "held_out_oblique", cname, off, {}) for cname, off in HELD_OUT_WORLD]
        ho_res = list(pool.map(_eval_one, ho_tasks))
        ctrl_tasks = [
            (_spec_to_dict(replace(w_spec, trial=replace(w_spec.trial, grip=w_spec.trial.pre))), "control", "held_open", (0.0, 0.0, 0.0), {}),
            (_spec_to_dict(w_spec), "control", "unpowered", (0.0, 0.0, 0.0), dict(unpowered=True)),
            (_spec_to_dict(w_spec), "control", "release", (0.0, 0.0, 0.0), dict(release=True)),
            (_spec_to_dict(w_spec), "control", "slick_mu0.08", (0.0, 0.0, 0.0), dict(mu=CONTACT["slick_friction"])),
            (_spec_to_dict(w_spec), "control", "half_step", (0.0, 0.0, 0.0), dict(dt=0.0005)),
        ]
        ctrl_res = list(pool.map(_eval_one, ctrl_tasks))

    # Record 30 fps replay for the frozen winner
    inert = inertia.resolve(rig, data)
    cad = replay.contacts(rig, replay.pieces(data, "slab"))
    sc_w, wp_w, rec_w = simulate_oblique(
        rig, inert, data, w_spec, cad=cad, solids=solids, case_label=f"oblique_{best_nm}", record_frames=True, fps=30,
    )
    replay_path = args.out / "plate_master58_card_oblique_winner.replay.json"
    replay_doc = dict(
        schema="hand20.slim.card_oblique_replay.v0.1",
        qualification="historic_calibration_plate_master58_non_publishable_separate_strategy",
        publishable=False,
        strategy="top_or_oblique_distal_pulp_entry_separate_from_baseline_lateral",
        spec=_spec_to_dict(w_spec),
        verdict=dict(score=sc_w, whole_pickup=wp_w),
        frames=rec_w["frames"],
    )
    replay_path.write_text(json.dumps(replay_doc, indent=2, allow_nan=False) + "\n")
    replay_sha = sha256(replay_path.read_bytes()).hexdigest()

    _write_csv(args.out / "stage2_train_results.csv", nom_res + t2_res)
    _write_csv(args.out / "stage3_heldout_oblique.csv", ho_res)
    _write_csv(args.out / "stage3_controls.csv", ctrl_res)

    c_map = {r["case"]: r for r in ctrl_res}
    ctrls_ok = (
        not c_map["held_open"]["sim_retained"] and c_map["held_open"]["end_lift_mm"] < 5.0
        and not c_map["unpowered"]["sim_retained"] and c_map["unpowered"]["peak_torque_Nm"] == 0.0
        and not c_map["release"]["sim_retained"] and c_map["release"]["end_normal_N"] < 0.02 and c_map["release"]["end_lift_mm"] < 15.0
        and not c_map["slick_mu0.08"]["sim_retained"] and c_map["slick_mu0.08"]["end_lift_mm"] < 15.0
    )
    summary = dict(
        schema="hand20.slim.search.card_oblique.v0.1",
        qualification="historic_calibration_plate_master58_non_publishable_separate_strategy",
        publishable=False,
        wall_s=round(monotonic() - t0, 2),
        jobs=jobs,
        plate_manifest_sha256_16=minfo["manifest_sha256"][:16],
        geometry_id=rig.geometry_id(),
        stage1_passed=len(survivors),
        stage1_total=len(specs),
        frozen_winner=dict(
            candidate_id=best_nm,
            fingerprint_sha256=fp,
            spec=_spec_to_dict(w_spec),
            stage1_screen=sr_map[best_nm],
            train_clean_soft=best_key[0],
            train_total=7,
            held_out_clean_soft=sum(r["clean_whole_pickup_full_soft"] for r in ho_res),
            held_out_total=len(ho_res),
            half_step_clean_soft=bool(c_map["half_step"]["clean_whole_pickup_full_soft"]),
            controls_ok=ctrls_ok,
            replay_file=replay_path.name,
            replay_sha256=replay_sha,
        ),
    )
    (args.out / "card_oblique_summary.json").write_text(json.dumps(summary, indent=2, allow_nan=False) + "\n")
    print(f"OBLIQUE165 COMPLETE in {summary['wall_s']}s | winner={best_nm} train_soft={best_key[0]}/7 held_out_soft={summary['frozen_winner']['held_out_clean_soft']}/6 half_step={summary['frozen_winner']['half_step_clean_soft']} ctrls={ctrls_ok} loom={sr_map[best_nm]['min_loom_mm']}mm dZ={sr_map[best_nm]['pad_dZ_mm']}mm", flush=True)


if __name__ == "__main__":
    main()
