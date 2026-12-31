"""Mildly tilted wrist + coupled balanced early-close palmar sphere search (`ball191`, research-only).

Addresses the `v2` failure modes (`up_-2mm` losing index opposition, and `depth_+-2mm` dropping in HOLD):
  1) Mildly tilts wrist/carriage approach plane (`tilt_x_deg` around world X) so `plate_middle_dip_cup`
     clears the unchanged 95 mm stand cylinder while keeping the sphere dead-center (`du=0, da=0`) in
     the equatorial `index + middle + thumb` pocket.
  2) Coupled balanced early close (`early_power <= 1.0` applied equally to all 3 digits inside
     `[CLOSE=0.75, PRELOAD=1.50]`) to limit initial ball excursion without single-finger skew.

Preserves 100% unmodified:
  - Sphere (r=20 mm, 32 g), stand cylinder (r=16 mm, h=95 mm), table (z=0), gravity, mu=0.25, 0.21 N*m cap
  - Timing envelope (`START=0.20, CLOSE=0.75, PRELOAD=1.50, RAISE=1.80, HOLD=2.55, END=4.55`)
  - All `1000 Hz` `whole_pickup` + `score.score` gates, `thumb_cmc <= 60.0 deg` command AND actual
  - Predeclared 12-point symmetric non-axis-aligned sealed held-out set (`SEALED_HELD_OUT_12_BALL191`)
    evaluated ONCE on both the frozen winner and the same-scene frozen `v2` control baseline.
  - Full `1000 Hz` effort-sidecar JSONs with calibration key and SHA-256 checksums for both replays.

Research-only (`publishable=False` hard-locked) — no certification, manufacturing, or hardware claims.

    OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 NUMEXPR_NUM_THREADS=1 \
    nice -n 15 python -m slim.simulation.search.ball_oblique.search \
      --plate-manifest <mechanical/manifest.json> \
      --out <out_dir> --scratch <scratch_dir>
"""
from __future__ import annotations

import argparse
from collections import defaultdict
import csv
from dataclasses import asdict, dataclass, replace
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
    Trial, _ramp,
)
from ...rig import CONTACT, MM
from ...tips_only.compare import classify_tips_only_verdict
from ...trial_replay.recorder import _validate_manifest_header, phase_at
from ...trial_replay.whole_pickup import StepContactAccumulator, evaluate_whole_pickup
from ..ball_cmc60.search import (
    CMC_RESERVE_MAX_DEG,
    SEALED_HELD_OUT_BALL180,
    SEALED_HELD_OUT_BALL183,
    monotone_lead_ramp,
    candidate_fingerprint_with_lead,
)
from ..ball_cmc60.seeds import R120_SEED, SEEDS, load_r120_spec, load_seed
from ..geometry import object_fcl
from ..robustness import build_reference_loom_fcl
from ..whole_cycle.search import (
    HELD_OUT_WHOLE_CYCLE as REGRIP158_HELD_OUT,
    TRAIN_AXIAL_2MM,
    _trial_from_dict,
)

# Predeclared 12-point symmetric non-axis-aligned sealed held-out set (norm ~1.98-1.99 mm).
# NEVER used during candidate generation, Stage-2a/2b ranking, or winner selection.
SEALED_HELD_OUT_12_BALL191: tuple[tuple[str, dict[str, float]], ...] = (
    ("ho191_oct_+++", dict(up=1.15, along=1.15, depth=1.15)),
    ("ho191_oct_++-", dict(up=1.15, along=1.15, depth=-1.15)),
    ("ho191_oct_+-+", dict(up=1.15, along=-1.15, depth=1.15)),
    ("ho191_oct_+--", dict(up=1.15, along=-1.15, depth=-1.15)),
    ("ho191_oct_-++", dict(up=-1.15, along=1.15, depth=1.15)),
    ("ho191_oct_-+-", dict(up=-1.15, along=1.15, depth=-1.15)),
    ("ho191_oct_--+", dict(up=-1.15, along=-1.15, depth=1.15)),
    ("ho191_oct_---", dict(up=-1.15, along=-1.15, depth=-1.15)),
    ("ho191_diag_u+d+", dict(up=1.40, along=0.0, depth=1.40)),
    ("ho191_diag_u+d-", dict(up=1.40, along=0.0, depth=-1.40)),
    ("ho191_diag_u-d+", dict(up=-1.40, along=0.0, depth=1.40)),
    ("ho191_diag_u-d-", dict(up=-1.40, along=0.0, depth=-1.40)),
)

SEALED_HELD_OUT_12_SHA256 = sha256(
    json.dumps(SEALED_HELD_OUT_12_BALL191, sort_keys=True, separators=(",", ":")).encode()
).hexdigest()

SEALED_HELD_OUT_12_CASES: frozenset[str] = frozenset(lbl for lbl, _ in SEALED_HELD_OUT_12_BALL191)


@dataclass(frozen=True)
class ObliqueBallSpec:
    name: str
    trial: Trial
    tilt_x_deg: float
    early_power: float  # coupled balanced early close exponent in (0, 1]; 1.0 == stock smoothstep
    th_lead: float = 0.0  # optional lead/lag (0.0 for coupled balanced; -0.15 for v2 baseline control)


def spec_fingerprint(s: ObliqueBallSpec) -> str:
    payload = json.dumps(dict(
        trial=asdict(s.trial),
        tilt_x_deg=s.tilt_x_deg,
        early_power=s.early_power,
        th_lead=s.th_lead,
    ), sort_keys=True, separators=(",", ":")).encode()
    return sha256(payload).hexdigest()


def tilted_rotation(trial: Trial, tilt_x_deg: float) -> np.ndarray:
    R0 = grasp.stage_rotation(trial)
    if abs(tilt_x_deg) < 1e-9:
        return R0
    return Rotation.from_euler("x", tilt_x_deg, degrees=True).as_matrix() @ R0


def world_offset_vec_mm(off_kw: dict[str, float] | None) -> np.ndarray:
    """Exact same world-frame ball-relative offset as `grasp.shifted(trial, up, along, depth)`."""
    if not off_kw:
        return np.zeros(3)
    return np.array([
        float(off_kw.get("depth", 0.0)),
        float(off_kw.get("along", 0.0)),
        float(off_kw.get("up", 0.0)),
    ], dtype=float)


def rank_key(rows_sub: list[dict]) -> tuple[int, int, int, float, int, float, float]:
    """Deterministic training-only ranking key; rejects any sealed held-out leakage."""
    for r in rows_sub:
        if r.get("case") in SEALED_HELD_OUT_12_CASES or "heldout" in str(r.get("split", "")).lower():
            raise ValueError(f"Holdout leakage detected during candidate ranking: {r.get('case')}/{r.get('split')}")
    all_60 = all(bool(r["within_60deg_cmc"]) for r in rows_sub)
    n_soft = sum(bool(r["clean_whole_pickup_full_soft"]) for r in rows_sub)
    n_ret = sum(bool(r["sim_retained"]) for r in rows_sub)
    forb = sum(
        float(r["hood_peak_N"]) + float(r["stator_peak_N"]) + float(r["nail_peak_N"]) + float(r["metal_peak_N"])
        for r in rows_sub
    )
    fix = sum(int(r["fixture_hits"]) for r in rows_sub)
    rots = [float(r["prelift_rot_deg"]) for r in rows_sub]
    slips = [float(r["max_slip_mm"]) for r in rows_sub if r["clean_whole_pickup_full_soft"]]
    m_slip = float(np.mean(slips)) if slips else 999.0
    return (int(all_60), n_soft, n_ret, -forb, -fix, -float(np.mean(rots)), -m_slip)


def rank_oblique_candidates(rows_by_candidate: dict[str, list[dict]]) -> list[tuple[tuple, str, list[dict]]]:
    """Sort candidates deterministically by `rank_key` (descending); raises on any holdout leakage."""
    ranked = [(rank_key(sub), nm, sub) for nm, sub in rows_by_candidate.items()]
    ranked.sort(key=lambda x: x[0], reverse=True)
    return ranked


def evaluate_controls_gate(ctrl_rows: list[dict], powered_rows: list[dict]) -> dict:
    """Evaluate all 4 mandatory negative controls + half_step + powered/unpowered CMC reserve telemetry.

    Retains negative findings explicitly (e.g., passive gravity sag `unpowered_max_actual_cmc_deg > 60 deg`).
    """
    c_map = {r["case"]: r for r in ctrl_rows}
    for req in ("held_open", "unpowered", "release", "slick_mu0.08", "half_step"):
        if req not in c_map:
            raise ValueError(f"Missing required control case: {req}")
    retained_ctrl_misses = [
        k for k in ("held_open", "unpowered", "release", "slick_mu0.08") if c_map[k]["sim_retained"]
    ]
    ctrls_ok = bool(
        not c_map["held_open"]["sim_retained"] and c_map["held_open"]["end_lift_mm"] < 5.0
        and not c_map["unpowered"]["sim_retained"] and c_map["unpowered"]["peak_torque_Nm"] == 0.0
        and not c_map["release"]["sim_retained"]
        and c_map["release"]["end_normal_N"] < 0.02 and c_map["release"]["end_lift_mm"] < 15.0
        and not c_map["slick_mu0.08"]["sim_retained"] and c_map["slick_mu0.08"]["end_lift_mm"] < 15.0
    )
    unpow_cmc = float(c_map["unpowered"]["max_actual_thumb_cmc_deg"])
    all_powered = list(powered_rows) + [
        c_map["held_open"], c_map["release"], c_map["slick_mu0.08"], c_map["half_step"]
    ]
    return dict(
        controls_ok=ctrls_ok,
        retained_control_misses=retained_ctrl_misses,
        half_step_clean_soft=bool(c_map["half_step"]["clean_whole_pickup_full_soft"]),
        half_step_max_actual_cmc_deg=float(c_map["half_step"]["max_actual_thumb_cmc_deg"]),
        unpowered_max_actual_cmc_deg=unpow_cmc,
        unpowered_exceeds_60deg_reserve=bool(unpow_cmc > CMC_RESERVE_MAX_DEG),
        unpowered_fixture_hits=int(c_map["unpowered"]["fixture_hits"]),
        powered_suite_max_cmd_cmc_deg=max(float(r["max_cmd_thumb_cmc_deg"]) for r in all_powered),
        powered_suite_max_actual_cmc_deg=max(float(r["max_actual_thumb_cmc_deg"]) for r in all_powered),
        all_powered_within_60deg=all(bool(r["within_60deg_cmc"]) for r in all_powered),
    )


def build_tilted_sphere_scene(rig, inertials, spec: ObliqueBallSpec, *, off_kw=None, mu=None, cad=None):
    """Exact same MuJoCo sphere+stand scene as grasp.scene(), with optional mild wrist tilt around world X
    and 3 orthogonal carriage slides (stage_x, stage_y, stage_z) for singularity-free oblique approach + vertical lift."""
    tr = spec.trial
    tree = models.hand(rig, inertials, keyframes=False)
    world, actuators = tree.find("worldbody"), tree.find("actuator")
    mu = CONTACT["sliding_friction"] if mu is None else mu
    surface = tree.find("default/geom")
    surface.set("friction", vec([mu, 0.0, 0.0]))
    surface.set("condim", "3")

    R = tilted_rotation(tr, spec.tilt_x_deg)
    app_axis = R[:, 2]
    obj_w = np.array([0.0, 0.0, (tr.stand_mm + tr.size_mm[-1]) * MM])
    w_arr = obj_w - R @ (np.array(tr.center_mm) * MM) - world_offset_vec_mm(off_kw) * MM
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
    if tr.stand_mm:
        h = tr.stand_mm * MM / 2.0
        ET.SubElement(world, "geom", name="stand", type="cylinder", pos=vec([0.0, 0.0, h]),
                      size=vec([0.016, h]), **support)
    body = ET.SubElement(world, "body", name="object", pos=vec(obj_w))
    ET.SubElement(body, "freejoint", name="object")
    ET.SubElement(body, "geom", name="object", type=tr.shape, size=vec(np.array(tr.size_mm) * MM),
                  mass=vec(tr.mass_g / 1000.0), contype="1", conaffinity=str(models.every(rig)),
                  rgba="0.94 0.52 0.18 1")
    if cad is not None:
        cad(tree)
    return tree, app_axis


def screen_stage1(rig, data: dict, solids: audits.Solids, seed_trial: Trial) -> tuple[list[dict], list[tuple[ObliqueBallSpec, dict]]]:
    """Stage-1 pure FK/FCL stand-clearance & 55-part loom screen across mild wrist tilts + coupled early close."""
    solids.place(rig.sk.frames())
    mated_solids = solids.meeting()
    stand_geom = fcl.Cylinder(16.0, float(seed_trial.stand_mm))
    ref_names, ref_bodies, ref_bvhs, _ = build_reference_loom_fcl(data)
    req = fcl.DistanceRequest(enable_nearest_points=False)
    sphere_fcl = object_fcl(seed_trial)
    lower_solids = [n for n in solids.names if any(k in n for k in ("dip", "pip", "ip", "cup", "pad", "shell", "nail", "tip"))]

    open_deg = 58.5
    pre_m = [list(r) for r in seed_trial.pre]
    pre_m[4][1] = open_deg
    base_tr = replace(seed_trial, pre=tuple(tuple(r) for r in pre_m))
    grasp.check(rig, base_tr)
    assert abs(base_tr.pre[4][1] - open_deg) < 1e-9 and base_tr.grip[4][1] <= CMC_RESERVE_MAX_DEG

    q_pre, q_grip = np.ravel(base_tr.pre).astype(float), np.ravel(base_tr.grip).astype(float)
    max_self = 0
    for frac in (0.0, 0.5, 1.0):
        solids.place(rig.sk.frames(rig.named((1.0 - frac) * q_pre + frac * q_grip)))
        max_self = max(max_self, len(solids.meeting() - mated_solids))

    fg_pre = rig.sk.frames(rig.named(q_pre))
    fg_grip = rig.sk.frames(rig.named(q_grip))
    obj_w = np.array([0.0, 0.0, float(base_tr.stand_mm + base_tr.size_mm[-1])])
    stand_w = np.array([0.0, 0.0, 0.5 * float(base_tr.stand_mm)])

    # Static 55-part loom clearance (depends only on hand+sphere relative pose, invariant to rigid world tilt)
    r0 = grasp.stage_rotation(base_tr)
    obj_sp = fcl.CollisionObject(sphere_fcl, fcl.Transform(r0.T, np.asarray(base_tr.center_mm, dtype=float)))
    min_loom, loom_clashes = float("inf"), 0
    for rn in ref_names:
        tf = fg_grip[ref_bodies[rn]]
        ref_bvhs[rn].setTransform(fcl.Transform(tf[:3, :3], tf[:3, 3]))
        d = float(fcl.distance(ref_bvhs[rn], obj_sp, req, fcl.DistanceResult()))
        if d <= 0.0:
            loom_clashes += 1
        if d < min_loom:
            min_loom = d

    rows, survivors = [], []
    for tilt_x in (6.0, 10.0, 14.0, 18.0):
        R = tilted_rotation(base_tr, tilt_x)
        worst = (float("inf"), "", "")
        for pose_lbl, fg in (("pre", fg_pre), ("grip", fg_grip)):
            solids.place(fg)
            for off_lbl, kw in [("nominal", {})] + list(TRAIN_AXIAL_2MM):
                w_arr = obj_w - R @ np.array(base_tr.center_mm) - world_offset_vec_mm(kw)
                st_p = R.T @ (stand_w - w_arr)
                obj_st = fcl.CollisionObject(stand_geom, fcl.Transform(R.T, st_p))
                for nm in lower_solids:
                    d = float(fcl.distance(solids.bvh[nm], obj_st, req, fcl.DistanceResult()))
                    if d < worst[0]:
                        worst = (d, f"{off_lbl}/{pose_lbl}", nm)
        passed = (max_self == 0 and worst[0] >= 1.0 and min_loom >= 1.5 and loom_clashes == 0)
        for ep in (1.0, 0.65, 0.45):
            cname = f"tilt{int(tilt_x)}_ep{int(round(ep*100))}"
            sp = ObliqueBallSpec(name=cname, trial=base_tr, tilt_x_deg=tilt_x, early_power=ep, th_lead=0.0)
            row = dict(
                candidate=cname, passed=passed, tilt_x_deg=tilt_x, early_power=ep,
                requested_pre_cmc_deg=open_deg, silent_clamp=False, self_clashes=max_self,
                worst_stand_mm=round(worst[0], 3), worst_stand_case=worst[1], worst_stand_part=worst[2],
                min_loom_mm=round(min_loom, 3), loom_clashes=loom_clashes,
            )
            rows.append(row)
            if passed:
                survivors.append((sp, row))
    return rows, survivors


def _require_contact_list(contacts: dict, key: str) -> list:
    """Fail-closed accessor for required contact lists in `whole_pickup['full_sequence_contacts']`."""
    if not isinstance(contacts, dict) or key not in contacts:
        raise KeyError(f"Missing required contact key {key!r} in full_sequence_contacts")
    val = contacts[key]
    if not isinstance(val, list):
        raise TypeError(f"Expected list for full_sequence_contacts[{key!r}], got {type(val).__name__}")
    return val


def simulate_oblique_ball(
    rig, inertials, data, spec: ObliqueBallSpec, *, cad, solids: audits.Solids | None,
    off_kw=None, unpowered: bool = False, release: bool = False, mu=None, dt: float = 0.001,
    case_label: str = "nominal", record_frames: bool = False, record_effort_1000hz: bool = False,
    calibration_key: str = "", qualification: str = "research_only_non_publishable", fps: int = 30,
    kinematics_out: dict | None = None, withdraw_after_release: bool = False,
) -> tuple[dict, dict | None, dict | None]:
    """Use the same free object, fixed support and servo limits for every case.

    On explicit request, reverse the approach only after the fingers have
    reopened. With the wrist parked, the released sphere can roll off the
    stand and wedge against the little-finger yoke. Keep that control intact.
    """
    if withdraw_after_release and not release:
        raise ValueError("Withdrawal requires a release trial")
    tr = spec.trial
    grasp.check(rig, tr)
    tree, app_axis = build_tilted_sphere_scene(rig, inertials, spec, off_kw=off_kw, mu=mu, cad=cad)
    m = mj.MjModel.from_xml_string(xml(tree))
    m.opt.timestep = dt
    if unpowered:
        m.opt.disableactuator = 1
    d = mj.MjData(m)
    joints, digits = rig.sk.JOINTS, rig.sk.DIGITS
    pre, grip = np.deg2rad(np.ravel(tr.pre)), np.deg2rad(np.ravel(tr.grip))
    hand_q = np.array([m.joint(j).qposadr[0] for j in joints])
    hand_v = np.array([m.joint(j).dofadr[0] for j in joints])
    d.qpos[hand_q] = pre
    n = round(END / dt)
    t = np.arange(n) * dt

    u_close = _ramp(t, CLOSE, PRELOAD)
    u_coupled = np.power(np.clip(u_close, 0.0, 1.0), spec.early_power) if abs(spec.early_power - 1.0) > 1e-6 else u_close
    f_finger = monotone_lead_ramp(u_coupled, -0.5 * spec.th_lead)
    f_thumb = monotone_lead_ramp(u_coupled, +0.5 * spec.th_lead)
    if release:
        rel_scale = 1.0 - _ramp(t, RELEASE_START, RELEASE_END)
        f_finger = f_finger * rel_scale
        f_thumb = f_thumb * rel_scale
    scale = np.empty((n, 20), dtype=float)
    scale[:, :16] = f_finger[:, None]
    scale[:, 16:] = f_thumb[:, None]
    targets = pre[None, :] + scale * (grip - pre)[None, :]

    stage_xyz = (
        -APPROACH * _ramp(t, START, CLOSE)[:, None] * app_axis[None, :]
        + LIFT * _ramp(t, RAISE, HOLD)[:, None] * np.array([[0.0, 0.0, 1.0]])
    )
    if withdraw_after_release:
        back = _ramp(t, RELEASE_END, RELEASE_END + (CLOSE - START))
        stage_xyz += APPROACH * back[:, None] * app_axis[None, :]
    controls = np.column_stack((targets, stage_xyz))

    palm, obj, object_geom = m.body("palm").id, m.body("object").id, m.geom("object").id
    supports = {m.geom("table").id}
    if tr.stand_mm:
        supports.add(m.geom("stand").id)
    groups = (*digits, "palm")
    group_idx = {i: groups.index(m.body(m.geom_bodyid[i]).name.split("_")[0])
                 for i in range(m.ngeom) if i not in supports and i != object_geom}
    part_materials = {p["name"]: str(p.get("material") or "") for p in data["parts"]} if data is not None else {}

    mj.mj_forward(m, d)
    gap = min(mj.mj_geomDistance(m, d, i, object_geom, 0.3, None) for i in group_idx
              if ((m.geom_contype[i] & m.geom_conaffinity[object_geom])
                  or (m.geom_contype[object_geom] & m.geom_conaffinity[i])))
    initial_self_depth = max((max(0., -c.dist) for c in d.contact
                              if c.geom1 not in supports and c.geom2 not in supports
                              and object_geom not in (c.geom1, c.geom2)), default=0.)

    q, speed, torque = [np.empty((n, 20)) for _ in range(3)]
    wrist, center, rotation = np.empty((n, 3)), np.empty((n, 3)), np.empty((n, 4))
    palm_quat_seq = np.empty((n, 4)) if kinematics_out is not None else None
    normal = np.zeros((n, len(groups)))
    supported, table_touch, self_depth, object_depth, hand_up = np.zeros((5, n))
    force, touches, self_pairs, brushed = np.zeros(6), [], {}, {}
    every_40ms = round(0.04 / dt)
    stride = max(1, round((1.0 / fps) / dt))
    capture_steps = (set(range(0, n, stride)) | {n - 1}) if record_frames else set()
    acc = StepContactAccumulator(dt, release=release)
    raw_frames = []
    final_support = defaultdict(float)

    for i, ctrl in enumerate(controls):
        d.ctrl[:] = ctrl
        q[i], speed[i] = d.qpos[hand_q], d.qvel[hand_v]
        mj.mj_step(m, d)
        wrist[i], center[i], rotation[i] = d.xpos[palm], d.xpos[obj], d.xquat[obj]
        if palm_quat_seq is not None:
            palm_quat_seq[i] = d.xquat[palm]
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
                    if i == n - 1:
                        final_support[m.geom(other).name] += float(force[0])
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
                    bucket = audits.classify_contact_part(part_name, mat) if data is not None else "proxy"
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
                    bucket=(audits.classify_contact_part(pname, part_materials.get(pname, "")) if data is not None else "proxy"),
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
    sc = score.score(rig, tr, case_label, v)
    hc = ht = path_aud = None
    if data is not None and cad is not None:
        sol = solids if solids is not None else audits.Solids(data)
        ta = audits.audit(rig, sol, tr, v, samples=12)
        hc = clean_grasp_verdict(sc, ta)
        ht = classify_tips_only_verdict(sc, ta)
        path_aud = ta["path"]
    wp = evaluate_whole_pickup(v, acc, sc, hc, ht, path_aud, release=release)
    b = wp["full_sequence_contacts"]["buckets"]
    max_cmd_cmc = float(np.rad2deg(targets[:, 17]).max())
    # Include final post-step angle so no step's actuated thumb_cmc peak is omitted
    max_act_cmc = float(np.rad2deg(max(q[:, 17].max(), d.qpos[hand_q[17]])))
    within_60 = bool(max_cmd_cmc <= CMC_RESERVE_MAX_DEG and max_act_cmc <= CMC_RESERVE_MAX_DEG)
    mere_lift = bool(sc["end_lift_mm"] >= 40.0)
    row = dict(
        candidate=spec.name, case=case_label,
        clean_whole_pickup_full_soft=bool(wp["clean_whole_pickup_full_soft"]),
        sim_retained=bool(sc["retained"]),
        mere_lift_40mm=mere_lift,
        whole_pickup_class=wp["whole_pickup_class"],
        within_60deg_cmc=within_60,
        max_cmd_thumb_cmc_deg=max_cmd_cmc,
        max_actual_thumb_cmc_deg=max_act_cmc,
        no_go_reasons="; ".join(wp["no_go_reasons"]),
        end_lift_mm=sc["end_lift_mm"], max_slip_mm=sc["max_slip_mm"],
        max_rotation_deg=sc["max_rotation_deg"], peak_torque_Nm=sc["peak_torque_Nm"],
        end_normal_N=sc["end_normal_N"],
        prelift_rot_deg=wp["prelift_kinematics"]["prelift_max_rotation_deg"],
        prelift_disp_mm=wp["prelift_kinematics"]["prelift_max_displacement_mm"],
        soft_impulse_frac=b.get("soft_elastomer_pad", {}).get("impulse_fraction", 0.0),
        hood_peak_N=b.get("clearance_hood", {}).get("peak_normal_N", 0.0),
        stator_peak_N=b.get("backing_or_hardware", {}).get("peak_normal_N", 0.0),
        nail_peak_N=b.get("nail", {}).get("peak_normal_N", 0.0),
        metal_peak_N=b.get("other_hard_part", {}).get("peak_normal_N", 0.0),
        fixture_hits=len(_require_contact_list(wp["full_sequence_contacts"], "hand_fixture_contacts")),
        self_hits=len(_require_contact_list(wp["full_sequence_contacts"], "hand_self_contacts")),
    )
    if kinematics_out is not None:
        kinematics_out.clear()
        kinematics_out.update(
            t=t, dt=dt, q=q, q_final=d.qpos[hand_q].copy(), targets=targets,
            wrist=wrist, palm_quat=palm_quat_seq, center=center, rotation=rotation,
            stage_xyz=stage_xyz, normal=normal, supported=supported, final_support=dict(final_support),
            table_touch=table_touch, self_depth=self_depth,
        )
    replay_doc = dict(
        schema="hand20.slim.ball_oblique_replay.v0.1",
        qualification=qualification,
        calibration_key=calibration_key,
        publishable=False,
        candidate=spec.name,
        tilt_x_deg=spec.tilt_x_deg,
        early_power=spec.early_power,
        th_lead=spec.th_lead,
        trial=asdict(tr),
        withdraw_after_release=withdraw_after_release,
        verdict=dict(score=sc, whole_pickup=wp),
        frames=raw_frames,
    ) if record_frames else None
    effort_doc = dict(
        schema="hand20.slim.effort_sidecar_1000hz.v0.1",
        qualification=qualification,
        calibration_key=calibration_key,
        publishable=False,
        candidate=spec.name,
        case=case_label,
        dt_s=dt,
        n_steps=int(n),
        joints=list(joints),
        peak_abs_torque_Nm=round(float(np.abs(torque).max()), 5),
        max_cmd_thumb_cmc_deg=max_cmd_cmc,
        max_actual_thumb_cmc_deg=max_act_cmc,
        t_s=[round(float(x), 4) for x in t],
        max_abs_torque_step_Nm=[round(float(x), 5) for x in np.abs(torque).max(axis=1)],
        thumb_cmc_cmd_deg=[round(float(x), 3) for x in np.rad2deg(targets[:, 17])],
        thumb_cmc_actual_deg=[round(float(x), 3) for x in np.rad2deg(q[:, 17])],
        per_joint_peak_torque_Nm={j: round(float(np.abs(torque[:, k]).max()), 5) for k, j in enumerate(joints)},
    ) if record_effort_1000hz else None
    return row, replay_doc, effort_doc


def _write_csv(path: Path, rows: list[dict]):
    if not rows:
        return
    with path.open("w", newline="") as f:
        w = csv.DictWriter(f, list(rows[0].keys()), lineterminator="\n")
        w.writeheader()
        w.writerows(rows)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--plate-manifest", type=Path, required=True, help="strict Plate mechanical/manifest.json")
    p.add_argument("--seed", choices=sorted([R120_SEED, *SEEDS]), default=R120_SEED, help="built-in SHA-verified base seed")
    p.add_argument("--v2-seed", choices=sorted([R120_SEED, *SEEDS]), default=R120_SEED, help="built-in SHA-verified v2 baseline control")
    p.add_argument("--regrip158-summary", type=Path, default=None, help="optional external whole_cycle_summary.json overriding --seed")
    p.add_argument("--v2-summary", type=Path, default=None, help="optional external ball183_summary.json overriding --v2-seed")
    p.add_argument("--run-label", default="ball191", help="filename prefix for emitted replay/effort JSONs")
    p.add_argument("--qualification", default="research_only_non_publishable", help="research qualification tag (publishable remains False)")
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--scratch", type=Path, required=True)
    args = p.parse_args()

    t0 = monotonic()
    rig = rigs.load("slim")
    data = inertia.read_manifest(rig, args.plate_manifest, provisional=False)
    minfo = _validate_manifest_header(args.plate_manifest, data)
    cal_key = f"{args.run_label}_{minfo['manifest_sha256'][:16]}"
    inert = inertia.resolve(rig, data)
    solids = audits.Solids(data)
    cad = replay.contacts(rig, replay.pieces(data, "slab"))

    if args.regrip158_summary is not None:
        seed_trial = _trial_from_dict(
            json.loads(args.regrip158_summary.read_text())["frozen_plate_winners"]["sphere"]["trial"]
        )
    else:
        seed_trial, _ = load_seed(args.seed)

    grasp.check(rig, seed_trial)
    if args.v2_summary is not None:
        v2_doc = json.loads(args.v2_summary.read_text())["frozen_winner"]
        v2_fp = v2_doc["fingerprint_sha256"]
        v2_spec = ObliqueBallSpec(
            name=v2_doc["candidate_id"],
            trial=_trial_from_dict(v2_doc["trial"]),
            tilt_x_deg=0.0,
            early_power=1.0,
            th_lead=float(v2_doc["th_lead"]),
        )
        if candidate_fingerprint_with_lead(v2_spec.trial, v2_spec.th_lead) != v2_fp:
            raise ValueError("External horizontal control fingerprint mismatch")
    elif args.v2_seed == R120_SEED:
        v2_spec = replace(load_r120_spec(rig), name="r120_horizontal", tilt_x_deg=0.0)
        v2_fp = spec_fingerprint(v2_spec)
    else:
        v2_tr, v2_fp = load_seed(args.v2_seed)
        v2_meta = SEEDS[args.v2_seed]
        v2_spec = ObliqueBallSpec(
            name=str(v2_meta.get("candidate_id", args.v2_seed)),
            trial=v2_tr,
            tilt_x_deg=0.0,
            early_power=1.0,
            th_lead=float(v2_meta.get("th_lead", 0.0)),
        )

    grasp.check(rig, v2_spec.trial)
    args.out.mkdir(parents=True, exist_ok=True)
    args.scratch.mkdir(parents=True, exist_ok=True)

    # Stage 1: Pure FK/FCL stand-clearance & 55-part loom screen
    s1_rows, survivors = screen_stage1(rig, data, solids, seed_trial)
    _write_csv(args.out / "stage1_oblique_fcl_screen.csv", s1_rows)
    print(f"Stage 1 Oblique FK/FCL/Loom: {len(survivors)}/{len(s1_rows)} passed | sealed_12_sha={SEALED_HELD_OUT_12_SHA256[:16]}", flush=True)
    if not survivors:
        raise SystemExit("No oblique candidates passed Stage-1 screening")

    spec_map = {sp.name: sp for sp, _ in survivors}
    sr_map = {sp.name: sr for sp, sr in survivors}

    # Stage 2a: Pre-screen on nominal + 2 worst stresses (up_-2mm, depth_-2mm)
    s2a_cases = [("nominal", {}), ("up_-2mm", dict(up=-2.0)), ("depth_-2mm", dict(depth=-2.0))]
    s2a_res = []
    for sp, _ in survivors:
        for clbl, kw in s2a_cases:
            r, _, _ = simulate_oblique_ball(rig, inert, data, sp, cad=cad, solids=solids, off_kw=kw, case_label=clbl)
            r["split"] = "train_prescreen"
            s2a_res.append(r)

    s2a_by_cand = {sp.name: [r for r in s2a_res if r["candidate"] == sp.name] for sp, _ in survivors}
    s2a_ranked = rank_oblique_candidates(s2a_by_cand)
    for k, nm, _ in s2a_ranked[:6]:
        print(f"  [S2a] {nm:16s} <=60={bool(k[0])} clean_soft={k[1]}/3 ret={k[2]}/3 fix={-k[4]} rot={-k[5]:.1f}deg slip={-k[6]:.2f}mm", flush=True)

    # Stage 2b: Complete full 7-case training on top 3 Stage-2a survivors
    rem_train = [(lbl, kw) for lbl, kw in TRAIN_AXIAL_2MM if lbl not in ("up_-2mm", "depth_-2mm")]
    top3_names = [nm for _, nm, _ in s2a_ranked[:3]]
    s2b_res = []
    for nm in top3_names:
        sp = spec_map[nm]
        for clbl, kw in rem_train:
            r, _, _ = simulate_oblique_ball(rig, inert, data, sp, cad=cad, solids=solids, off_kw=kw, case_label=clbl)
            r["split"] = "train_full_rem"
            s2b_res.append(r)

    s2b_by_cand = {
        nm: [r for r in s2a_res if r["candidate"] == nm] + [r for r in s2b_res if r["candidate"] == nm]
        for nm in top3_names
    }
    s2b_ranked = rank_oblique_candidates(s2b_by_cand)
    for k, nm, _ in s2b_ranked:
        print(f"  [TRAIN-7] {nm:16s} <=60={bool(k[0])} clean_soft={k[1]}/7 ret={k[2]}/7 forb={-k[3]:.2f}N fix={-k[4]} rot={-k[5]:.1f}deg slip={-k[6]:.2f}mm", flush=True)
    best_key, best_nm, best_train_rows = s2b_ranked[0]

    # FREEZE ONE training-selected winner + SHA-256 BEFORE touching 12-point sealed held-out
    w_spec = spec_map[best_nm]
    fp = spec_fingerprint(w_spec)
    print(f"FROZEN WINNER: {best_nm} fp={fp[:16]} (train_clean_soft={best_key[1]}/7)", flush=True)

    # Stage 3: Evaluate frozen winner + same-scene frozen v2 baseline ONCE on SEALED_HELD_OUT_12_BALL191
    ho_w_res, ho_v2_res = [], []
    for clbl, kw in SEALED_HELD_OUT_12_BALL191:
        rw, _, _ = simulate_oblique_ball(rig, inert, data, w_spec, cad=cad, solids=solids, off_kw=kw, case_label=clbl)
        rw["split"] = "sealed_heldout_12_winner"
        ho_w_res.append(rw)
        rv, _, _ = simulate_oblique_ball(rig, inert, data, v2_spec, cad=cad, solids=solids, off_kw=kw, case_label=clbl)
        rv["split"] = "sealed_heldout_12_v2_control"
        ho_v2_res.append(rv)

    # Original 4 mandatory negative controls + half_step on frozen winner
    w_open = replace(w_spec, trial=replace(w_spec.trial, grip=w_spec.trial.pre))
    ctrl_res = []
    for clbl, sp_c, kw_c in (
        ("held_open", w_open, {}),
        ("unpowered", w_spec, dict(unpowered=True)),
        ("release", w_spec, dict(release=True)),
        ("slick_mu0.08", w_spec, dict(mu=CONTACT["slick_friction"])),
        ("half_step", w_spec, dict(dt=0.0005)),
    ):
        r, _, _ = simulate_oblique_ball(rig, inert, data, sp_c, cad=cad, solids=solids, case_label=clbl, **kw_c)
        r["split"] = "control"
        ctrl_res.append(r)

    # 30 fps replays + 1000 Hz effort sidecars for BOTH winner AND frozen v2 control baseline
    _, rep_w, eff_w = simulate_oblique_ball(
        rig, inert, data, w_spec, cad=cad, solids=solids, case_label=f"{args.run_label}_{best_nm}",
        record_frames=True, record_effort_1000hz=True, calibration_key=cal_key,
        qualification=args.qualification, fps=30,
    )
    _, rep_v2, eff_v2 = simulate_oblique_ball(
        rig, inert, data, v2_spec, cad=cad, solids=solids, case_label=f"v2_baseline_{v2_spec.name}",
        record_frames=True, record_effort_1000hz=True, calibration_key=cal_key,
        qualification=args.qualification, fps=30,
    )

    def _save_json(name: str, obj: dict) -> tuple[str, str]:
        pth = args.out / name
        pth.write_text(json.dumps(obj, indent=2, allow_nan=False) + "\n")
        return name, sha256(pth.read_bytes()).hexdigest()

    rep_w_nm, rep_w_sha = _save_json(f"{args.run_label}_winner.replay.json", rep_w)
    eff_w_nm, eff_w_sha = _save_json(f"{args.run_label}_winner_effort_1000hz.json", eff_w)
    rep_v2_nm, rep_v2_sha = _save_json(f"{args.run_label}_v2_baseline.replay.json", rep_v2)
    eff_v2_nm, eff_v2_sha = _save_json(f"{args.run_label}_v2_baseline_effort_1000hz.json", eff_v2)

    _write_csv(args.out / "stage2_train_results.csv", s2a_res + s2b_res)
    _write_csv(args.out / "stage3_sealed_heldout_12_winner.csv", ho_w_res)
    _write_csv(args.out / "stage3_sealed_heldout_12_v2_control.csv", ho_v2_res)
    _write_csv(args.out / "stage3_controls.csv", ctrl_res)

    controls_summary = evaluate_controls_gate(ctrl_res, best_train_rows + ho_w_res)
    summary = dict(
        schema="hand20.slim.search.ball_oblique.v0.1",
        qualification=args.qualification,
        calibration_key=cal_key,
        publishable=False,
        wall_s=round(monotonic() - t0, 2),
        jobs=1,
        plate_manifest_sha256=minfo["manifest_sha256"],
        plate_manifest_sha256_16=minfo["manifest_sha256"][:16],
        geometry_id=rig.geometry_id(),
        sealed_heldout_12_sha256=SEALED_HELD_OUT_12_SHA256,
        stage1_passed=len(survivors),
        stage1_evaluated=len(s1_rows),
        frozen_winner=dict(
            candidate_id=best_nm,
            fingerprint_sha256=fp,
            tilt_x_deg=w_spec.tilt_x_deg,
            early_power=w_spec.early_power,
            th_lead=w_spec.th_lead,
            trial=asdict(w_spec.trial),
            stage1_screen=sr_map[best_nm],
            training_split=dict(
                clean_soft=sum(r["clean_whole_pickup_full_soft"] for r in best_train_rows),
                mere_lift_40mm=sum(r["mere_lift_40mm"] for r in best_train_rows),
                total=len(best_train_rows),
                fixture_hits=sum(r["fixture_hits"] for r in best_train_rows),
                max_cmd_thumb_cmc_deg=max(r["max_cmd_thumb_cmc_deg"] for r in best_train_rows),
                max_actual_thumb_cmc_deg=max(r["max_actual_thumb_cmc_deg"] for r in best_train_rows),
                all_within_60deg=all(r["within_60deg_cmc"] for r in best_train_rows),
            ),
            sealed_heldout_12_split=dict(
                clean_soft=sum(r["clean_whole_pickup_full_soft"] for r in ho_w_res),
                mere_lift_40mm=sum(r["mere_lift_40mm"] for r in ho_w_res),
                total=len(ho_w_res),
                fixture_hits=sum(r["fixture_hits"] for r in ho_w_res),
                max_cmd_thumb_cmc_deg=max(r["max_cmd_thumb_cmc_deg"] for r in ho_w_res),
                max_actual_thumb_cmc_deg=max(r["max_actual_thumb_cmc_deg"] for r in ho_w_res),
                all_within_60deg=all(r["within_60deg_cmc"] for r in ho_w_res),
            ),
            controls=controls_summary,
            replay_file=rep_w_nm, replay_sha256=rep_w_sha,
            effort_sidecar_1000hz_file=eff_w_nm, effort_sidecar_1000hz_sha256=eff_w_sha,
        ),
        same_scene_v2_control=dict(
            candidate_id=v2_spec.name,
            fingerprint_sha256=v2_fp,
            sealed_heldout_12_clean_soft=sum(r["clean_whole_pickup_full_soft"] for r in ho_v2_res),
            sealed_heldout_12_mere_lift_40mm=sum(r["mere_lift_40mm"] for r in ho_v2_res),
            sealed_heldout_12_total=len(ho_v2_res),
            sealed_heldout_12_fixture_hits=sum(r["fixture_hits"] for r in ho_v2_res),
            replay_file=rep_v2_nm, replay_sha256=rep_v2_sha,
            effort_sidecar_1000hz_file=eff_v2_nm, effort_sidecar_1000hz_sha256=eff_v2_sha,
        ),
    )
    (args.out / f"{args.run_label}_summary.json").write_text(json.dumps(summary, indent=2, allow_nan=False) + "\n")
    fw, vc = summary["frozen_winner"], summary["same_scene_v2_control"]
    print(
        f"{args.run_label.upper()} COMPLETE in {summary['wall_s']}s | winner={best_nm} "
        f"train_soft={fw['training_split']['clean_soft']}/7 "
        f"sealed12_soft={fw['sealed_heldout_12_split']['clean_soft']}/12 "
        f"(v2_ctrl={vc['sealed_heldout_12_clean_soft']}/12) "
        f"half_step={fw['controls']['half_step_clean_soft']} ctrls={fw['controls']['controls_ok']} "
        f"powered_cmc={fw['controls']['powered_suite_max_actual_cmc_deg']}deg "
        f"unpow_cmc={fw['controls']['unpowered_max_actual_cmc_deg']}deg",
        flush=True,
    )


if __name__ == "__main__":
    main()
