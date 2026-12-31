"""Self-contained deterministic replay engine & CLI for the 416-part Option C working hand.

Replays the TWO locked simulated grips (`grip224` ball + `grip225` standing card-shaped block)
without optimization, retuning, or pass-definition changes, using existing production simulator
modules (`slim.simulation.*`). Analysis-only simulation (`analysis_only_simulation: true`);
never a motor command or hardware/manufacturing/certification claim.
"""
from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path
from time import monotonic

import fcl
import mujoco as mj
import numpy as np
import trimesh

from simulation.model import xml
from slim import profile as P
from slim.simulation import audit as audits, grasp, inertia, replay as sim_replay, rig as rigs, score
from slim.simulation.comparative import clean_grasp_verdict
from slim.simulation.grasp import (
    APPROACH, CLOSE, END, HOLD, LIFT, PRELOAD, RAISE, RELEASE_END, RELEASE_START, START,
    _ramp,
)
from slim.simulation.rig import MM
from slim.simulation.search.ball_oblique.search import simulate_oblique_ball
from slim.simulation.search.card_balance.search import BalancedSpec, monotone_sync_ramp
from slim.simulation.search.card_oblique.search import build_oblique_scene
from slim.simulation.search.geometry import object_fcl
from slim.simulation.search.robustness import build_reference_loom_fcl
from slim.simulation.tips_only.compare import classify_tips_only_verdict
from slim.simulation.trial_replay.whole_pickup import StepContactAccumulator, evaluate_whole_pickup

from .locked import (
    BLIND16_BLOCK_GRIP225,
    BLIND32_BALL_GRIP224,
    CMC_RESERVE_MAX_DEG,
    FRICTION_MU_NOMINAL,
    HALF_STEP_DT_S,
    PRIOR_HISTORICAL_BENCHMARK,
    SELF_CURL_MIN_MM,
    ZERO_FRICTION_MU,
    build_locked_ball_spec,
    build_locked_block_spec,
    verify_locked_integrity,
)
from .manifest import EXPECTED_REFERENCE_PARTS, load_verified_working_416

SCHEMA = "hand20.working_grip.replay.v0.1"
STAND_RADIUS_MM = 16.0
APPROACH_SAMPLE_S = 0.05
MOTION_SAMPLE_S = 0.15
CURL_SAMPLE_S = 0.15
CONTROL_SPEC = (
    ("unpowered_limp", dict(unpowered=True)),
    ("zero_friction_mu0.001", dict(mu=ZERO_FRICTION_MU)),
    ("half_step_dt0.0005", dict(dt=HALF_STEP_DT_S)),
)


def require_contact_list(contacts: dict, key: str) -> list:
    """Fail-closed accessor for required contact lists in `whole_pickup['full_sequence_contacts']`."""
    if not isinstance(contacts, dict) or key not in contacts:
        raise KeyError(f"Missing required contact key {key!r} in full_sequence_contacts")
    val = contacts[key]
    if not isinstance(val, list):
        raise TypeError(f"Expected list for full_sequence_contacts[{key!r}], got {type(val).__name__}")
    return val


def min_curl_gap(rig, q_deg: np.ndarray) -> float:
    return float(min(P.curl_gaps(rig.named(q_deg)).values()))


def measure_trajectory_curl_gaps(
    rig,
    pre_deg: np.ndarray,
    grip_deg: np.ndarray,
    targets_rad: np.ndarray,
    q_rad: np.ndarray,
    q_final_rad: np.ndarray,
    dt: float,
) -> dict[str, float | bool]:
    """Measure planned, commanded, and achieved time-resolved self-curl gaps independently."""
    planned = min(min_curl_gap(rig, np.ravel(pre_deg)), min_curl_gap(rig, np.ravel(grip_deg)))
    n = len(q_rad)
    sample_idx = np.unique(np.concatenate([np.arange(0, n, max(1, round(CURL_SAMPLE_S / dt))), [n - 1]]))
    cmd_min = min(min_curl_gap(rig, np.rad2deg(targets_rad[idx])) for idx in sample_idx)
    act_vals = [min_curl_gap(rig, np.rad2deg(q_rad[idx])) for idx in sample_idx]
    act_vals.append(min_curl_gap(rig, np.rad2deg(q_final_rad)))
    act_min = min(act_vals)
    return dict(
        planned_min_curl_gap_mm=round(planned, 3),
        cmd_min_curl_gap_mm=round(cmd_min, 3),
        actual_min_curl_gap_mm=round(act_min, 3),
        curl_rule_2_2mm_ok=bool(cmd_min >= SELF_CURL_MIN_MM and act_min >= SELF_CURL_MIN_MM),
    )


def build_ref_loom_bounds(data: dict, ref_names: list[str]) -> dict[str, tuple[np.ndarray, float, np.ndarray]]:
    """Precompute bounding sphere and vertices for all 55 reference bodies from the verified 416 manifest."""
    if len(ref_names) != EXPECTED_REFERENCE_PARTS:
        raise ValueError(f"Expected exactly {EXPECTED_REFERENCE_PARTS} reference bodies, got {len(ref_names)}")
    by_name = {p["name"]: p for p in data["parts"]}
    bounds: dict[str, tuple[np.ndarray, float, np.ndarray]] = {}
    for rn in ref_names:
        msh = trimesh.load_mesh(by_name[rn]["stl"], force="mesh")
        verts = np.asarray(msh.vertices, dtype=float)
        c = 0.5 * (verts.min(axis=0) + verts.max(axis=0))
        r = float(np.linalg.norm(verts - c, axis=1).max())
        bounds[rn] = (c, r, verts)
    return bounds


def _quat_to_rot(q_wxyz: np.ndarray) -> np.ndarray:
    w, x, y, z = q_wxyz
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ], dtype=float)


def _signed_fcl_gap(a: fcl.CollisionObject, b: fcl.CollisionObject) -> float:
    """Exact signed FCL distance in mm (negative by penetration depth on collision)."""
    hit = fcl.CollisionResult()
    if fcl.collide(a, b, fcl.CollisionRequest(num_max_contacts=32, enable_contact=True), hit) and hit.contacts:
        return -float(max(abs(c.penetration_depth) for c in hit.contacts))
    return float(fcl.distance(a, b, fcl.DistanceRequest(enable_nearest_points=False), fcl.DistanceResult()))


def compute_motion_min_ref_clearances_mm(
    rig,
    ref_names: list[str],
    ref_bodies: dict[str, str],
    ref_bvhs: dict[str, fcl.CollisionObject],
    ref_bounds: dict[str, tuple[np.ndarray, float, np.ndarray]],
    obj_fcl,
    obj_r_mm: float,
    q_rad: np.ndarray,
    palm_pos_m: np.ndarray,
    palm_quat_wxyz: np.ndarray,
    obj_pos_m: np.ndarray,
    obj_quat_wxyz: np.ndarray,
    sample_indices: list[tuple[int, bool]],
    *,
    stand_mm: float = 0.0,
) -> dict[str, float | str | None]:
    """Exact signed FCL clearance (mm) across all 55 reference bodies vs object, table, and stand."""
    if len(ref_names) != EXPECTED_REFERENCE_PARTS:
        raise ValueError(f"Expected {EXPECTED_REFERENCE_PARTS} reference bodies, got {len(ref_names)}")
    min_all, part_all = float("inf"), ""
    min_app, part_app = float("inf"), ""
    min_tbl, part_tbl = float("inf"), ""
    min_std, part_std = (float("inf"), "") if stand_mm > 0.0 else (None, "")
    post_obj = (
        fcl.CollisionObject(fcl.Cylinder(STAND_RADIUS_MM, float(stand_mm)), fcl.Transform(np.array([0.0, 0.0, 0.5 * stand_mm])))
        if stand_mm > 0.0
        else None
    )

    for idx, is_app in sample_indices:
        fg = rig.sk.frames(rig.named(np.rad2deg(q_rad[idx])))
        R_pw = _quat_to_rot(palm_quat_wxyz[idx])
        p_pw_mm = palm_pos_m[idx] / MM
        R_ow = _quat_to_rot(obj_quat_wxyz[idx])
        R_po = R_pw.T @ R_ow
        obj_in_palm_mm = R_pw.T @ ((obj_pos_m[idx] - palm_pos_m[idx]) / MM)
        obj_col = fcl.CollisionObject(obj_fcl, fcl.Transform(R_po, obj_in_palm_mm))

        cur_cap = min_app if is_app else min_all
        cand_obj = []
        for rn in ref_names:
            tf = fg[ref_bodies[rn]]
            c_loc, r_loc, verts = ref_bounds[rn]
            c_palm = tf[:3, :3] @ c_loc + tf[:3, 3]
            # World transform for table (z=0) and stand checks
            R_w = R_pw @ tf[:3, :3]
            t_w = R_pw @ tf[:3, 3] + p_pw_mm
            c_w = R_pw @ c_palm + p_pw_mm

            # 1. Table clearance (z=0 plane)
            if c_w[2] - r_loc < min_tbl:
                z_min = float((verts @ R_w[2, :]).min() + t_w[2])
                if z_min < min_tbl:
                    min_tbl, part_tbl = z_min, rn

            # 2. Stand clearance (when stand_mm > 0)
            if post_obj is not None:
                lb_std = max(float(np.hypot(c_w[0], c_w[1])) - STAND_RADIUS_MM, float(c_w[2]) - float(stand_mm)) - r_loc
                if lb_std < min_std:
                    ref_bvhs[rn].setTransform(fcl.Transform(R_w, t_w))
                    d_std = _signed_fcl_gap(ref_bvhs[rn], post_obj)
                    if d_std < min_std:
                        min_std, part_std = d_std, rn

            # 3. Object clearance candidate (in palm frame)
            lb = float(np.linalg.norm(c_palm - obj_in_palm_mm)) - r_loc - obj_r_mm
            if lb < max(min_all, cur_cap):
                cand_obj.append((lb, rn, tf))

        cand_obj.sort(key=lambda item: item[0])
        for lb, rn, tf in cand_obj:
            if lb >= min_all and (not is_app or lb >= min_app):
                break
            ref_bvhs[rn].setTransform(fcl.Transform(tf[:3, :3], tf[:3, 3]))
            d = _signed_fcl_gap(ref_bvhs[rn], obj_col)
            if d < min_all:
                min_all, part_all = d, rn
            if is_app and d < min_app:
                min_app, part_app = d, rn

    return dict(
        motion_min_loom_mm=round(min_all, 3),
        motion_min_loom_part=part_all,
        approach_min_loom_mm=round(min_app, 3),
        approach_min_loom_part=part_app,
        wire_table_min_mm=round(min_tbl, 3),
        wire_table_min_part=part_tbl,
        wire_stand_min_mm=None if min_std is None else round(min_std, 3),
        wire_stand_min_part=part_std,
    )


def _motion_sample_pairs(n: int, dt: float) -> list[tuple[int, bool]]:
    start_step = round(START / dt)
    close_step = round(CLOSE / dt)
    app_idx = np.arange(start_step, close_step + 1, max(1, round(APPROACH_SAMPLE_S / dt)))
    post_idx = np.unique(np.concatenate([np.arange(close_step, n, max(1, round(MOTION_SAMPLE_S / dt))), [n - 1]]))
    return [(int(i), True) for i in app_idx] + [(int(i), False) for i in post_idx]


def evaluate_safety_and_clean(
    *,
    clean_whole_pickup_full_soft: bool,
    within_60deg_cmc: bool,
    curl_rule_2_2mm_ok: bool,
    forb_peak_N: float,
    fixture_hits: int,
    self_hits: int,
    motion_min_loom_mm: float,
    wire_table_min_mm: float,
    wire_stand_min_mm: float | None = None,
) -> tuple[bool, bool]:
    """Unified fail-closed safety & clean verdict shared by ball and block replays."""
    safety_fail = bool(forb_peak_N > 1e-4 or fixture_hits > 0 or self_hits > 0)
    wire_clear = (
        motion_min_loom_mm > 0.0
        and wire_table_min_mm > 0.0
        and (wire_stand_min_mm is None or wire_stand_min_mm > 0.0)
    )
    clean_416 = bool(
        clean_whole_pickup_full_soft
        and within_60deg_cmc
        and curl_rule_2_2mm_ok
        and wire_clear
        and not safety_fail
    )
    return safety_fail, clean_416


def simulate_block_416(
    rig,
    inertials,
    data: dict,
    spec: BalancedSpec,
    *,
    cad,
    solids: audits.Solids,
    ref_loom_ctx,
    world_offset_mm: tuple[float, float, float] = (0.0, 0.0, 0.0),
    unpowered: bool = False,
    release: bool = False,
    mu: float | None = None,
    dt: float = 0.001,
    case_label: str = "nominal",
) -> dict:
    """Run unmodified MuJoCo physics for the locked `grip225` 10x24x90 mm 32 g standing block."""
    ob = spec.oblique
    grasp.check(rig, ob.trial)
    m = mj.MjModel.from_xml_string(
        xml(build_oblique_scene(rig, inertials, ob, world_offset_mm=world_offset_mm, mu=mu, cad=cad))
    )
    m.opt.timestep = dt
    if unpowered:
        m.opt.disableactuator = 1
    d = mj.MjData(m)
    joints, digits = rig.sk.JOINTS, rig.sk.DIGITS
    pre, grip = np.deg2rad(np.ravel(ob.trial.pre)), np.deg2rad(np.ravel(ob.trial.grip))
    hand_q = np.array([m.joint(j).qposadr[0] for j in joints])
    hand_v = np.array([m.joint(j).dofadr[0] for j in joints])
    d.qpos[hand_q] = pre
    n = round(END / dt)
    t = np.arange(n) * dt

    u_close = _ramp(t, CLOSE, PRELOAD)
    f_finger = monotone_sync_ramp(u_close, spec.f_finger_touch, spec.sync_u_target)
    f_thumb = monotone_sync_ramp(u_close, spec.f_thumb_touch, spec.sync_u_target)
    if release:
        rel_scale = 1.0 - _ramp(t, RELEASE_START, RELEASE_END)
        f_finger = f_finger * rel_scale
        f_thumb = f_thumb * rel_scale
    scale = np.empty((n, 20), dtype=float)
    scale[:, :16] = f_finger[:, None]
    scale[:, 16:] = f_thumb[:, None]
    targets = pre[None, :] + scale * (grip - pre)[None, :]

    app_axis = np.asarray(ob.approach_axis_world, dtype=float)
    stage_xyz = (
        -APPROACH * _ramp(t, START, CLOSE)[:, None] * app_axis[None, :]
        + LIFT * _ramp(t, RAISE, HOLD)[:, None] * np.array([[0.0, 0.0, 1.0]])
    )
    controls = np.column_stack((targets, stage_xyz))

    palm, obj, object_geom = m.body("palm").id, m.body("object").id, m.geom("object").id
    supports = {m.geom("table").id}
    groups = (*digits, "palm")
    group_idx = {
        i: groups.index(m.body(m.geom_bodyid[i]).name.split("_")[0])
        for i in range(m.ngeom)
        if i not in supports and i != object_geom
    }
    part_materials = {p["name"]: str(p.get("material") or "") for p in data["parts"]}

    mj.mj_forward(m, d)
    gap = min(
        mj.mj_geomDistance(m, d, i, object_geom, 0.3, None)
        for i in group_idx
        if (
            (m.geom_contype[i] & m.geom_conaffinity[object_geom])
            or (m.geom_contype[object_geom] & m.geom_conaffinity[i])
        )
    )
    initial_self_depth = max(
        (
            max(0.0, -c.dist)
            for c in d.contact
            if c.geom1 not in supports and c.geom2 not in supports and object_geom not in (c.geom1, c.geom2)
        ),
        default=0.0,
    )

    q, speed, torque = [np.empty((n, 20)) for _ in range(3)]
    wrist, center, rotation, palm_quat = np.empty((n, 3)), np.empty((n, 3)), np.empty((n, 4)), np.empty((n, 4))
    normal = np.zeros((n, len(groups)))
    supported, table_touch, self_depth, object_depth, hand_up = np.zeros((5, n))
    force, touches, self_pairs, brushed = np.zeros(6), [], {}, {}
    every_40ms = round(0.04 / dt)
    acc = StepContactAccumulator(dt, release=release)

    for i, ctrl in enumerate(controls):
        d.ctrl[:] = ctrl
        q[i], speed[i] = d.qpos[hand_q], d.qvel[hand_v]
        mj.mj_step(m, d)
        wrist[i], center[i], rotation[i], palm_quat[i] = d.xpos[palm], d.xpos[obj], d.xquat[obj], d.xquat[palm]
        torque[i] = d.actuator_force[:20]

        step_obj: dict[str, list] = {}
        step_fix: list[tuple[str, str, float, float]] = []
        step_self: list[tuple[str, str, str, str, float, float]] = []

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
                    touches.append((
                        t[i], m.geom(other).name, m.body(link).name, force[0],
                        local @ (c.pos - d.xpos[link]) / MM, local @ frame[0],
                        float(np.linalg.norm(force[1:3]) / force[0]),
                    ))
                if force[0] > 1e-4:
                    gname = m.geom(other).name
                    part_name = audits.part_of(gname) if gname.startswith("cad_") else gname
                    bname = m.body(m.geom_bodyid[other]).name
                    mat = part_materials.get(part_name, "")
                    bucket = audits.classify_contact_part(part_name, mat)
                    cur = step_obj.get(part_name)
                    if cur is None:
                        step_obj[part_name] = [bname, mat, bucket, float(force[0]), depth_mm]
                    else:
                        cur[3] += float(force[0])
                        if depth_mm > cur[4]:
                            cur[4] = depth_mm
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
                self_pairs[pair] = max(self_pairs.get(pair, 0.0), depth_mm)
                mj.mj_contactForce(m, d, k, force)
                step_self.append((ga, gb, ba, bb, float(force[0]), depth_mm))

        acc.record_step(float(t[i]), {k: tuple(val) for k, val in step_obj.items()}, step_fix, step_self)

    if np.any(d.warning.number) or not np.isclose(d.time, END, atol=dt):
        raise RuntimeError(f"{ob.name}: MuJoCo warning or reset {d.warning.number}")
    v = dict(
        t=t, q=q, speed=speed, torque=torque, wrist=wrist, center=center, rotation=rotation, normal=normal,
        supported=supported, table_touch=table_touch, self_depth=self_depth, object_depth=object_depth,
        start_gap=gap, initial_self_depth=initial_self_depth, hand_up=hand_up, palm_quat=d.xquat[palm].copy(),
        touches=touches, self_pairs=self_pairs, brushed=brushed, loads=None,
    )
    sc = score.score(rig, ob.trial, case_label, v)
    ta = audits.audit(rig, solids, ob.trial, v, samples=12)
    hc = clean_grasp_verdict(sc, ta)
    ht = classify_tips_only_verdict(sc, ta)
    wp = evaluate_whole_pickup(v, acc, sc, hc, ht, ta["path"], release=release)
    contacts = wp["full_sequence_contacts"]
    b = contacts["buckets"]

    max_cmd_cmc = round(float(np.rad2deg(targets[:, 17]).max()), 3)
    max_act_cmc = round(float(max(np.rad2deg(q[:, 17]).max(), np.rad2deg(d.qpos[hand_q[17]]))), 3)
    within_60 = bool(max_cmd_cmc <= CMC_RESERVE_MAX_DEG and max_act_cmc <= CMC_RESERVE_MAX_DEG)
    mere_lift = bool(sc["end_lift_mm"] >= 40.0)

    curl = measure_trajectory_curl_gaps(
        rig, np.asarray(ob.trial.pre), np.asarray(ob.trial.grip), targets, q, d.qpos[hand_q], dt
    )

    r_names, r_bodies, r_bvhs, r_bounds, blk_fcl, blk_r_mm = ref_loom_ctx
    wire_clr = compute_motion_min_ref_clearances_mm(
        rig, r_names, r_bodies, r_bvhs, r_bounds, blk_fcl, blk_r_mm,
        q, wrist, palm_quat, center, rotation, _motion_sample_pairs(n, dt), stand_mm=0.0,
    )

    abs_tq = np.abs(torque)
    rms_tq = np.sqrt(np.mean(torque * torque, axis=0))
    finger_slices = dict(index=slice(0, 4), middle=slice(4, 8), ring=slice(8, 12), little=slice(12, 16), thumb=slice(16, 20))
    fpk = {fn: round(float(abs_tq[:, sl].max()), 4) for fn, sl in finger_slices.items()}
    frms = {fn: round(float(rms_tq[sl].max()), 4) for fn, sl in finger_slices.items()}

    forb_peak = (
        float(b.get("clearance_hood", {}).get("peak_normal_N", 0.0))
        + float(b.get("backing_or_hardware", {}).get("peak_normal_N", 0.0))
        + float(b.get("nail", {}).get("peak_normal_N", 0.0))
        + float(b.get("other_hard_part", {}).get("peak_normal_N", 0.0))
    )
    fix_hits = len(require_contact_list(contacts, "hand_fixture_contacts"))
    self_hits = len(require_contact_list(contacts, "hand_self_contacts"))
    safety_fail, clean_416 = evaluate_safety_and_clean(
        clean_whole_pickup_full_soft=bool(wp["clean_whole_pickup_full_soft"]),
        within_60deg_cmc=within_60,
        curl_rule_2_2mm_ok=bool(curl["curl_rule_2_2mm_ok"]),
        forb_peak_N=forb_peak,
        fixture_hits=fix_hits,
        self_hits=self_hits,
        motion_min_loom_mm=float(wire_clr["motion_min_loom_mm"]),
        wire_table_min_mm=float(wire_clr["wire_table_min_mm"]),
        wire_stand_min_mm=wire_clr["wire_stand_min_mm"],
    )

    return dict(
        candidate=ob.name,
        case=case_label,
        clean_working_416=clean_416,
        clean_whole_pickup_full_soft=bool(wp["clean_whole_pickup_full_soft"]),
        sim_retained=bool(sc["retained"]),
        mere_lift_40mm=mere_lift,
        safety_contact_failure=safety_fail,
        within_60deg_cmc=within_60,
        max_cmd_thumb_cmc_deg=max_cmd_cmc,
        max_actual_thumb_cmc_deg=max_act_cmc,
        no_go_reasons="; ".join(wp["no_go_reasons"]),
        end_lift_mm=sc["end_lift_mm"],
        max_slip_mm=sc["max_slip_mm"],
        max_rotation_deg=sc["max_rotation_deg"],
        peak_torque_Nm=sc["peak_torque_Nm"],
        end_normal_N=sc["end_normal_N"],
        prelift_rot_deg=wp["prelift_kinematics"]["prelift_max_rotation_deg"],
        prelift_disp_mm=wp["prelift_kinematics"]["prelift_max_displacement_mm"],
        soft_impulse_frac=b.get("soft_elastomer_pad", {}).get("impulse_fraction", 0.0),
        forb_peak_N=round(forb_peak, 4),
        fixture_hits=fix_hits,
        self_hits=self_hits,
        **curl,
        **wire_clr,
        pk_index_Nm=fpk["index"],
        rms_index_Nm=frms["index"],
        pk_middle_Nm=fpk["middle"],
        rms_middle_Nm=frms["middle"],
        pk_ring_Nm=fpk["ring"],
        rms_ring_Nm=frms["ring"],
        pk_little_Nm=fpk["little"],
        rms_little_Nm=frms["little"],
        pk_thumb_Nm=fpk["thumb"],
        rms_thumb_Nm=frms["thumb"],
    )


def _write_csv(path: Path, rows: list[dict]) -> None:
    if not rows:
        return
    with path.open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, list(rows[0].keys()), lineterminator="\n")
        w.writeheader()
        w.writerows(rows)


def _controls_verdict(ctrl_rows: list[dict]) -> dict:
    by = {r["case"]: r for r in ctrl_rows}
    limp = by["unpowered_limp"]
    zfric = by["zero_friction_mu0.001"]
    half = by["half_step_dt0.0005"]
    return dict(
        unpowered_limp_dropped=bool((not limp["sim_retained"]) and float(limp["peak_torque_Nm"]) == 0.0),
        zero_friction_dropped=bool((not zfric["sim_retained"]) and float(zfric["end_lift_mm"]) < 15.0),
        half_step_clean=bool(half["clean_working_416"]),
        controls_ok=bool(
            (not limp["sim_retained"])
            and float(limp["peak_torque_Nm"]) == 0.0
            and (not zfric["sim_retained"])
            and float(zfric["end_lift_mm"]) < 15.0
            and bool(half["clean_working_416"])
        ),
    )


def run_replay(
    manifest_path: Path,
    *,
    expected_manifest_sha256: str,
    out_dir: Path,
    mode: str = "full",
    expected_skeleton_sha256: str | None = None,
    expected_wire_stamp: str | None = None,
    bare_parent: Path | None = None,
    bare_sha256: str | None = None,
    plate_parent: Path | None = None,
    plate_sha256: str | None = None,
) -> dict:
    """Run deterministic replay of both locked Option C grips on a verified 416 working manifest."""
    if mode not in ("nominal", "full"):
        raise ValueError(f"Unsupported mode {mode!r}; expected 'nominal' or 'full'")

    t0 = monotonic()
    locked_hashes = verify_locked_integrity()
    rig = rigs.load("slim")
    data416, pieces416, cov416, proof = load_verified_working_416(
        rig,
        manifest_path,
        expected_manifest_sha256=expected_manifest_sha256,
        expected_skeleton_sha256=expected_skeleton_sha256,
        expected_wire_stamp=expected_wire_stamp,
        bare_parent=bare_parent,
        bare_sha256=bare_sha256,
        plate_parent=plate_parent,
        plate_sha256=plate_sha256,
    )

    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)

    inert416 = inertia.resolve(rig, data416)
    solids416 = audits.Solids(data416)
    cad416 = sim_replay.contacts(rig, pieces416)

    ball_spec = build_locked_ball_spec()
    blk_spec = build_locked_block_spec()

    ref_names, ref_bodies, ref_bvhs, _ = build_reference_loom_fcl(data416)
    if len(ref_names) != EXPECTED_REFERENCE_PARTS:
        raise ValueError(f"Expected {EXPECTED_REFERENCE_PARTS} reference bodies, got {len(ref_names)}")
    ref_bounds = build_ref_loom_bounds(data416, ref_names)

    ball_fcl = object_fcl(ball_spec.trial)
    ball_r_mm = float(ball_spec.trial.size_mm[0])
    blk_fcl = object_fcl(blk_spec.oblique.trial)
    blk_ref_ctx = (ref_names, ref_bodies, ref_bvhs, ref_bounds, blk_fcl, float(np.linalg.norm([5.0, 12.0, 45.0])))

    def _run_ball(clbl: str, off_kw=None, **kw) -> dict:
        kin: dict = {}
        rb, _, _ = simulate_oblique_ball(
            rig, inert416, data416, ball_spec, cad=cad416, solids=solids416,
            off_kw=off_kw, case_label=clbl, kinematics_out=kin, **kw,
        )
        curl = measure_trajectory_curl_gaps(
            rig, np.asarray(ball_spec.trial.pre), np.asarray(ball_spec.trial.grip),
            kin["targets"], kin["q"], kin["q_final"], float(kin["dt"]),
        )
        wire_clr = compute_motion_min_ref_clearances_mm(
            rig, ref_names, ref_bodies, ref_bvhs, ref_bounds, ball_fcl, ball_r_mm,
            kin["q"], kin["wrist"], kin["palm_quat"], kin["center"], kin["rotation"],
            _motion_sample_pairs(len(kin["q"]), float(kin["dt"])),
            stand_mm=float(ball_spec.trial.stand_mm),
        )
        forb_peak = (
            float(rb["hood_peak_N"]) + float(rb["stator_peak_N"]) + float(rb["nail_peak_N"]) + float(rb["metal_peak_N"])
        )
        safety_fail, clean_416 = evaluate_safety_and_clean(
            clean_whole_pickup_full_soft=bool(rb["clean_whole_pickup_full_soft"]),
            within_60deg_cmc=bool(rb["within_60deg_cmc"]),
            curl_rule_2_2mm_ok=bool(curl["curl_rule_2_2mm_ok"]),
            forb_peak_N=forb_peak,
            fixture_hits=int(rb["fixture_hits"]),
            self_hits=int(rb["self_hits"]),
            motion_min_loom_mm=float(wire_clr["motion_min_loom_mm"]),
            wire_table_min_mm=float(wire_clr["wire_table_min_mm"]),
            wire_stand_min_mm=wire_clr["wire_stand_min_mm"],
        )
        rb["forb_peak_N"] = round(forb_peak, 4)
        rb["safety_contact_failure"] = safety_fail
        rb.update(curl)
        rb.update(wire_clr)
        rb["clean_working_416"] = clean_416
        return rb

    # 1. Locked grip224 ball (nominal + 32 deterministic repeat cases + 3 controls)
    ball_cases = [("nominal", None)] + ([(c, kw) for c, kw in BLIND32_BALL_GRIP224] if mode == "full" else [])
    ball_rows = [_run_ball(clbl, kw) for clbl, kw in ball_cases]
    ball_ctrl_rows = [_run_ball(clbl, None, **kw) for clbl, kw in CONTROL_SPEC]

    # 2. Locked grip225 block (nominal + 16 deterministic repeat cases + 3 controls)
    blk_cases = [("nominal", (0.0, 0.0, 0.0))] + (list(BLIND16_BLOCK_GRIP225) if mode == "full" else [])
    blk_rows = [
        simulate_block_416(
            rig, inert416, data416, blk_spec, cad=cad416, solids=solids416,
            ref_loom_ctx=blk_ref_ctx, world_offset_mm=off, case_label=clbl,
        )
        for clbl, off in blk_cases
    ]
    blk_ctrl_rows = [
        simulate_block_416(
            rig, inert416, data416, blk_spec, cad=cad416, solids=solids416,
            ref_loom_ctx=blk_ref_ctx, case_label=clbl, **kw,
        )
        for clbl, kw in CONTROL_SPEC
    ]

    _write_csv(out_dir / "replay_ball_cases.csv", ball_rows)
    _write_csv(out_dir / "replay_ball_controls.csv", ball_ctrl_rows)
    _write_csv(out_dir / "replay_block_cases.csv", blk_rows)
    _write_csv(out_dir / "replay_block_controls.csv", blk_ctrl_rows)

    ball_drops = [r["case"] for r in ball_rows[1:] if not r["clean_working_416"]]
    blk_drops = [r["case"] for r in blk_rows[1:] if not r["clean_working_416"]]
    ball_ctrl_summary = _controls_verdict(ball_ctrl_rows)
    blk_ctrl_summary = _controls_verdict(blk_ctrl_rows)

    summary = dict(
        schema=SCHEMA,
        analysis_only_simulation=True,
        eligible_or_publishable=False,
        controller_or_hardware_claim=False,
        deterministic_repeat_of_locked_splits=True,
        assumptions_and_limitations={
            "friction_mu_nominal": FRICTION_MU_NOMINAL,
            "friction_note": "Assumed nominal MuJoCo elastomer friction mu=0.25; untested on physical hardware.",
            "thermal_or_current_model": None,
            "hardware_status": "Analysis-only rigid/MuJoCo simulation; NOT motor commands or hardware qualification.",
            "split_status": "Deterministic repeats of locked grip224 (32 ball) and grip225 (16 block) splits, not new unseen splits.",
            "sampling_discretization": (
                f"55-body reference wire/tap clearances (vs object, table, and stand) are evaluated at "
                f"{APPROACH_SAMPLE_S*1000:.0f} ms during approach [START..CLOSE] and {MOTION_SAMPLE_S*1000:.0f} ms "
                f"during [CLOSE..END] plus final step; time-resolved curl gap is evaluated at {CURL_SAMPLE_S*1000:.0f} ms "
                f"plus final post-step q. Reference bodies use neutral-exported rigid meshes placed on link frames "
                f"(not deformable moving-loom B-reps). Discrete sampling is not a continuous swept-volume proof."
            ),
        },
        mode=mode,
        wall_s=round(monotonic() - t0, 2),
        mujoco_version=mj.__version__,
        geometry_id=rig.geometry_id(),
        manifest_sha256=proof["manifest_sha256"],
        working_hand_proof=proof,
        collision_coverage=cov416,
        locked_hashes=locked_hashes,
        prior_historical_benchmark=PRIOR_HISTORICAL_BENCHMARK,
        ball_replay=dict(
            candidate_id=ball_spec.name,
            nominal_clean=bool(ball_rows[0]["clean_working_416"]),
            blind_clean=sum(bool(r["clean_working_416"]) for r in ball_rows[1:]),
            blind_total=len(ball_rows) - 1,
            failed_cases=ball_drops,
            safety_contact_failures=sum(bool(r["safety_contact_failure"]) for r in ball_rows),
            max_actual_cmc_deg=max(float(r["max_actual_thumb_cmc_deg"]) for r in ball_rows),
            planned_min_curl_gap_mm=min(float(r["planned_min_curl_gap_mm"]) for r in ball_rows),
            actual_min_curl_gap_mm=min(float(r["actual_min_curl_gap_mm"]) for r in ball_rows),
            min_approach_loom_mm=min(float(r["approach_min_loom_mm"]) for r in ball_rows),
            min_motion_loom_mm=min(float(r["motion_min_loom_mm"]) for r in ball_rows),
            min_wire_stand_mm=min(float(r["wire_stand_min_mm"]) for r in ball_rows),
            min_wire_table_mm=min(float(r["wire_table_min_mm"]) for r in ball_rows),
            controls=ball_ctrl_summary,
        ),
        block_replay=dict(
            candidate_id=blk_spec.oblique.name,
            nominal_clean=bool(blk_rows[0]["clean_working_416"]),
            blind_clean=sum(bool(r["clean_working_416"]) for r in blk_rows[1:]),
            blind_total=len(blk_rows) - 1,
            failed_cases=blk_drops,
            safety_contact_failures=sum(bool(r["safety_contact_failure"]) for r in blk_rows),
            max_actual_cmc_deg=max(float(r["max_actual_thumb_cmc_deg"]) for r in blk_rows),
            planned_min_curl_gap_mm=min(float(r["planned_min_curl_gap_mm"]) for r in blk_rows),
            actual_min_curl_gap_mm=min(float(r["actual_min_curl_gap_mm"]) for r in blk_rows),
            min_approach_loom_mm=min(float(r["approach_min_loom_mm"]) for r in blk_rows),
            min_motion_loom_mm=min(float(r["motion_min_loom_mm"]) for r in blk_rows),
            min_wire_table_mm=min(float(r["wire_table_min_mm"]) for r in blk_rows),
            controls=blk_ctrl_summary,
        ),
    )
    (out_dir / "working_grip_summary.json").write_text(
        json.dumps(summary, indent=2, allow_nan=False) + "\n", encoding="utf-8"
    )
    print(
        f"WORKING_GRIP ({mode}) DONE in {summary['wall_s']}s | "
        f"ball={summary['ball_replay']['nominal_clean']} ({summary['ball_replay']['blind_clean']}/{summary['ball_replay']['blind_total']}, ctrls={ball_ctrl_summary['controls_ok']}) | "
        f"block={summary['block_replay']['nominal_clean']} ({summary['block_replay']['blind_clean']}/{summary['block_replay']['blind_total']}, ctrls={blk_ctrl_summary['controls_ok']})",
        flush=True,
    )
    return summary


def main(argv=None) -> None:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--manifest", type=Path, required=True, help="Unified 416-part tools.working_hand manifest.json")
    p.add_argument("--expected-manifest-sha256", required=True, help="Full 64-hex SHA-256 of manifest.json")
    p.add_argument("--expected-skeleton-sha256", default=None, help="Optional explicit 64-hex skeleton SHA-256")
    p.add_argument("--expected-wire-stamp", default=None, help="Optional explicit wire stamp from tools.working_hand")
    p.add_argument("--bare-parent", type=Path, default=None, help="Optional bare parent export dir for full tools.working_hand.verify")
    p.add_argument("--bare-sha256", default=None, help="Optional 64-hex SHA-256 of bare parent manifest.json")
    p.add_argument("--plate-parent", type=Path, default=None, help="Optional Plate parent export dir for full tools.working_hand.verify")
    p.add_argument("--plate-sha256", default=None, help="Optional 64-hex SHA-256 of Plate parent manifest.json")
    p.add_argument("--mode", choices=("nominal", "full"), default="full", help="nominal (2 nominals + 6 controls) or full (+32 ball +16 block)")
    p.add_argument("--out", type=Path, required=True, help="Output directory for CSVs and working_grip_summary.json")
    args = p.parse_args(argv)
    run_replay(
        args.manifest,
        expected_manifest_sha256=args.expected_manifest_sha256,
        out_dir=args.out,
        mode=args.mode,
        expected_skeleton_sha256=args.expected_skeleton_sha256,
        expected_wire_stamp=args.expected_wire_stamp,
        bare_parent=args.bare_parent,
        bare_sha256=args.bare_sha256,
        plate_parent=args.plate_parent,
        plate_sha256=args.plate_sha256,
    )


if __name__ == "__main__":
    main()
