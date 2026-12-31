"""Pad-first, contact-synchronized top/oblique search for the standing 10x24x90 mm card (`cardbalance170`).

Builds on `card_oblique` while directly targeting the two physical blockers found on historic `master58`:
  1) `plate_thumb_ip_shell` clearance-hood contact: resolved by surface-nearest-point card centering +
     pad-first thumb distal orientation / yaw + hard Stage-1 FK/FCL pad-first gate (`d_shell >= 2.0 mm`,
     `min_non_pulp >= 0.25 mm` at the exact 10 mm touch pose).
  2) `prelift_excessive_rotation` (>25 deg): resolved by lowering `z_grab` closer to card CoM (45 mm),
     balancing vertical couple (`pad_dZ ~ 0 mm`), and synchronizing actual thumb vs finger contact time
     inside the UNMODIFIED `[CLOSE=0.75, PRELOAD=1.50]` window via piecewise-linear monotone per-digit
     ramps computed strictly from FK touch fractions.

Preserves untouched:
  - Standing card (`10x24x90 mm`, `32 g`, `stand_mm=0`, freejoint on table `z=0`)
  - Gravity (`-9.81 Z`), torque cap (`0.21 N*m`), calibrated friction (`mu=0.25`), timing envelope
    (`START=0.20, CLOSE=0.75, PRELOAD=1.50, RAISE=1.80, HOLD=2.55, END=4.55`), `45 mm` free linear
    approach, `60 mm` lift, and all `1000 Hz` `whole_pickup` + `score.score` criteria.

    OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 NUMEXPR_NUM_THREADS=1 \
    nice -n 15 python -m slim.simulation.search.card_balance.search \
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

import fcl
import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from simulation.model import xml
from ... import audit as audits, grasp, inertia, replay, rig as rigs, score
from ...comparative import clean_grasp_verdict
from ...grasp import (
    APPROACH, CLOSE, END, HOLD, LIFT, PRELOAD, RAISE, RELEASE_END, RELEASE_START, START,
    Trial, _ramp, dump,
)
from ...rig import CONTACT, MM
from ...tips_only.compare import classify_tips_only_verdict
from ...trial_replay.recorder import _validate_manifest_header, phase_at
from ...trial_replay.whole_pickup import StepContactAccumulator, evaluate_whole_pickup
from ..card_oblique.search import (
    HELD_OUT_WORLD as OBLIQUE165_HELD_OUT,
    ObliqueSpec,
    TRAIN_WORLD_2MM,
    _rows_allowed,
    _trial_from_dict,
    build_oblique_scene,
    compute_level_wrist_orientation,
)
from ..geometry import object_fcl
from ..robustness import build_reference_loom_fcl


# Brand-new disjoint held-out oblique world offsets (disjoint from TRAIN_WORLD_2MM AND oblique165 HELD_OUT_WORLD)
NEW_HELD_OUT_CARD170: tuple[tuple[str, tuple[float, float, float]], ...] = (
    ("ho170_x+1.4_y-1.0_z+1.0", (1.4, -1.0, 1.0)),
    ("ho170_x-1.4_y+1.0_z-1.0", (-1.4, 1.0, -1.0)),
    ("ho170_x+1.6_y+1.2_z-0.6", (1.6, 1.2, -0.6)),
    ("ho170_x-1.6_y-1.2_z+0.6", (-1.6, -1.2, 0.6)),
    ("ho170_x+0.6_y-1.6_z-1.4", (0.6, -1.6, -1.4)),
    ("ho170_x-0.6_y+1.6_z+1.4", (-0.6, 1.6, 1.4)),
)


@dataclass(frozen=True)
class BalancedSpec:
    """Pad-first oblique wrist pose + FK-synchronized per-digit closing fractions inside [CLOSE, PRELOAD]."""
    oblique: ObliqueSpec
    yaw_deg: float
    f_finger_touch: float  # normalized ramp fraction in (0, 1) where index/middle soft pad hits card
    f_thumb_touch: float   # normalized ramp fraction in (0, 1) where thumb_ip_pad hits card
    sync_u_target: float   # normalized time u in (0, 1) inside [CLOSE, PRELOAD] where both pads meet card


def monotone_sync_ramp(u: np.ndarray, f_touch: float, u_sync: float = 0.55) -> np.ndarray:
    """Smoothly piecewise-linear monotone map u in [0, 1] -> f in [0, 1] such that f(u_sync) == f_touch."""
    f_t = float(np.clip(f_touch, 0.10, 0.90))
    u_s = float(np.clip(u_sync, 0.25, 0.80))
    out = np.where(
        u <= u_s,
        (f_t / u_s) * u,
        f_t + ((1.0 - f_t) / (1.0 - u_s)) * (u - u_s),
    )
    return np.clip(out, 0.0, 1.0)


def balanced_fingerprint(spec: BalancedSpec) -> str:
    payload = json.dumps(dict(
        trial=dump(spec.oblique.trial),
        r=np.asarray(spec.oblique.r_world_from_palm).round(6).tolist(),
        app=np.asarray(spec.oblique.approach_axis_world).round(6).tolist(),
        w=np.asarray(spec.oblique.wrist_arrived_world_mm).round(3).tolist(),
        yaw=round(spec.yaw_deg, 2),
        ff=round(spec.f_finger_touch, 4),
        ft=round(spec.f_thumb_touch, 4),
        us=round(spec.sync_u_target, 3),
    ), sort_keys=True, separators=(",", ":")).encode()
    return sha256(payload).hexdigest()


def _find_fk_touch_fraction(rig, bvh_pad, body_name: str, q_pre: np.ndarray, q_grip: np.ndarray, obj_card) -> float:
    """Binary-search f in [0, 1] along linear q(f) = (1-f)*q_pre + f*q_grip where pad FCL distance hits 0."""
    req = fcl.DistanceRequest(enable_nearest_points=False)
    lo, hi = 0.0, 1.0
    for _ in range(8):
        mid = 0.5 * (lo + hi)
        fg = rig.sk.frames(rig.named((1.0 - mid) * q_pre + mid * q_grip))
        tf = fg[body_name]
        bvh_pad.setTransform(fcl.Transform(tf[:3, :3], tf[:3, 3]))
        d = float(fcl.distance(bvh_pad, obj_card, req, fcl.DistanceResult()))
        if d > 0.05:
            lo = mid
        else:
            hi = mid
    return round(0.5 * (lo + hi), 4)


def generate_and_screen_pad_first_candidates(
    rig, data: dict, solids: audits.Solids, bare_rob_sphere: Trial, *, max_keep: int = 16
) -> tuple[list[dict], list[tuple[BalancedSpec, dict]]]:
    """Stage-1 pure FK/FCL/loom pad-first generator & screener BEFORE any MuJoCo physics."""
    b_pre = np.ravel(bare_rob_sphere.pre).astype(float)
    b_grip = np.ravel(bare_rob_sphere.grip).astype(float)
    part_mat = {p["name"]: str(p.get("material") or "") for p in data["parts"]}
    non_pulp = [n for n in solids.names if audits.classify_contact_part(n, part_mat.get(n, "")) != "soft_elastomer_pad"]
    ref_names, ref_bodies, ref_bvhs, _ = build_reference_loom_fcl(data)
    solids.place(rig.sk.frames())
    mated_solids = solids.meeting()

    card_template = Trial(
        name="lateral", shape="box", size_mm=(5.0, 12.0, 45.0), mass_g=32.0,
        center_mm=(0.0, 0.0, 0.0), pre=bare_rob_sphere.pre, grip=bare_rob_sphere.grip,
        digits=("index", "middle", "thumb"), across=False, stand_mm=0.0, geometry_id=rig.geometry_id(),
    )
    card_fcl = object_fcl(card_template)
    card_w = np.array([0.0, 0.0, 45.0])
    req_np = fcl.DistanceRequest(enable_nearest_points=True)
    req = fcl.DistanceRequest(enable_nearest_points=False)
    bvh_ix, bvh_th = solids.bvh["plate_index_dip_cup"], solids.bvh["thumb_ip_pad"]
    bvh_sh = solids.bvh["plate_thumb_ip_shell"]

    all_rows: list[dict] = []
    survivors: list[tuple[BalancedSpec, dict]] = []

    # Focused, physics-grounded sweep around the pad-first sweet spot (th_abd=-10, th_cmc=+6..+12, th_ip=-10..+5)
    for use_mid in (False, True):
        fam = "pinch2" if not use_mid else "tripod"
        for th_abd, th_cmc, th_ip in (
            (-10.0, 10.0, -10.0),
            (-10.0, 10.0, 0.0),
            (-10.0, 6.0, -10.0),
            (-6.0, 10.0, -10.0),
            (-10.0, 14.0, -10.0),
        ):
            # Step 1: Binary search td_touch where soft pad surface gap == 10.0 mm
            lo, hi = 12.0, 32.0
            for _ in range(7):
                mid_td = 0.5 * (lo + hi)
                g = b_grip.copy()
                for idx in (1, 2): g[idx] += 0.5 * mid_td
                g[3] += 0.4 * mid_td
                if use_mid:
                    for idx in (5, 6): g[idx] += 0.5 * mid_td
                    g[7] += 0.4 * mid_td
                else:
                    g[5], g[6], g[7] = 15.0, 20.0, 10.0
                g[16] += th_abd; g[17] += th_cmc; g[19] = th_ip
                fg = rig.sk.frames(rig.named(np.ravel(_rows_allowed(rig, g))))
                tf_ix, tf_th = fg["index_dip"], fg["thumb_ip"]
                bvh_ix.setTransform(fcl.Transform(tf_ix[:3, :3], tf_ix[:3, 3]))
                bvh_th.setTransform(fcl.Transform(tf_th[:3, :3], tf_th[:3, 3]))
                res = fcl.DistanceResult()
                d_gap = float(fcl.distance(bvh_ix, bvh_th, req_np, res))
                if d_gap > 10.0: lo = mid_td
                else: hi = mid_td
            if not (9.4 <= d_gap <= 10.6):
                continue
            pt_ix, pt_th = np.asarray(res.nearest_points[0]), np.asarray(res.nearest_points[1])
            mid_p = 0.5 * (pt_ix + pt_th)
            q_touch = np.ravel(_rows_allowed(rig, g))

            # Build actual commanded grip = moderate squeeze past touch (non-saturated torque, ~2.2-3.4 N normal)
            for squeeze_deg in (1.6, 2.4, 3.2):
                g_cmd = g.copy()
                for idx in (1, 2): g_cmd[idx] += 0.5 * squeeze_deg
                g_cmd[3] += 0.4 * squeeze_deg
                if use_mid:
                    for idx in (5, 6): g_cmd[idx] += 0.5 * squeeze_deg
                    g_cmd[7] += 0.4 * squeeze_deg
                # Gentle thumb opposition preload so thumb shares squeeze without saturating 0.21 N*m
                g_cmd[16] += 0.8
                g_cmd[17] -= 0.8

                p_cmd = b_pre.copy()
                if not use_mid:
                    p_cmd[5], p_cmd[6], p_cmd[7] = 15.0, 20.0, 10.0
                # Open thumb pre symmetrically around touch so both sides travel similar distance
                p_cmd[16] = max(0.0, g_cmd[16] - 8.0)
                p_cmd[17] = g_cmd[17] + 8.0
                p_cmd[19] = th_ip

                pre_rows = _rows_allowed(rig, p_cmd)
                grip_rows = _rows_allowed(rig, g_cmd)
                digits = ("index", "middle", "thumb") if use_mid else ("index", "thumb")
                tr = replace(card_template, pre=pre_rows, grip=grip_rows, digits=digits)
                try:
                    grasp.check(rig, tr)
                except ValueError:
                    continue

                # Check self clashes along pre -> grip
                q_pre, q_grip = np.ravel(pre_rows), np.ravel(grip_rows)
                max_self = 0
                for frac in (0.0, 0.5, 1.0):
                    solids.place(rig.sk.frames(rig.named((1.0 - frac) * q_pre + frac * q_grip)))
                    max_self = max(max_self, len(solids.meeting() - mated_solids))
                if max_self > 0:
                    continue

                # Place solids at exact 10 mm touch pose for pad-first clearance audit
                fg_touch = rig.sk.frames(rig.named(q_touch))
                solids.place(fg_touch)
                bvh_sh.setTransform(fcl.Transform(fg_touch["thumb_ip"][:3, :3], fg_touch["thumb_ip"][:3, 3]))

                for tilt_deg in (20.0, 30.0):
                    R0, _ = compute_level_wrist_orientation(pt_ix, pt_th, tilt_deg=tilt_deg)
                    for yaw_deg in (10.0, 18.0):
                        R = Rotation.from_euler("z", yaw_deg, degrees=True).as_matrix() @ R0
                        # Approach axis stays world +Z tilted by tilt_deg (pure top/oblique descent)
                        app_axis = R0 @ np.array([0.0, 0.0, 1.0]) if False else Rotation.from_euler("x", tilt_deg, degrees=True).as_matrix() @ np.array([0.0, 0.0, 1.0])
                        app_axis = app_axis / np.linalg.norm(app_axis)
                        for z_grab in (58.0, 68.0):
                            w_arr = np.array([0.0, 0.0, z_grab]) - R @ mid_p
                            obj_touch = fcl.CollisionObject(card_fcl, fcl.Transform(R.T, R.T @ (card_w - w_arr)))
                            d_shell = float(fcl.distance(bvh_sh, obj_touch, req, fcl.DistanceResult()))
                            if d_shell < 2.0:
                                continue
                            d_np, nm_np = min((float(fcl.distance(solids.bvh[n], obj_touch, req, fcl.DistanceResult())), n) for n in non_pulp)
                            if d_np < 0.25:
                                continue

                            # Check 45 mm free approach clearance at pre + table clearance
                            fg_pre = rig.sk.frames(rig.named(q_pre))
                            solids.place(fg_pre)
                            min_app_card = float("inf")
                            for s_mm in (45.0, 22.5, 0.0):
                                w_s = w_arr + s_mm * app_axis
                                obj_s = fcl.CollisionObject(card_fcl, fcl.Transform(R.T, R.T @ (card_w - w_s)))
                                for nm in solids.names:
                                    d = float(fcl.distance(solids.bvh[nm], obj_s, req, fcl.DistanceResult()))
                                    if d < min_app_card:
                                        min_app_card = d
                            # Lowest solid Z at arrived pre
                            min_table_z = float("inf")
                            for nm in solids.names:
                                tf = fg_pre[solids.parts[nm]]
                                bnd = solids.mesh[nm].bounds
                                corners = np.array([[bnd[ix, 0], bnd[iy, 1], bnd[iz, 2]]
                                                    for ix in (0, 1) for iy in (0, 1) for iz in (0, 1)])
                                cw = (corners @ tf[:3, :3].T + tf[:3, 3]) @ R.T + w_arr
                                min_table_z = min(min_table_z, float(cw[:, 2].min()))

                            # Static 55-part loom clearance at touch
                            min_loom, near_loom = float("inf"), ""
                            for rn in ref_names:
                                tf = fg_touch[ref_bodies[rn]]
                                ref_bvhs[rn].setTransform(fcl.Transform(tf[:3, :3], tf[:3, 3]))
                                d = float(fcl.distance(ref_bvhs[rn], obj_touch, req, fcl.DistanceResult()))
                                if d < min_loom:
                                    min_loom, near_loom = d, rn

                            # Restore solids at touch for next iteration
                            solids.place(fg_touch)
                            passed = (min_app_card >= 2.0 and min_table_z >= 5.0 and min_loom >= 1.0)
                            # Compute exact FK touch fractions for contact synchronization
                            f_ix = _find_fk_touch_fraction(rig, bvh_ix, "index_dip", q_pre, q_grip, obj_touch)
                            f_th = _find_fk_touch_fraction(rig, bvh_th, "thumb_ip", q_pre, q_grip, obj_touch)
                            # Restore touch transforms on bvh_ix/bvh_th
                            solids.place(fg_touch)

                            cname = f"{fam}_a{int(th_abd)}_c{int(th_cmc)}_i{int(th_ip)}_sq{int(squeeze_deg*10)}_t{int(tilt_deg)}_y{int(yaw_deg)}_z{int(z_grab)}"
                            ob = ObliqueSpec(
                                name=cname, trial=tr,
                                r_world_from_palm=tuple(tuple(float(v) for v in row) for row in R),
                                approach_axis_world=tuple(float(v) for v in app_axis),
                                wrist_arrived_world_mm=tuple(round(float(v), 3) for v in w_arr),
                                tilt_deg=tilt_deg, z_grab_mm=z_grab,
                            )
                            bs = BalancedSpec(oblique=ob, yaw_deg=yaw_deg, f_finger_touch=f_ix, f_thumb_touch=f_th, sync_u_target=0.55)
                            dz_mm = float((R @ (pt_th - pt_ix))[2])
                            row = dict(
                                candidate=cname, passed=passed, family=fam, tilt_deg=tilt_deg, yaw_deg=yaw_deg,
                                z_grab_mm=z_grab, squeeze_deg=squeeze_deg, d_shell_mm=round(d_shell, 3),
                                min_non_pulp_mm=round(d_np, 3), nearest_non_pulp=nm_np,
                                approach_min_card_mm=round(min_app_card, 3), min_table_z_mm=round(min_table_z, 2),
                                min_loom_mm=round(min_loom, 3), nearest_loom=near_loom, pad_dZ_mm=round(dz_mm, 3),
                                f_finger_touch=f_ix, f_thumb_touch=f_th,
                            )
                            all_rows.append(row)
                            if passed:
                                survivors.append((bs, row))

    # Prioritize highest pad-first clearance & balanced pinch2/tripod diversity up to max_keep
    survivors.sort(key=lambda pair: (pair[1]["min_non_pulp_mm"], pair[1]["d_shell_mm"], -pair[1]["z_grab_mm"]), reverse=True)
    # Keep balanced mix of pinch2 and tripod if both exist
    p2 = [s for s in survivors if s[1]["family"] == "pinch2"][:max_keep // 2]
    tr3 = [s for s in survivors if s[1]["family"] == "tripod"][:max_keep - len(p2)]
    kept = p2 + tr3
    if len(kept) < max_keep:
        used = {s[0].oblique.name for s in kept}
        kept.extend([s for s in survivors if s[0].oblique.name not in used][:max_keep - len(kept)])
    return all_rows, kept


def simulate_balanced(
    rig, inertials, data, spec: BalancedSpec, *, cad, solids: audits.Solids,
    world_offset_mm=(0.0, 0.0, 0.0), unpowered: bool = False, release: bool = False,
    mu=None, dt: float = 0.001, case_label: str = "nominal", record_frames: bool = False, fps: int = 30,
) -> tuple[dict, dict, dict, dict | None]:
    """Run unmodified MuJoCo physics with synchronized per-digit closing inside [CLOSE, PRELOAD]
    and measure actual thumb vs finger contact timing & speed deltas."""
    ob = spec.oblique
    grasp.check(rig, ob.trial)
    m = mj.MjModel.from_xml_string(xml(build_oblique_scene(rig, inertials, ob, world_offset_mm=world_offset_mm, mu=mu, cad=cad)))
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
    ix_body, th_body = m.body("index_dip").id, m.body("thumb_ip").id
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

    t_first_finger, t_first_thumb = None, None
    v_first_finger, v_first_thumb = 0.0, 0.0
    prev_ix_pos, prev_th_pos = d.xpos[ix_body].copy(), d.xpos[th_body].copy()

    for i, ctrl in enumerate(controls):
        d.ctrl[:] = ctrl
        q[i], speed[i] = d.qpos[hand_q], d.qvel[hand_v]
        mj.mj_step(m, d)
        wrist[i], center[i], rotation[i] = d.xpos[palm], d.xpos[obj], d.xquat[obj]
        torque[i] = d.actuator_force[:20]

        v_ix = float(np.linalg.norm(d.xpos[ix_body] - prev_ix_pos) / dt / MM)
        v_th = float(np.linalg.norm(d.xpos[th_body] - prev_th_pos) / dt / MM)
        prev_ix_pos, prev_th_pos = d.xpos[ix_body].copy(), d.xpos[th_body].copy()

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
                g_id = group_idx[other]
                normal[i, g_id] += force[0]
                if force[0] > 0.02:
                    if groups[g_id] in ("index", "middle") and t_first_finger is None:
                        t_first_finger, v_first_finger = float(t[i]), v_ix
                    elif groups[g_id] == "thumb" and t_first_thumb is None:
                        t_first_thumb, v_first_thumb = float(t[i]), v_th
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
    dt_ms = round((t_first_thumb - t_first_finger) * 1000.0, 1) if (t_first_thumb is not None and t_first_finger is not None) else None
    dv_mm_s = round(v_first_thumb - v_first_finger, 1) if (t_first_thumb is not None and t_first_finger is not None) else None
    timing = dict(
        t_first_finger_s=round(t_first_finger, 4) if t_first_finger is not None else None,
        t_first_thumb_s=round(t_first_thumb, 4) if t_first_thumb is not None else None,
        dt_contact_ms=dt_ms,
        v_first_finger_mm_s=round(v_first_finger, 1),
        v_first_thumb_mm_s=round(v_first_thumb, 1),
        dv_contact_mm_s=dv_mm_s,
    )
    return sc, wp, timing, (dict(frames=raw_frames) if record_frames else None)


_W = {}


def _init_worker(mp_str: str):
    rig = rigs.load("slim")
    data = inertia.read_manifest(rig, Path(mp_str), provisional=False)
    inert = inertia.resolve(rig, data)
    solids = audits.Solids(data)
    cad = replay.contacts(rig, replay.pieces(data, "slab"))
    _W.update(rig=rig, data=data, inert=inert, solids=solids, cad=cad)


def _bs_to_dict(s: BalancedSpec) -> dict:
    ob = s.oblique
    return dict(
        name=ob.name, trial=dump(ob.trial),
        r_world_from_palm=[list(r) for r in ob.r_world_from_palm],
        approach_axis_world=list(ob.approach_axis_world),
        wrist_arrived_world_mm=list(ob.wrist_arrived_world_mm),
        tilt_deg=ob.tilt_deg, z_grab_mm=ob.z_grab_mm,
        yaw_deg=s.yaw_deg, f_finger_touch=s.f_finger_touch,
        f_thumb_touch=s.f_thumb_touch, sync_u_target=s.sync_u_target,
    )


def _bs_from_dict(d: dict) -> BalancedSpec:
    ob = ObliqueSpec(
        name=d["name"], trial=_trial_from_dict(d["trial"]),
        r_world_from_palm=tuple(tuple(r) for r in d["r_world_from_palm"]),
        approach_axis_world=tuple(d["approach_axis_world"]),
        wrist_arrived_world_mm=tuple(d["wrist_arrived_world_mm"]),
        tilt_deg=d["tilt_deg"], z_grab_mm=d["z_grab_mm"],
    )
    return BalancedSpec(
        oblique=ob, yaw_deg=d["yaw_deg"], f_finger_touch=d["f_finger_touch"],
        f_thumb_touch=d["f_thumb_touch"], sync_u_target=d["sync_u_target"],
    )


def _eval_one(task: tuple) -> dict:
    bs_dict, split, cname, off_mm, kw = task
    bs = _bs_from_dict(bs_dict)
    sc, wp, tm, _ = simulate_balanced(
        _W["rig"], _W["inert"], _W["data"], bs, cad=_W["cad"], solids=_W["solids"],
        world_offset_mm=off_mm, case_label=cname, **kw,
    )
    b = wp["full_sequence_contacts"]["buckets"]
    return dict(
        candidate=bs.oblique.name, split=split, case=cname,
        sim_retained=bool(sc["retained"]),
        whole_pickup_class=wp["whole_pickup_class"],
        clean_whole_pickup_full_soft=bool(wp["clean_whole_pickup_full_soft"]),
        no_go_reasons="; ".join(wp["no_go_reasons"]),
        end_lift_mm=sc["end_lift_mm"], max_slip_mm=sc["max_slip_mm"],
        max_rotation_deg=sc["max_rotation_deg"], peak_torque_Nm=sc["peak_torque_Nm"],
        end_normal_N=sc["end_normal_N"],
        prelift_rot_deg=wp["prelift_kinematics"]["prelift_max_rotation_deg"],
        prelift_disp_mm=wp["prelift_kinematics"]["prelift_max_displacement_mm"],
        dt_contact_ms=tm["dt_contact_ms"], dv_contact_mm_s=tm["dv_contact_mm_s"],
        soft_impulse_frac=b.get("soft_elastomer_pad", {}).get("impulse_fraction", 0.0),
        hood_peak_N=b.get("clearance_hood", {}).get("peak_normal_N", 0.0),
        stator_peak_N=b.get("backing_or_hardware", {}).get("peak_normal_N", 0.0),
        nail_peak_N=b.get("nail", {}).get("peak_normal_N", 0.0),
        metal_peak_N=b.get("other_hard_part", {}).get("peak_normal_N", 0.0),
        fixture_hits=len(wp["full_sequence_contacts"]["hand_fixture_contacts"]),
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
    p.add_argument("--max-keep", type=int, default=16)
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

    # Stage 1: Pad-first FK/FCL/loom screen BEFORE any MuJoCo physics
    s1_rows, kept = generate_and_screen_pad_first_candidates(rig, data, solids, bare_rob, max_keep=args.max_keep)
    _write_csv(args.out / "stage1_padfirst_fcl_screen.csv", s1_rows)
    n_pass = sum(r["passed"] for r in s1_rows)
    print(f"Stage 1 Pad-First FK/FCL/Loom: {n_pass}/{len(s1_rows)} passed (kept {len(kept)} for Stage 2a)", flush=True)
    if not kept:
        raise SystemExit("No pad-first candidates passed Stage-1 FK/FCL/Loom screening")

    spec_map = {bs.oblique.name: bs for bs, _ in kept}
    sr_map = {bs.oblique.name: sr for bs, sr in kept}

    with ProcessPoolExecutor(jobs, initializer=_init_worker, initargs=(str(args.plate_manifest),)) as pool:
        # Stage 2a: Nominal 1000 Hz evaluation
        nom_tasks = [(_bs_to_dict(bs), "train_nominal", "nominal", (0.0, 0.0, 0.0), {}) for bs, _ in kept]
        nom_res = list(pool.map(_eval_one, nom_tasks))

        def _rank(r):
            forb = r["hood_peak_N"] + r["stator_peak_N"] + r["nail_peak_N"] + r["metal_peak_N"]
            return (int(r["clean_whole_pickup_full_soft"]), int(r["sim_retained"]), -forb, -round(r["peak_torque_Nm"], 3), -r["prelift_rot_deg"], -r["max_slip_mm"])
        nom_res.sort(key=_rank, reverse=True)
        n_clean = sum(r["clean_whole_pickup_full_soft"] for r in nom_res)
        top0 = nom_res[0]
        print(f"Stage 2a Nominal: {n_clean}/{len(nom_res)} clean_soft | top={top0['candidate']} ({top0['whole_pickup_class']}, lift={top0['end_lift_mm']}mm, slip={top0['max_slip_mm']}mm, hood={top0['hood_peak_N']}N, pre_rot={top0['prelift_rot_deg']}deg, dt={top0['dt_contact_ms']}ms)", flush=True)

        # Stage 2b: Predeclared training (+/-2mm world offsets) on top 4 nominal candidates
        top_names = [r["candidate"] for r in nom_res[:4]]
        t2_tasks = [
            (_bs_to_dict(spec_map[nm]), "train_2mm", cname, off, {})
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
            rots = [r["prelift_rot_deg"] for r in sub]
            torques = [r["peak_torque_Nm"] for r in sub]
            slips = [r["max_slip_mm"] for r in sub if r["sim_retained"]]
            m_slip = float(np.mean(slips)) if slips else 999.0
            key = (n_soft, n_ret, -forb, -float(np.mean(torques)), -float(np.mean(rots)), -m_slip)
            print(f"  [TRAIN] {nm:42s} clean_soft={n_soft}/7 ret={n_ret}/7 forb_N={forb:.2f} tq={np.mean(torques):.3f}Nm rot={np.mean(rots):.1f}deg slip={m_slip:.2f}mm", flush=True)
            if best_key is None or key > best_key:
                best_key, best_nm = key, nm

        # FREEZE winner + SHA-256 fingerprint before touching NEW disjoint held-out set
        w_spec = spec_map[best_nm]
        fp = balanced_fingerprint(w_spec)
        print(f"FROZEN CARDBALANCE170 WINNER: {best_nm} fp={fp[:16]} (train_clean_soft={best_key[0]}/7, ret={best_key[1]}/7)", flush=True)

        # Stage 3: BRAND-NEW disjoint held-out oblique world offsets + 4 mandatory controls + half_step
        ho_tasks = [(_bs_to_dict(w_spec), "held_out_new170", cname, off, {}) for cname, off in NEW_HELD_OUT_CARD170]
        ho_res = list(pool.map(_eval_one, ho_tasks))
        w_open = replace(w_spec, oblique=replace(w_spec.oblique, trial=replace(w_spec.oblique.trial, grip=w_spec.oblique.trial.pre)))
        ctrl_tasks = [
            (_bs_to_dict(w_open), "control", "held_open", (0.0, 0.0, 0.0), {}),
            (_bs_to_dict(w_spec), "control", "unpowered", (0.0, 0.0, 0.0), dict(unpowered=True)),
            (_bs_to_dict(w_spec), "control", "release", (0.0, 0.0, 0.0), dict(release=True)),
            (_bs_to_dict(w_spec), "control", "slick_mu0.08", (0.0, 0.0, 0.0), dict(mu=CONTACT["slick_friction"])),
            (_bs_to_dict(w_spec), "control", "half_step", (0.0, 0.0, 0.0), dict(dt=0.0005)),
        ]
        ctrl_res = list(pool.map(_eval_one, ctrl_tasks))

    # Record 30 fps replay for frozen winner
    inert = inertia.resolve(rig, data)
    cad = replay.contacts(rig, replay.pieces(data, "slab"))
    sc_w, wp_w, tm_w, rec_w = simulate_balanced(
        rig, inert, data, w_spec, cad=cad, solids=solids, case_label=f"cardbalance_{best_nm}", record_frames=True, fps=30,
    )
    replay_path = args.out / "plate_master58_cardbalance170_winner.replay.json"
    replay_doc = dict(
        schema="hand20.slim.card_balance_replay.v0.1",
        qualification="historic_calibration_plate_master58_non_publishable_standalone",
        publishable=False,
        spec=_bs_to_dict(w_spec),
        contact_timing=tm_w,
        verdict=dict(score=sc_w, whole_pickup=wp_w),
        frames=rec_w["frames"],
    )
    replay_path.write_text(json.dumps(replay_doc, indent=2, allow_nan=False) + "\n")
    replay_sha = sha256(replay_path.read_bytes()).hexdigest()

    _write_csv(args.out / "stage2_train_results.csv", nom_res + t2_res)
    _write_csv(args.out / "stage3_heldout_new170.csv", ho_res)
    _write_csv(args.out / "stage3_controls.csv", ctrl_res)

    c_map = {r["case"]: r for r in ctrl_res}
    ctrls_ok = (
        not c_map["held_open"]["sim_retained"] and c_map["held_open"]["end_lift_mm"] < 5.0
        and not c_map["unpowered"]["sim_retained"] and c_map["unpowered"]["peak_torque_Nm"] == 0.0
        and not c_map["release"]["sim_retained"] and c_map["release"]["end_normal_N"] < 0.02 and c_map["release"]["end_lift_mm"] < 15.0
        and not c_map["slick_mu0.08"]["sim_retained"] and c_map["slick_mu0.08"]["end_lift_mm"] < 15.0
    )
    summary = dict(
        schema="hand20.slim.search.card_balance.v0.1",
        qualification="historic_calibration_plate_master58_non_publishable_standalone",
        publishable=False,
        wall_s=round(monotonic() - t0, 2),
        jobs=jobs,
        plate_manifest_sha256_16=minfo["manifest_sha256"][:16],
        geometry_id=rig.geometry_id(),
        stage1_passed=n_pass,
        stage1_evaluated=len(s1_rows),
        stage2a_kept=len(kept),
        frozen_winner=dict(
            candidate_id=best_nm,
            fingerprint_sha256=fp,
            spec=_bs_to_dict(w_spec),
            stage1_screen=sr_map[best_nm],
            contact_timing_nominal=tm_w,
            train_clean_soft=best_key[0],
            train_retained=best_key[1],
            train_total=7,
            held_out_clean_soft=sum(r["clean_whole_pickup_full_soft"] for r in ho_res),
            held_out_retained=sum(r["sim_retained"] for r in ho_res),
            held_out_total=len(ho_res),
            half_step_clean_soft=bool(c_map["half_step"]["clean_whole_pickup_full_soft"]),
            half_step_retained=bool(c_map["half_step"]["sim_retained"]),
            controls_ok=ctrls_ok,
            replay_file=replay_path.name,
            replay_sha256=replay_sha,
        ),
    )
    (args.out / "card_balance_summary.json").write_text(json.dumps(summary, indent=2, allow_nan=False) + "\n")
    fw = summary["frozen_winner"]
    print(f"CARDBALANCE170 COMPLETE in {summary['wall_s']}s | winner={best_nm} train_soft={fw['train_clean_soft']}/7 (ret={fw['train_retained']}/7) ho_soft={fw['held_out_clean_soft']}/6 (ret={fw['held_out_retained']}/6) half_step_soft={fw['half_step_clean_soft']} ctrls={ctrls_ok} dt={tm_w['dt_contact_ms']}ms", flush=True)


if __name__ == "__main__":
    main()
