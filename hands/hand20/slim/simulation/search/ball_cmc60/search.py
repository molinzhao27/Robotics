"""Full-protocol <=60 deg thumb_cmc palmar sphere validation (`ball180`).

Validates ball placement + reduced thumb CMC opening (`58.0`, `59.0 deg` <= `60.0 deg` reserve on BOTH
commanded and 1000 Hz simulated actual joint angles, zero silent clamps) under 100% unmodified
`grasp.scene()`, stand/sphere geometry, `mu=0.25`, `0.21 N*m` cap, and `1000 Hz` `whole_pickup` rules.
Strictly single-process (`1` job, `1` thread, `nice -n 15`).

Reproducible from git + supplied frozen Plate manifest only (uses built-in SHA-verified
portable seed by default; no private external summary file required):

    OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 NUMEXPR_NUM_THREADS=1 \
    nice -n 15 python -m slim.simulation.search.ball_cmc60.search \
      --plate-manifest <frozen_plate/manifest.json> \
      --out <out_dir> --scratch <scratch_dir>

Simulation screen only — no material, torque, certification, or hardware claims.
"""
from __future__ import annotations

import argparse
from collections import defaultdict
import csv
from dataclasses import asdict, replace
from hashlib import sha256
import json
from pathlib import Path
from time import monotonic

import fcl
import mujoco as mj
import numpy as np

from ... import audit as audits, grasp, inertia, replay, rig as rigs, score
from ...comparative import clean_grasp_verdict
from ...grasp import (
    APPROACH, CLOSE, END, HOLD, LIFT, PRELOAD, RAISE, RELEASE_END, RELEASE_START, START,
    Trial, _ramp, compiled, dump, shifted,
)
from ...rig import CONTACT, MM
from ...tips_only.compare import classify_tips_only_verdict
from ...trial_replay.recorder import _validate_manifest_header, phase_at, record_trial
from ...trial_replay.whole_pickup import StepContactAccumulator, evaluate_whole_pickup
from ..geometry import object_fcl
from ..robustness import build_reference_loom_fcl
from ..whole_cycle.search import (
    HELD_OUT_WHOLE_CYCLE as REGRIP158_HELD_OUT,
    TRAIN_AXIAL_2MM,
    _rows_allowed,
    _trial_from_dict,
    candidate_fingerprint,
)
from .seeds import R120_SEED, SEEDS, load_seed

# Sealed disjoint held-out oblique offsets (disjoint from TRAIN_AXIAL_2MM and prior held-outs).
# NEVER used during candidate generation, ranking, or winner selection.
SEALED_HELD_OUT_BALL180: tuple[tuple[str, dict[str, float]], ...] = (
    ("ho180_u+1.2_a+1.2_d-0.8", dict(up=1.2, along=1.2, depth=-0.8)),
    ("ho180_u+1.2_a-1.2_d+0.8", dict(up=1.2, along=-1.2, depth=0.8)),
    ("ho180_u-1.2_a+1.2_d+1.0", dict(up=-1.2, along=1.2, depth=1.0)),
    ("ho180_u-1.2_a-1.2_d-1.0", dict(up=-1.2, along=-1.2, depth=-1.0)),
    ("ho180_u+0.7_a+1.4_d+1.1", dict(up=0.7, along=1.4, depth=1.1)),
    ("ho180_u-0.7_a-1.4_d-1.1", dict(up=-0.7, along=-1.4, depth=-1.1)),
)

# Predeclared disjoint sealed held-out set for the finger-lead timing variant (`ball183`).
SEALED_HELD_OUT_BALL183: tuple[tuple[str, dict[str, float]], ...] = (
    ("ho183_u+1.1_a+1.3_d-0.7", dict(up=1.1, along=1.3, depth=-0.7)),
    ("ho183_u+1.1_a-1.3_d+0.7", dict(up=1.1, along=-1.3, depth=0.7)),
    ("ho183_u-1.1_a+1.1_d+1.2", dict(up=-1.1, along=1.1, depth=1.2)),
    ("ho183_u-1.1_a-1.1_d-1.2", dict(up=-1.1, along=-1.1, depth=-1.2)),
    ("ho183_u+0.6_a+1.5_d+0.6", dict(up=0.6, along=1.5, depth=0.6)),
    ("ho183_u-0.6_a-1.5_d-0.6", dict(up=-0.6, along=-1.5, depth=-0.6)),
)
SEALED_HELD_OUT_BALL183_SHA256 = sha256(
    json.dumps(SEALED_HELD_OUT_BALL183, sort_keys=True, separators=(",", ":")).encode()
).hexdigest()

CMC_RESERVE_MAX_DEG = 60.0


def monotone_lead_ramp(u: np.ndarray, lead: float) -> np.ndarray:
    """Smooth monotone map u in [0, 1] -> [0, 1] shifting mid-close timing inside [CLOSE, PRELOAD]."""
    if abs(lead) < 1e-9:
        return np.asarray(u, dtype=float)
    gamma = float(np.exp(-3.0 * np.clip(lead, -0.25, 0.25)))
    return np.clip(np.power(np.clip(u, 0.0, 1.0), gamma), 0.0, 1.0)


def staged_controls(t: np.ndarray, pre_rad: np.ndarray, grip_rad: np.ndarray,
                    *, th_lead: float = 0.0, release: bool = False) -> np.ndarray:
    """Build 22-channel MuJoCo control schedule with optional per-digit lead/lag inside [CLOSE, PRELOAD]."""
    u_close = _ramp(t, CLOSE, PRELOAD)
    f_finger = monotone_lead_ramp(u_close, -0.5 * th_lead)
    f_thumb = monotone_lead_ramp(u_close, +0.5 * th_lead)
    if release:
        rel = 1.0 - _ramp(t, RELEASE_START, RELEASE_END)
        f_finger, f_thumb = f_finger * rel, f_thumb * rel
    scale = np.empty((len(t), 20), dtype=float)
    scale[:, :16] = f_finger[:, None]
    scale[:, 16:] = f_thumb[:, None]
    targets = pre_rad[None, :] + scale * (grip_rad - pre_rad)[None, :]
    return np.column_stack((targets, -APPROACH * _ramp(t, START, CLOSE), LIFT * _ramp(t, RAISE, HOLD)))


def candidate_fingerprint_with_lead(trial: Trial, th_lead: float = 0.0) -> str:
    """Preserve exact `candidate_fingerprint(trial)` when th_lead==0; include th_lead when nonzero."""
    if abs(th_lead) < 1e-9:
        return candidate_fingerprint(trial)
    payload = json.dumps(
        dict(trial=dump(trial), th_lead=float(th_lead)),
        sort_keys=True, separators=(",", ":"),
    ).encode()
    return sha256(payload).hexdigest()


def rank_nominal_rows(rows: list[dict]) -> list[dict]:
    """Deterministically rank nominal training rows (soft-contact + <=60 deg CMC first)."""
    def _key(r: dict):
        forb = (
            float(r["hood_peak_N"]) + float(r["stator_peak_N"])
            + float(r["nail_peak_N"]) + float(r["metal_peak_N"])
        )
        return (
            int(r["within_60deg_cmc"]),
            int(r["clean_whole_pickup_full_soft"]),
            int(r["sim_retained"]),
            -forb,
            -int(r["fixture_hits"]),
            -int(r.get("self_hits", 0)),
            -float(r["prelift_rot_deg"]),
            -float(r["max_slip_mm"]),
            str(r["candidate"]),
        )
    return sorted(rows, key=_key, reverse=True)


def select_frozen_winner(
    top_names: list[str],
    nom_by: dict[str, dict],
    train_rows: list[dict],
) -> tuple[str, tuple, dict[str, tuple]]:
    """Deterministically select one frozen winner from training splits ONLY.

    Refuses any input containing sealed/held-out split rows so historical or
    sealed held-out cases can never leak into winner selection.
    """
    for r in (*nom_by.values(), *train_rows):
        sp = str(r.get("split", "")).lower()
        if "heldout" in sp or "sealed" in sp:
            raise ValueError(f"Holdout leakage forbidden during winner selection: split={r.get('split')!r}")

    scores: dict[str, tuple] = {}
    best_nm, best_key = None, None
    for nm in sorted(set(top_names)):
        sub = [nom_by[nm]] + [r for r in train_rows if r["candidate"] == nm]
        all_60 = all(r["within_60deg_cmc"] for r in sub)
        n_soft = sum(int(r["clean_whole_pickup_full_soft"]) for r in sub)
        n_ret = sum(int(r["sim_retained"]) for r in sub)
        forb = sum(
            float(r["hood_peak_N"]) + float(r["stator_peak_N"])
            + float(r["nail_peak_N"]) + float(r["metal_peak_N"])
            for r in sub
        )
        fix = sum(int(r["fixture_hits"]) for r in sub)
        slf = sum(int(r.get("self_hits", 0)) for r in sub)
        rots = [float(r["prelift_rot_deg"]) for r in sub]
        slips = [float(r["max_slip_mm"]) for r in sub if r["clean_whole_pickup_full_soft"]]
        m_slip = float(np.mean(slips)) if slips else 999.0
        key = (int(all_60), n_soft, n_ret, -forb, -fix, -slf, -float(np.mean(rots)), -m_slip, nm)
        scores[nm] = key
        if best_key is None or key > best_key:
            best_key, best_nm = key, nm
    if best_nm is None:
        raise ValueError("No candidates provided to select_frozen_winner")
    return best_nm, best_key, scores


def evaluate_controls_gate(ctrl_rows: list[dict]) -> dict:
    """Evaluate the 4 mandatory negative/release controls and half_step parity."""
    c_map = {r["case"]: r for r in ctrl_rows}
    required = ("held_open", "unpowered", "release", "slick_mu0.08", "half_step")
    missing = [k for k in required if k not in c_map]
    if missing:
        raise ValueError(f"Missing required control cases: {missing}")

    retained_ctrl_misses = [
        k for k in ("held_open", "unpowered", "release", "slick_mu0.08")
        if c_map[k]["sim_retained"]
    ]
    ctrls_ok = (
        not c_map["held_open"]["sim_retained"] and c_map["held_open"]["end_lift_mm"] < 5.0
        and not c_map["unpowered"]["sim_retained"] and c_map["unpowered"]["peak_torque_Nm"] == 0.0
        and not c_map["release"]["sim_retained"] and c_map["release"]["end_normal_N"] < 0.02 and c_map["release"]["end_lift_mm"] < 15.0
        and not c_map["slick_mu0.08"]["sim_retained"] and c_map["slick_mu0.08"]["end_lift_mm"] < 15.0
    )
    return dict(
        controls_ok=bool(ctrls_ok),
        retained_control_misses=retained_ctrl_misses,
        half_step_clean_soft=bool(c_map["half_step"]["clean_whole_pickup_full_soft"]),
        half_step_within_60deg=bool(c_map["half_step"]["within_60deg_cmc"]),
        half_step_max_actual_cmc_deg=c_map["half_step"]["max_actual_thumb_cmc_deg"],
        unpowered_max_actual_cmc_deg=c_map["unpowered"]["max_actual_thumb_cmc_deg"],
    )


def _worst_stand_clearance_mm(rig, solids: audits.Solids, base_trial: Trial, stand_geom) -> tuple[float, str, str]:
    """Compute worst-case FCL clearance from all hand solids to the 95 mm stand across all 7 train offsets."""
    req = fcl.DistanceRequest(enable_nearest_points=False)
    fg_pre = rig.sk.frames(rig.named(np.ravel(base_trial.pre)))
    fg_grip = rig.sk.frames(rig.named(np.ravel(base_trial.grip)))
    r = grasp.stage_rotation(base_trial)
    obj_w = np.array([0.0, 0.0, float(base_trial.stand_mm + base_trial.size_mm[-1])])
    stand_w = np.array([0.0, 0.0, 0.5 * float(base_trial.stand_mm)])

    lower_solids = [n for n in solids.names if any(k in n for k in ("dip", "pip", "ip", "cup", "pad", "shell", "nail", "tip"))]
    worst = (float("inf"), "", "", None, None)
    for pose_lbl, fg in (("pre", fg_pre), ("grip", fg_grip)):
        solids.place(fg)
        for off_lbl, kw in [("nominal", {})] + list(TRAIN_AXIAL_2MM):
            t = shifted(base_trial, **kw) if kw else base_trial
            w_arr = obj_w - r @ np.array(t.center_mm)
            stand_palm = r.T @ (stand_w - w_arr)
            obj_st = fcl.CollisionObject(stand_geom, fcl.Transform(r.T, stand_palm))
            for nm in lower_solids:
                d = float(fcl.distance(solids.bvh[nm], obj_st, req, fcl.DistanceResult()))
                if d < worst[0]:
                    worst = (d, f"{off_lbl}/{pose_lbl}", nm, fg, obj_st)
    if worst[3] is not None:
        solids.place(worst[3])
        for nm in solids.names:
            d = float(fcl.distance(solids.bvh[nm], worst[4], req, fcl.DistanceResult()))
            if d < worst[0]:
                worst = (d, worst[1], nm, worst[3], worst[4])
    return worst[0], worst[1], worst[2]


def generate_and_screen_cmc60_candidates(
    rig, data: dict, solids: audits.Solids, seed_trial: Trial
) -> tuple[list[dict], list[tuple[str, Trial, dict]]]:
    """Stage-1 FK/FCL/loom screen over reduced thumb_cmc openings (58, 59 deg) and mild stand-clearing offsets."""
    solids.place(rig.sk.frames())
    mated_solids = solids.meeting()
    stand_geom = fcl.Cylinder(16.0, float(seed_trial.stand_mm))
    ref_names, ref_bodies, ref_bvhs, _ = build_reference_loom_fcl(data)
    req = fcl.DistanceRequest(enable_nearest_points=False)
    sphere_fcl = object_fcl(seed_trial)

    rows: list[dict] = []
    survivors: list[tuple[str, Trial, dict]] = []

    for du, da in ((0.0, 0.0), (-0.8, -0.8), (-1.2, -1.2), (-1.5, -0.8)):
        base_t = shifted(seed_trial, up=du, along=da) if (du or da) else seed_trial
        for open_deg in (58.0, 59.0):
            pre_mod = [list(r) for r in base_t.pre]
            pre_mod[4][1] = open_deg
            tr = replace(base_t, pre=tuple(tuple(r) for r in pre_mod))
            # Explicit no-silent-clamp verification
            grasp.check(rig, tr)
            if abs(tr.pre[4][1] - open_deg) > 1e-9 or tr.grip[4][1] > CMC_RESERVE_MAX_DEG:
                raise RuntimeError(f"Silent clamp or >60 deg CMC detected: pre={tr.pre[4][1]}, grip={tr.grip[4][1]}")

            cname = f"cmc{int(open_deg)}_u{du:+.1f}_a{da:+.1f}"
            q_pre, q_grip = np.ravel(tr.pre).astype(float), np.ravel(tr.grip).astype(float)
            max_self = 0
            for frac in (0.0, 0.5, 1.0):
                solids.place(rig.sk.frames(rig.named((1.0 - frac) * q_pre + frac * q_grip)))
                max_self = max(max_self, len(solids.meeting() - mated_solids))

            w_stand, w_case, w_part = _worst_stand_clearance_mm(rig, solids, tr, stand_geom)
            fg_grip = rig.sk.frames(rig.named(q_grip))
            r_stage = grasp.stage_rotation(tr)
            obj_sp = fcl.CollisionObject(sphere_fcl, fcl.Transform(r_stage.T, np.asarray(tr.center_mm, dtype=float)))
            min_loom, loom_clashes = float("inf"), 0
            for rn in ref_names:
                tf = fg_grip[ref_bodies[rn]]
                ref_bvhs[rn].setTransform(fcl.Transform(tf[:3, :3], tf[:3, 3]))
                d = float(fcl.distance(ref_bvhs[rn], obj_sp, req, fcl.DistanceResult()))
                if d <= 0.0:
                    loom_clashes += 1
                if d < min_loom:
                    min_loom = d

            passed = (max_self == 0 and min_loom >= 1.5 and loom_clashes == 0)
            row = dict(
                candidate=cname, passed=passed, requested_pre_cmc_deg=open_deg, silent_clamp=False,
                self_clashes=max_self, worst_stand_mm=round(w_stand, 3), worst_stand_case=w_case,
                worst_stand_part=w_part, min_loom_mm=round(min_loom, 3), loom_clashes=loom_clashes,
            )
            rows.append(row)
            if passed:
                survivors.append((cname, tr, row))
    return rows, survivors


def generate_and_screen_finger_lead_candidates(
    rig, data: dict, solids: audits.Solids, seed_trial: Trial, *, max_keep: int = 12
) -> tuple[list[dict], list[tuple[str, Trial, float, dict]]]:
    """Stage-1 FK/FCL/loom screen for the finger-lead variant (pre CMC=58.5 deg, wrap, th_lead)."""
    solids.place(rig.sk.frames())
    mated_solids = solids.meeting()
    stand_geom = fcl.Cylinder(16.0, float(seed_trial.stand_mm))
    ref_names, ref_bodies, ref_bvhs, _ = build_reference_loom_fcl(data)
    req = fcl.DistanceRequest(enable_nearest_points=False)
    sphere_fcl = object_fcl(seed_trial)

    rows: list[dict] = []
    survivors: list[tuple[str, Trial, float, dict]] = []
    open_deg = 58.5

    for du, da in ((-1.5, -0.8), (-1.5, -1.2), (-2.0, -1.0)):
        base_t = shifted(seed_trial, up=du, along=da)
        for wrap_idx in (0.0, 1.5, 3.0):
            g = np.ravel(base_t.grip).astype(float)
            p = np.ravel(base_t.pre).astype(float)
            if wrap_idx > 0.0:
                g[1] += 0.5 * wrap_idx
                g[2] += 0.5 * wrap_idx
                g[3] += 0.4 * wrap_idx
            p[17] = open_deg
            tr = replace(base_t, pre=_rows_allowed(rig, p), grip=_rows_allowed(rig, g))
            try:
                grasp.check(rig, tr)
            except ValueError:
                continue
            if abs(tr.pre[4][1] - open_deg) > 1e-6 or tr.grip[4][1] > CMC_RESERVE_MAX_DEG:
                continue

            q_pre, q_grip = np.ravel(tr.pre).astype(float), np.ravel(tr.grip).astype(float)
            max_self = 0
            for frac in (0.0, 0.5, 1.0):
                solids.place(rig.sk.frames(rig.named((1.0 - frac) * q_pre + frac * q_grip)))
                max_self = max(max_self, len(solids.meeting() - mated_solids))
            w_stand, w_case, w_part = _worst_stand_clearance_mm(rig, solids, tr, stand_geom)

            fg_grip = rig.sk.frames(rig.named(q_grip))
            r_stage = grasp.stage_rotation(tr)
            obj_sp = fcl.CollisionObject(sphere_fcl, fcl.Transform(r_stage.T, np.asarray(tr.center_mm, dtype=float)))
            min_loom, loom_clashes = float("inf"), 0
            for rn in ref_names:
                tf = fg_grip[ref_bodies[rn]]
                ref_bvhs[rn].setTransform(fcl.Transform(tf[:3, :3], tf[:3, 3]))
                d = float(fcl.distance(ref_bvhs[rn], obj_sp, req, fcl.DistanceResult()))
                if d <= 0.0:
                    loom_clashes += 1
                if d < min_loom:
                    min_loom = d

            passed = (max_self == 0 and w_stand >= 0.2 and min_loom >= 1.5 and loom_clashes == 0)
            for th_lead in (0.0, 0.15, -0.15):
                cname = f"ix{int(wrap_idx*10)}_u{du:+.1f}_a{da:+.1f}_L{int(round(th_lead*100)):+d}"
                row = dict(
                    candidate=cname, passed=passed, requested_pre_cmc_deg=open_deg,
                    grip_cmc_deg=round(tr.grip[4][1], 3), wrap_idx_deg=wrap_idx, th_lead=th_lead,
                    silent_clamp=False, self_clashes=max_self, worst_stand_mm=round(w_stand, 3),
                    worst_stand_case=w_case, worst_stand_part=w_part,
                    min_loom_mm=round(min_loom, 3), loom_clashes=loom_clashes,
                )
                rows.append(row)
                if passed:
                    survivors.append((cname, tr, th_lead, row))

    survivors.sort(
        key=lambda item: (min(item[3]["worst_stand_mm"], 1.5), item[3]["wrap_idx_deg"], -abs(item[2])),
        reverse=True,
    )
    kept: list[tuple[str, Trial, float, dict]] = []
    for lv in (0.0, 0.15, -0.15):
        sub = [s for s in survivors if abs(s[2] - lv) < 1e-6]
        kept.extend(sub[: max(1, max_keep // 3)])
    return rows, kept[:max_keep]


def _require_contact_list(contacts: dict, key: str) -> list:
    """Fail-closed accessor for required contact lists in `whole_pickup['full_sequence_contacts']`."""
    if not isinstance(contacts, dict) or key not in contacts:
        raise KeyError(f"Missing required contact key {key!r} in full_sequence_contacts")
    val = contacts[key]
    if not isinstance(val, list):
        raise TypeError(f"Expected list for full_sequence_contacts[{key!r}], got {type(val).__name__}")
    return val


def _eval_with_lead(
    rig, inert, data, cname: str, trial: Trial, th_lead: float, split: str, case_lbl: str,
    *, cad, solids, off_kw: dict | None = None, unpowered: bool = False, release: bool = False,
    mu=None, dt: float = 0.001, record_frames: bool = False, fps: int = 30,
) -> tuple[dict, dict | None]:
    """Evaluate unmodified stock `grasp.scene()` with nonzero per-digit `th_lead` roll-in."""
    tr = shifted(trial, **off_kw) if off_kw else trial
    grasp.check(rig, tr)
    m = compiled(rig, inert, tr, mu=mu, cad=cad)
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
    controls = staged_controls(t, pre, grip, th_lead=th_lead, release=release)
    targets = controls[:, :20]

    palm, obj, object_geom = m.body("palm").id, m.body("object").id, m.geom("object").id
    supports = {m.geom("table").id}
    if tr.stand_mm:
        supports.add(m.geom("stand").id)
    groups = (*digits, "palm")
    group_idx = {i: groups.index(m.body(m.geom_bodyid[i]).name.split("_")[0])
                 for i in range(m.ngeom) if i not in supports and i != object_geom}
    part_materials = {p["name"]: str(p.get("material") or "") for p in (data["parts"] if data else [])}

    mj.mj_forward(m, d)
    gap = min(
        mj.mj_geomDistance(m, d, i, object_geom, 0.3, None) for i in group_idx
        if ((m.geom_contype[i] & m.geom_conaffinity[object_geom])
            or (m.geom_contype[object_geom] & m.geom_conaffinity[i]))
    )
    initial_self_depth = max(
        (max(0.0, -c.dist) for c in d.contact
         if c.geom1 not in supports and c.geom2 not in supports
         and object_geom not in (c.geom1, c.geom2)),
        default=0.0,
    )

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
        f_patches = (
            defaultdict(lambda: dict(f=0.0, fric=np.zeros(3), depth=0.0, pos_w=np.zeros(3), body=""))
            if capture else None
        )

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
                self_pairs[pair] = max(self_pairs.get(pair, 0.0), depth_mm)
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
        raise RuntimeError(f"{cname}: MuJoCo warning or reset {d.warning.number}")
    v = dict(
        t=t, q=q, speed=speed, torque=torque, wrist=wrist, center=center, rotation=rotation, normal=normal,
        supported=supported, table_touch=table_touch, self_depth=self_depth, object_depth=object_depth,
        start_gap=gap, initial_self_depth=initial_self_depth, hand_up=hand_up, palm_quat=d.xquat[palm].copy(),
        touches=touches, self_pairs=self_pairs, brushed=brushed, loads=None,
    )
    sc = score.score(rig, tr, case_lbl, v)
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
    max_act_cmc = float(np.rad2deg(max(q[:, 17].max(), d.qpos[hand_q[17]])))
    row = dict(
        candidate=cname, split=split, case=case_lbl, th_lead=th_lead,
        sim_retained=bool(sc["retained"]),
        whole_pickup_class=wp["whole_pickup_class"],
        clean_whole_pickup_full_soft=bool(wp["clean_whole_pickup_full_soft"]),
        within_60deg_cmc=bool(max_cmd_cmc <= CMC_RESERVE_MAX_DEG and max_act_cmc <= CMC_RESERVE_MAX_DEG),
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
    replay_doc = dict(
        schema="hand20.slim.ball_cmc60_finger_lead_replay.v0.1",
        qualification="non_publishable_simulation_screen",
        publishable=False,
        candidate=cname,
        th_lead=th_lead,
        trial=asdict(tr),
        verdict=dict(score=sc, whole_pickup=wp),
        frames=raw_frames,
    ) if record_frames else None
    return row, replay_doc


def _eval_case(
    rig, inert, data, minfo, cad, solids, cname: str, trial: Trial, split: str, case_lbl: str,
    *, th_lead: float = 0.0, off_kw: dict | None = None, unpowered: bool = False, release: bool = False,
    mu=None, dt: float = 0.001, record_frames: bool = False,
) -> tuple[dict, dict | None]:
    if abs(th_lead) > 1e-9:
        return _eval_with_lead(
            rig, inert, data, cname, trial, th_lead, split, case_lbl,
            cad=cad, solids=solids, off_kw=off_kw, unpowered=unpowered, release=release,
            mu=mu, dt=dt, record_frames=record_frames,
        )
    tr = shifted(trial, **off_kw) if off_kw else trial
    doc, raw_v = record_trial(
        rig, inert, data, tr, fps=30, cad=cad, solids=solids,
        manifest_info=minfo, unpowered=unpowered, release=release, mu=mu, dt=dt,
        case_label=case_lbl, publishable=False,
    )
    wp = doc["verdict"]["whole_pickup"]
    sc = doc["verdict"]["historical_lift_only"]["score"]
    b = wp["full_sequence_contacts"]["buckets"]
    # Index 17 == thumb[1] (pre[4][1], thumb CMC opening)
    max_cmd_cmc = float(max(tr.pre[4][1], tr.grip[4][1]))
    max_act_cmc = float(np.rad2deg(max(raw_v["q"][:, 17].max(), raw_v["q_final"][17])))
    within_60 = bool(max_cmd_cmc <= CMC_RESERVE_MAX_DEG and max_act_cmc <= CMC_RESERVE_MAX_DEG)
    row = dict(
        candidate=cname, split=split, case=case_lbl,
        sim_retained=bool(sc["retained"]),
        whole_pickup_class=wp["whole_pickup_class"],
        clean_whole_pickup_full_soft=bool(wp["clean_whole_pickup_full_soft"]),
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
    return row, (doc if record_frames else None)


def _write_csv(path: Path, rows: list[dict]):
    if not rows:
        return
    with path.open("w", newline="") as f:
        w = csv.DictWriter(f, list(rows[0].keys()), lineterminator="\n")
        w.writeheader()
        w.writerows(rows)


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--plate-manifest", type=Path, required=True, help="strict Plate mechanical/manifest.json")
    p.add_argument("--mode", default="standard", choices=("standard", "finger_lead"),
                   help="standard (ball180, default) or finger_lead (ball183 roll-in timing)")
    p.add_argument("--max-keep", type=int, default=12, help="Stage-1 cap for finger_lead mode")
    p.add_argument("--seed", default=R120_SEED, choices=sorted([R120_SEED, *SEEDS]), help="built-in SHA-verified portable seed")
    p.add_argument("--seed-summary", type=Path, default=None, help="optional external whole_cycle_summary.json overriding --seed")
    p.add_argument("--run-label", default="plate", help="filename prefix for emitted replay JSON")
    p.add_argument("--qualification", default="simulation_screen_cmc60_non_publishable")
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--scratch", type=Path, required=True)
    args = p.parse_args(argv)

    t0 = monotonic()
    rig = rigs.load("slim")
    data = inertia.read_manifest(rig, args.plate_manifest, provisional=False)
    minfo = _validate_manifest_header(args.plate_manifest, data)
    inert = inertia.resolve(rig, data)
    solids = audits.Solids(data)
    cad = replay.contacts(rig, replay.pieces(data, "slab"))

    if args.seed_summary is not None:
        seed_trial = _trial_from_dict(
            json.loads(args.seed_summary.read_text())["frozen_plate_winners"]["sphere"]["trial"]
        )
        seed_source = f"external:{args.seed_summary.name}"
        seed_fp = candidate_fingerprint(seed_trial)
    else:
        seed_trial, seed_fp = load_seed(args.seed)
        seed_source = f"builtin:{args.seed}"
    grasp.check(rig, seed_trial)

    args.out.mkdir(parents=True, exist_ok=True)
    args.scratch.mkdir(parents=True, exist_ok=True)

    # Stage 1: FK/FCL/loom + no-silent-clamp screen
    if args.mode == "finger_lead":
        s1_rows, kept_fl = generate_and_screen_finger_lead_candidates(
            rig, data, solids, seed_trial, max_keep=args.max_keep
        )
        kept = [(nm, tr, sr) for nm, tr, _, sr in kept_fl]
        lead_map = {nm: lv for nm, _, lv, _ in kept_fl}
        sealed_set = SEALED_HELD_OUT_BALL183
        sealed_label = "sealed_heldout_183"
    else:
        s1_rows, kept = generate_and_screen_cmc60_candidates(rig, data, solids, seed_trial)
        lead_map = {nm: 0.0 for nm, _, _ in kept}
        sealed_set = SEALED_HELD_OUT_BALL180
        sealed_label = "sealed_heldout_180"
    _write_csv(args.out / "stage1_cmc60_fcl_screen.csv", s1_rows)
    print(f"Stage 1 CMC<=60 ({args.mode}) FK/FCL/Loom: {len(kept)}/{len(s1_rows)} passed", flush=True)
    if not kept:
        raise SystemExit("No CMC<=60 candidates passed Stage-1 screening")

    cand_map = {nm: tr for nm, tr, _ in kept}
    sr_map = {nm: sr for nm, _, sr in kept}

    # Stage 2a: Nominal 1000 Hz evaluation (strictly 1 process, 1 thread)
    nom_res = []
    for nm, tr, _ in kept:
        r, _ = _eval_case(rig, inert, data, minfo, cad, solids, nm, tr, "train_nominal", "nominal", th_lead=lead_map[nm])
        nom_res.append(r)
    nom_res = rank_nominal_rows(nom_res)

    n_clean = sum(r["clean_whole_pickup_full_soft"] and r["within_60deg_cmc"] for r in nom_res)
    top0 = nom_res[0]
    print(f"Stage 2a Nominal: {n_clean}/{len(nom_res)} clean_soft & <=60deg | top={top0['candidate']} (lift={top0['end_lift_mm']}mm, slip={top0['max_slip_mm']}mm, cmc_act={top0['max_actual_thumb_cmc_deg']}deg, fix={top0['fixture_hits']})", flush=True)

    # Stage 2b: Predeclared training (TRAIN_AXIAL_2MM) on top 3 nominal candidates
    top_names = [r["candidate"] for r in nom_res[:3]]
    t2_res = []
    for nm in top_names:
        tr = cand_map[nm]
        for off_lbl, kw in TRAIN_AXIAL_2MM:
            r, _ = _eval_case(rig, inert, data, minfo, cad, solids, nm, tr, "train_2mm", off_lbl, th_lead=lead_map[nm], off_kw=kw)
            t2_res.append(r)

    nom_by = {r["candidate"]: r for r in nom_res}
    best_nm, best_key, _ = select_frozen_winner(top_names, nom_by, t2_res)

    # FREEZE ONE winner + SHA-256 fingerprint before touching SEALED held-out set
    w_trial = cand_map[best_nm]
    w_lead = lead_map[best_nm]
    fp = candidate_fingerprint_with_lead(w_trial, w_lead)
    w_train_sub = [nom_by[best_nm]] + [r for r in t2_res if r["candidate"] == best_nm]
    print(f"FROZEN BALL180 ({args.mode}) CMC<=60 WINNER: {best_nm} th_lead={w_lead} fp={fp[:16]} (train_clean_soft={best_key[1]}/7)", flush=True)

    # Stage 3: Sealed unseen disjoint held-out oblique set + full 4 mandatory controls + half_step + 30 fps replay
    ho_res = []
    for off_lbl, kw in sealed_set:
        r, _ = _eval_case(rig, inert, data, minfo, cad, solids, best_nm, w_trial, sealed_label, off_lbl, th_lead=w_lead, off_kw=kw)
        ho_res.append(r)

    ctrl_res = []
    for clbl, tr_c, kw_c in (
        ("held_open", replace(w_trial, grip=w_trial.pre), {}),
        ("unpowered", w_trial, dict(unpowered=True)),
        ("release", w_trial, dict(release=True)),
        ("slick_mu0.08", w_trial, dict(mu=CONTACT["slick_friction"])),
        ("half_step", w_trial, dict(dt=0.0005)),
    ):
        r, _ = _eval_case(rig, inert, data, minfo, cad, solids, best_nm, tr_c, "control", clbl, th_lead=w_lead, **kw_c)
        ctrl_res.append(r)

    _, rec_w = _eval_case(
        rig, inert, data, minfo, cad, solids, best_nm, w_trial, "replay", f"ball180_{best_nm}", th_lead=w_lead, record_frames=True
    )
    replay_path = args.out / f"{args.run_label}_ball180_cmc60_winner.replay.json"
    rec_w["qualification"] = args.qualification
    rec_w["publishable"] = False
    replay_path.write_text(json.dumps(rec_w, indent=2, allow_nan=False) + "\n")
    replay_sha = sha256(replay_path.read_bytes()).hexdigest()

    _write_csv(args.out / "stage2_train_results.csv", nom_res + t2_res)
    _write_csv(args.out / "stage3_sealed_heldout_180.csv", ho_res)
    _write_csv(args.out / "stage3_controls.csv", ctrl_res)

    c_map = {r["case"]: r for r in ctrl_res}
    ctrl_gate = evaluate_controls_gate(ctrl_res)
    powered_rows = w_train_sub + ho_res + [c_map["held_open"], c_map["release"], c_map["slick_mu0.08"], c_map["half_step"]]
    summary = dict(
        schema="hand20.slim.search.ball_cmc60.v0.1",
        mode=args.mode,
        qualification=args.qualification,
        publishable=False,
        controller_or_hardware_claim=False,
        material_or_torque_claim=False,
        wall_s=round(monotonic() - t0, 2),
        jobs=1,
        seed_source=seed_source,
        seed_fingerprint_sha256=seed_fp,
        sealed_heldout_set_sha256=SEALED_HELD_OUT_BALL183_SHA256 if args.mode == "finger_lead" else None,
        plate_manifest_sha256_16=minfo["manifest_sha256"][:16],
        geometry_id=rig.geometry_id(),
        stage1_passed=len(kept),
        stage1_evaluated=len(s1_rows),
        frozen_winner=dict(
            candidate_id=best_nm,
            th_lead=w_lead,
            fingerprint_sha256=fp,
            trial=asdict(w_trial),
            stage1_screen=sr_map[best_nm],
            training_split=dict(
                clean_soft=sum(r["clean_whole_pickup_full_soft"] for r in w_train_sub),
                retained=sum(r["sim_retained"] for r in w_train_sub),
                total=len(w_train_sub),
                max_cmd_thumb_cmc_deg=max(r["max_cmd_thumb_cmc_deg"] for r in w_train_sub),
                max_actual_thumb_cmc_deg=max(r["max_actual_thumb_cmc_deg"] for r in w_train_sub),
                all_within_60deg=all(r["within_60deg_cmc"] for r in w_train_sub),
            ),
            sealed_heldout_split=dict(
                clean_soft=sum(r["clean_whole_pickup_full_soft"] for r in ho_res),
                retained=sum(r["sim_retained"] for r in ho_res),
                total=len(ho_res),
                max_cmd_thumb_cmc_deg=max(r["max_cmd_thumb_cmc_deg"] for r in ho_res),
                max_actual_thumb_cmc_deg=max(r["max_actual_thumb_cmc_deg"] for r in ho_res),
                all_within_60deg=all(r["within_60deg_cmc"] for r in ho_res),
            ),
            controls=dict(
                **ctrl_gate,
                powered_suite_max_cmd_cmc_deg=max(r["max_cmd_thumb_cmc_deg"] for r in powered_rows),
                powered_suite_max_actual_cmc_deg=max(r["max_actual_thumb_cmc_deg"] for r in powered_rows),
                all_powered_within_60deg=all(r["within_60deg_cmc"] for r in powered_rows),
            ),
            replay_file=replay_path.name,
            replay_sha256=replay_sha,
        ),
    )
    (args.out / "ball180_cmc60_summary.json").write_text(json.dumps(summary, indent=2, allow_nan=False) + "\n")
    fw = summary["frozen_winner"]
    print(f"BALL180 COMPLETE in {summary['wall_s']}s | winner={best_nm} train_soft={fw['training_split']['clean_soft']}/7 sealed_ho_soft={fw['sealed_heldout_split']['clean_soft']}/6 half_step={fw['controls']['half_step_clean_soft']} ctrls={fw['controls']['controls_ok']} ctrl_misses={fw['controls']['retained_control_misses']} powered_max_act_cmc={fw['controls']['powered_suite_max_actual_cmc_deg']}deg unpowered_act_cmc={fw['controls']['unpowered_max_actual_cmc_deg']}deg", flush=True)


if __name__ == "__main__":
    main()
