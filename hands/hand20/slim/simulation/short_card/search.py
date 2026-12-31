"""Bounded thumb_cmc standing-card pickup study (`shortcard177`).

Tests real bounded pickup candidates with strict 1000 Hz `thumb_cmc` command AND actual-position
limits (e.g., <=60 deg and <=55 deg) against the unmodified `cardbalance170` 65 deg baseline on
historic `master58` Plate, using unmodified `base177` physics, `card_balance` / `card_oblique`
scene and contact-synchronized ramps, `whole_pickup` + `score.score` gates (zero nail/hood credit),
and exact `hand20.slim.trial_effort_sidecar.v0.1` 1000 Hz actuator effort sidecars.

Strict rules:
  - NO global joint limit or pose edits, NO silent clipping.
  - Candidates must command `thumb_cmc <= cmd_max_deg` (aiming ~2 deg below `limit_deg` for
    tracking error) AND stay `<= limit_deg` in 1000 Hz actual `d.qpos` across all 4550 steps.
  - Any trial where EITHER commanded OR actual `thumb_cmc` exceeds `limit_deg` is REJECTED.
  - Train on predeclared `nominal` + 6 `TRAIN_WORLD_2MM` offsets, LOCK winner + SHA-256 fingerprint,
    and evaluate the fresh deterministic unseen held-out set ONLY at the end for the locked winner.
  - Non-publishable historic calibration study only (`eligible_or_publishable: false`).
"""
from __future__ import annotations

import argparse
from collections import defaultdict
import csv
from dataclasses import replace
import gzip
from hashlib import sha256
import json
from pathlib import Path
from time import monotonic

import fcl
import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from simulation.model import xml
from .. import audit as audits, grasp, inertia, replay, rig as rigs, score
from ..comparative import clean_grasp_verdict
from ..grasp import (
    APPROACH, CLOSE, END, HOLD, LIFT, PRELOAD, RAISE, RELEASE_END, RELEASE_START, START,
    Trial, _ramp, dump,
)
from ..rig import CONTACT, MM, SERVO
from ..tips_only.compare import classify_tips_only_verdict
from ..trial_replay.effort_sidecar import SCHEMA as EFFORT_SIDECAR_SCHEMA
from ..trial_replay.recorder import _validate_manifest_header, phase_at
from ..trial_replay.whole_pickup import StepContactAccumulator, evaluate_whole_pickup
from ..search.card_balance.search import (
    BalancedSpec,
    _bs_from_dict,
    _bs_to_dict,
    _find_fk_touch_fraction,
    balanced_fingerprint,
    monotone_sync_ramp,
)
from ..search.card_oblique.search import (
    ObliqueSpec,
    TRAIN_WORLD_2MM,
    _rows_allowed,
    _trial_from_dict,
    build_oblique_scene,
    compute_level_wrist_orientation,
)
from ..search.geometry import object_fcl
from ..search.robustness import build_reference_loom_fcl


THUMB_CMC_IDX = 17  # rig.sk.JOINTS[17] == "thumb_cmc"
MAX_PRECLOSE_COLD_DRIFT_DEG = 1.0  # Max |actual - cmd| on thumb_cmc before CLOSE (powered)

# Fresh deterministic held-out world offsets (mm) strictly disjoint from:
#   - TRAIN_WORLD_2MM
#   - card_oblique HELD_OUT_WORLD
#   - card_balance NEW_HELD_OUT_CARD170
NEW_HELD_OUT_SHORTCARD177: tuple[tuple[str, tuple[float, float, float]], ...] = (
    ("ho177_x+1.3_y+0.9_z+1.1", (1.3, 0.9, 1.1)),
    ("ho177_x-1.3_y-0.9_z-1.1", (-1.3, -0.9, -1.1)),
    ("ho177_x+1.1_y-1.4_z+0.8", (1.1, -1.4, 0.8)),
    ("ho177_x-1.1_y+1.4_z-0.8", (-1.1, 1.4, -0.8)),
    ("ho177_x+0.8_y+1.5_z-1.2", (0.8, 1.5, -1.2)),
    ("ho177_x-0.8_y-1.5_z+1.2", (-0.8, -1.5, 1.2)),
)

LOCKED_SPLIT_SHA256 = "03ff5058fc54474883e7b254dc72baef44e9aeb23f9dbced3613352eb7bf25ba"


def verify_locked_split() -> str:
    """Verify TRAIN_WORLD_2MM and NEW_HELD_OUT_SHORTCARD177 match the locked SHA-256 and remain disjoint."""
    payload = json.dumps(
        {"train": TRAIN_WORLD_2MM, "held_out": NEW_HELD_OUT_SHORTCARD177},
        separators=(",", ":"),
        sort_keys=True,
    ).encode("utf-8")
    digest = sha256(payload).hexdigest()
    if digest != LOCKED_SPLIT_SHA256:
        raise RuntimeError(
            f"Locked train/held-out split drift detected: got {digest}, expected {LOCKED_SPLIT_SHA256}"
        )
    ho = {off for _, off in NEW_HELD_OUT_SHORTCARD177}
    tr = {off for _, off in TRAIN_WORLD_2MM}
    if len(ho) != 6 or not ho.isdisjoint(tr):
        raise RuntimeError("NEW_HELD_OUT_SHORTCARD177 must contain 6 offsets disjoint from TRAIN_WORLD_2MM")
    return digest


def evaluate_thumb_cmc_bound(
    cmd_deg: np.ndarray,
    actual_deg: np.ndarray,
    limit_deg: float | None,
    *,
    final_actual_deg: float | None = None,
    pre_close_mask: np.ndarray | None = None,
    max_cold_drift_deg: float | None = None,
) -> dict:
    """Audit 1000 Hz commanded and actual `thumb_cmc` angles against `limit_deg` and cold-drift guard."""
    c = np.asarray(cmd_deg, dtype=float)
    a = np.asarray(actual_deg, dtype=float)
    if c.ndim != 1 or a.ndim != 1 or len(c) != len(a) or len(c) == 0:
        raise ValueError("Expected non-empty 1D arrays of equal length for thumb_cmc audit")
    max_cmd = float(c.max())
    min_cmd = float(c.min())
    max_act = float(a.max())
    min_act = float(a.min())
    if final_actual_deg is not None:
        fin = float(final_actual_deg)
        max_act = max(max_act, fin)
        min_act = min(min_act, fin)
    max_track_over = float((a - c).max())
    max_abs_track_err = float(np.abs(a - c).max())

    pre_close_drift = None
    cold_drift_ok = True
    if pre_close_mask is not None:
        mask = np.asarray(pre_close_mask, dtype=bool)
        if mask.shape != c.shape:
            raise ValueError("pre_close_mask must match cmd_deg shape")
        if np.any(mask):
            pre_close_drift = float(np.max(np.abs(a[mask] - c[mask])))
            if max_cold_drift_deg is not None and pre_close_drift > float(max_cold_drift_deg):
                cold_drift_ok = False

    if limit_deg is None:
        cmd_over = 0.0
        act_over = 0.0
        bounded_ok = cold_drift_ok
    else:
        lim = float(limit_deg)
        cmd_over = max(0.0, max_cmd - lim)
        act_over = max(0.0, max_act - lim)
        bounded_ok = (max_cmd <= lim) and (max_act <= lim) and cold_drift_ok
    return dict(
        limit_deg=None if limit_deg is None else round(float(limit_deg), 3),
        max_cmd_deg=round(max_cmd, 4),
        min_cmd_deg=round(min_cmd, 4),
        max_actual_deg=round(max_act, 4),
        min_actual_deg=round(min_act, 4),
        max_tracking_overshoot_deg=round(max_track_over, 4),
        max_abs_tracking_err_deg=round(max_abs_track_err, 4),
        pre_close_cold_drift_deg=None if pre_close_drift is None else round(pre_close_drift, 4),
        cold_drift_ok=bool(cold_drift_ok),
        cmd_limit_overshoot_deg=round(cmd_over, 4),
        actual_limit_overshoot_deg=round(act_over, 4),
        max_limit_overshoot_deg=round(max(cmd_over, act_over), 4),
        bounded_ok=bool(bounded_ok),
    )


def build_balanced_effort_sidecar(
    replay_doc: dict,
    *,
    t: np.ndarray,
    q: np.ndarray,
    speed: np.ndarray,
    torque: np.ndarray,
    targets: np.ndarray,
    rig,
    data: dict,
    minfo: dict,
    replay_bytes: bytes,
    replay_file: str,
    unpowered: bool = False,
    release: bool = False,
    qualification: str = "historic_calibration_plate_master58_non_publishable_standalone",
    round_digits: int = 6,
) -> dict:
    """Build exact 1000 Hz `hand20.slim.trial_effort_sidecar.v0.1` for a contact-synchronized run."""
    steps = int(torque.shape[0])
    joint_names = list(rig.sk.JOINTS)
    cap = float(SERVO["torque_cap_Nm"])
    kp = float(SERVO["kp_Nm_rad"])
    kv = float(SERVO["kv_Nm_s_rad"])
    caps = [cap] * 20
    kp_vec = [kp] * 20
    kv_vec = [kv] * 20

    if steps and float(np.max(np.abs(torque))) > cap + 1e-6:
        raise RuntimeError(
            f"Actuator torque exceeded 1 kHz cap {cap} N*m: max={float(np.max(np.abs(torque))):.6f} N*m"
        )

    if unpowered:
        pre_cap = None
        clamp_max_err = None
    else:
        pre_cap = kp * (targets - q) - kv * speed
        clamp_max_err = round(float(np.max(np.abs(np.clip(pre_cap, -cap, cap) - torque))), 9)
        if clamp_max_err > 1e-6:
            raise RuntimeError(
                f"PD pre-cap clamp mismatch ({clamp_max_err} N*m > 1e-6 N*m); check 1 kHz actuation cap"
            )

    clipped_mask = np.abs(torque) >= (cap - 1e-8)
    clip_counts = clipped_mask.sum(axis=0)
    any_clipped_steps = int(clipped_mask.any(axis=1).sum())

    per_joint = {}
    for j_idx, jname in enumerate(joint_names):
        col = torque[:, j_idx]
        c_cnt = int(clip_counts[j_idx])
        entry = {
            "cap_Nm": cap,
            "clip_steps": c_cnt,
            "clip_fraction": round(c_cnt / steps, 6) if steps else 0.0,
            "min_torque_Nm": round(float(col.min()), 6),
            "max_torque_Nm": round(float(col.max()), 6),
            "peak_abs_torque_Nm": round(float(np.abs(col).max()), 6),
            "rms_torque_Nm": round(float(np.sqrt(np.mean(col * col))), 6),
        }
        if pre_cap is not None:
            entry["peak_abs_pre_cap_cmd_Nm"] = round(float(np.abs(pre_cap[:, j_idx]).max()), 6)
        per_joint[jname] = entry

    dt_s = round(float(t[1] - t[0]), 6) if steps > 1 else 0.001
    self_sha = sha256(Path(__file__).read_bytes()).hexdigest()
    return {
        "schema": EFFORT_SIDECAR_SCHEMA,
        "qualification": qualification,
        "eligible_or_publishable": False,
        "publishable": False,
        "controller_or_hardware_claim": False,
        "thermal_or_current_model": None,
        "note": (
            "Full-rate (1000 Hz) MuJoCo actuator effort sidecar for bounded thumb_cmc standing-card "
            "study. Records signed post-cap torque, exact synchronized PD pre-cap command, and "
            "1000 Hz thumb_cmc command/actual verification. No thermal, electrical, or hardware claims."
        ),
        "provenance": {
            "replay_schema": replay_doc["schema"],
            "replay_file": replay_file,
            "replay_sha256": sha256(replay_bytes).hexdigest(),
            "rig": "slim",
            "geometry_id": rig.geometry_id(),
            "mujoco_version": mj.__version__,
            "variant": minfo.get("variant"),
            "manifest_sha256": minfo.get("manifest_sha256"),
            "skeleton_sha256": minfo.get("skeleton_sha256"),
            "source_sha256": {
                "short_card_search_py": self_sha,
            },
        },
        "trial": {
            "name": replay_doc["spec"]["name"],
            "case": replay_doc.get("case_label", replay_doc["spec"]["name"]),
            "dt_s": dt_s,
            "duration_s": round(float(t[-1] + dt_s), 6) if steps else 0.0,
            "steps": steps,
            "unpowered": bool(unpowered),
            "release": bool(release),
            "phases": {
                "settle": [0.0, START],
                "approach": [START, CLOSE],
                "close": [CLOSE, PRELOAD],
                "preload": [PRELOAD, RAISE],
                "raise_stage": [RAISE, HOLD],
                "hold": [HOLD, END],
                "release": [RELEASE_START, RELEASE_END] if release else None,
            },
        },
        "actuators": {
            "joint_names": joint_names,
            "count": 20,
            "units": {
                "t_s": "s",
                "torque_Nm": "N*m",
                "pre_cap_cmd_Nm": "N*m",
                "cap_Nm": "N*m",
            },
            "torque_cap_Nm": caps,
            "pre_cap_cmd_available": pre_cap is not None,
            "pre_cap_cmd_definition": (
                "kp * (ctrl_rad - q_rad) - kv * qvel_rad_s (MuJoCo position actuator affine PD law before forcerange clamp)"
                if pre_cap is not None
                else None
            ),
            "pre_cap_clamp_max_err_Nm": clamp_max_err,
            "kp_Nm_rad": kp_vec,
            "kv_Nm_s_rad": kv_vec,
        },
        "summary": {
            "total_steps": steps,
            "total_joint_step_clips": int(clip_counts.sum()),
            "any_joint_clipped_steps": any_clipped_steps,
            "per_joint": per_joint,
        },
        "series": {
            "t_s": np.round(t, 6).tolist(),
            "torque_Nm": np.round(torque, round_digits).tolist(),
            "pre_cap_cmd_Nm": None if pre_cap is None else np.round(pre_cap, round_digits).tolist(),
        },
    }


def simulate_short_card(
    rig,
    inertials,
    data: dict,
    spec: BalancedSpec,
    *,
    cad,
    solids: audits.Solids,
    limit_deg: float | None = None,
    world_offset_mm=(0.0, 0.0, 0.0),
    unpowered: bool = False,
    release: bool = False,
    mu=None,
    dt: float = 0.001,
    case_label: str = "nominal",
    record_frames: bool = False,
    fps: int = 30,
    return_effort_arrays: bool = False,
) -> tuple[dict, dict, dict, dict, dict | None, dict | None]:
    """Run unmodified MuJoCo physics + 1000 Hz `thumb_cmc` command/actual bound audit."""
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
    if joints[THUMB_CMC_IDX] != "thumb_cmc":
        raise RuntimeError(f"Expected rig.sk.JOINTS[{THUMB_CMC_IDX}] == 'thumb_cmc', got {joints[THUMB_CMC_IDX]!r}")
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
            if c.geom1 not in supports
            and c.geom2 not in supports
            and object_geom not in (c.geom1, c.geom2)
        ),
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
        f_patches = (
            defaultdict(lambda: dict(f=0.0, fric=np.zeros(3), depth=0.0, pos_w=np.zeros(3), body=""))
            if capture
            else None
        )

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
                    touches.append(
                        (
                            t[i],
                            m.geom(other).name,
                            m.body(link).name,
                            force[0],
                            local @ (c.pos - d.xpos[link]) / MM,
                            local @ frame[0],
                            float(np.linalg.norm(force[1:3]) / force[0]),
                        )
                    )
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
                    part=pname,
                    body=rec["body"],
                    material=part_materials.get(pname, ""),
                    bucket=audits.classify_contact_part(pname, part_materials.get(pname, "")),
                    normal_N=round(rec["f"], 4),
                    friction_world_N=[round(float(x), 4) for x in rec["fric"]],
                    max_depth_mm=round(rec["depth"], 4),
                    load_fraction=round(rec["f"] / total_f, 4) if total_f > 1e-9 else 0.0,
                    pos_world_mm=[round(float(x), 3) for x in (rec["pos_w"] / rec["f"])],
                )
                for pname, rec in sorted(f_patches.items())
            ]
            raw_frames.append(
                dict(
                    step=int(i),
                    t_s=round(float(t[i]), 4),
                    phase=phase_at(float(t[i]), release=release),
                    q_deg=[round(float(x), 3) for x in np.rad2deg(q[i])],
                    palm_pos_mm=[round(float(x / MM), 3) for x in wrist[i]],
                    palm_quat_wxyz=[round(float(x), 6) for x in d.xquat[palm]],
                    object_pos_mm=[round(float(x / MM), 3) for x in center[i]],
                    object_quat_wxyz=[round(float(x), 6) for x in rotation[i]],
                    support_N=round(float(supported[i]), 4),
                    contacts=c_out,
                )
            )

    if np.any(d.warning.number) or not np.isclose(d.time, END, atol=dt):
        raise RuntimeError(f"{ob.name}: MuJoCo warning or reset {d.warning.number}")

    v = dict(
        t=t,
        q=q,
        speed=speed,
        torque=torque,
        wrist=wrist,
        center=center,
        rotation=rotation,
        normal=normal,
        supported=supported,
        table_touch=table_touch,
        self_depth=self_depth,
        object_depth=object_depth,
        start_gap=gap,
        initial_self_depth=initial_self_depth,
        hand_up=hand_up,
        palm_quat=d.xquat[palm].copy(),
        touches=touches,
        self_pairs=self_pairs,
        brushed=brushed,
        loads=None,
    )
    sc = score.score(rig, ob.trial, case_label, v)
    ta = audits.audit(rig, solids, ob.trial, v, samples=12)
    hc = clean_grasp_verdict(sc, ta)
    ht = classify_tips_only_verdict(sc, ta)
    wp = evaluate_whole_pickup(v, acc, sc, hc, ht, ta["path"], release=release)

    dt_ms = (
        round((t_first_thumb - t_first_finger) * 1000.0, 1)
        if (t_first_thumb is not None and t_first_finger is not None)
        else None
    )
    dv_mm_s = (
        round(v_first_thumb - v_first_finger, 1)
        if (t_first_thumb is not None and t_first_finger is not None)
        else None
    )
    timing = dict(
        t_first_finger_s=round(t_first_finger, 4) if t_first_finger is not None else None,
        t_first_thumb_s=round(t_first_thumb, 4) if t_first_thumb is not None else None,
        dt_contact_ms=dt_ms,
        v_first_finger_mm_s=round(v_first_finger, 1),
        v_first_thumb_mm_s=round(v_first_thumb, 1),
        dv_contact_mm_s=dv_mm_s,
    )
    thumb_audit = evaluate_thumb_cmc_bound(
        np.rad2deg(targets[:, THUMB_CMC_IDX]),
        np.rad2deg(q[:, THUMB_CMC_IDX]),
        limit_deg=limit_deg,
        final_actual_deg=float(np.rad2deg(d.qpos[hand_q[THUMB_CMC_IDX]])),
        pre_close_mask=(t < CLOSE),
        max_cold_drift_deg=None if unpowered else MAX_PRECLOSE_COLD_DRIFT_DEG,
    )
    rec = dict(frames=raw_frames) if record_frames else None
    effort_arrays = (
        dict(t=t, q=q, speed=speed, torque=torque, targets=targets) if return_effort_arrays else None
    )
    return sc, wp, timing, thumb_audit, rec, effort_arrays


def generate_bounded_candidates(
    rig,
    data: dict,
    solids: audits.Solids,
    bare_rob_sphere: Trial,
    *,
    limit_deg: float,
    cmd_max_deg: float,
    max_keep: int = 12,
) -> tuple[list[dict], list[tuple[BalancedSpec, dict]]]:
    """Stage-1 pure FK/FCL/loom pad-first generator with explicit bounded `thumb_cmc <= cmd_max_deg`.

    NO global joint limit edits and NO silent clipping: candidates are constructed with explicit
    `thumb_cmc` grip and pre angles <= `cmd_max_deg`, and rejected if any check fails.
    """
    if rig.sk.JOINTS[THUMB_CMC_IDX] != "thumb_cmc":
        raise RuntimeError(
            f"Expected rig.sk.JOINTS[{THUMB_CMC_IDX}] == 'thumb_cmc', got {rig.sk.JOINTS[THUMB_CMC_IDX]!r}"
        )
    b_pre = np.ravel(bare_rob_sphere.pre).astype(float)
    b_grip = np.ravel(bare_rob_sphere.grip).astype(float)
    part_mat = {p["name"]: str(p.get("material") or "") for p in data["parts"]}
    non_pulp = [
        n
        for n in solids.names
        if audits.classify_contact_part(n, part_mat.get(n, "")) != "soft_elastomer_pad"
    ]
    ref_names, ref_bodies, ref_bvhs, _ = build_reference_loom_fcl(data)
    solids.place(rig.sk.frames())
    mated_solids = solids.meeting()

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
    card_fcl = object_fcl(card_template)
    card_w = np.array([0.0, 0.0, 45.0])
    req_np = fcl.DistanceRequest(enable_nearest_points=True)
    req = fcl.DistanceRequest(enable_nearest_points=False)
    bvh_ix, bvh_th = solids.bvh["plate_index_dip_cup"], solids.bvh["thumb_ip_pad"]
    bvh_sh = solids.bvh["plate_thumb_ip_shell"]

    # Explicit bounded thumb_cmc touch/grip targets strictly below cmd_max_deg
    # Aiming ~2 deg below limit_deg at pre-open (cmd_max_deg = limit_deg - 2.0)
    cmc_touch_targets = [
        round(cmd_max_deg - d, 1) for d in (3.5, 6.0, 8.5) if (cmd_max_deg - d) >= 35.0
    ]

    all_rows: list[dict] = []
    survivors: list[tuple[BalancedSpec, dict]] = []

    for use_mid in (False, True):
        fam = "pinch2" if not use_mid else "tripod"
        for cmc_touch in cmc_touch_targets:
            for th_abd, th_ip in (
                (-10.0, -10.0),
                (-10.0, 0.0),
            ):
                # Binary search index (+middle) curl td_touch where soft pad surface gap == 10.0 mm
                lo, hi = 10.0, 38.0
                d_gap = 999.0
                res = fcl.DistanceResult()
                for _ in range(8):
                    mid_td = 0.5 * (lo + hi)
                    g = b_grip.copy()
                    for idx in (1, 2):
                        g[idx] += 0.5 * mid_td
                    g[3] += 0.4 * mid_td
                    if use_mid:
                        for idx in (5, 6):
                            g[idx] += 0.5 * mid_td
                        g[7] += 0.4 * mid_td
                    else:
                        g[5], g[6], g[7] = 15.0, 20.0, 10.0
                    g[16] += th_abd
                    g[17] = cmc_touch
                    g[19] = th_ip
                    fg = rig.sk.frames(rig.named(np.ravel(_rows_allowed(rig, g))))
                    tf_ix, tf_th = fg["index_dip"], fg["thumb_ip"]
                    bvh_ix.setTransform(fcl.Transform(tf_ix[:3, :3], tf_ix[:3, 3]))
                    bvh_th.setTransform(fcl.Transform(tf_th[:3, :3], tf_th[:3, 3]))
                    res = fcl.DistanceResult()
                    d_gap = float(fcl.distance(bvh_ix, bvh_th, req_np, res))
                    if d_gap > 10.0:
                        lo = mid_td
                    else:
                        hi = mid_td
                if not (9.4 <= d_gap <= 10.6):
                    continue
                pt_ix, pt_th = np.asarray(res.nearest_points[0]), np.asarray(res.nearest_points[1])
                mid_p = 0.5 * (pt_ix + pt_th)
                q_touch = np.ravel(_rows_allowed(rig, g))

                for squeeze_deg in (1.6, 2.4):
                    g_cmd = g.copy()
                    for idx in (1, 2):
                        g_cmd[idx] += 0.5 * squeeze_deg
                    g_cmd[3] += 0.4 * squeeze_deg
                    if use_mid:
                        for idx in (5, 6):
                            g_cmd[idx] += 0.5 * squeeze_deg
                        g_cmd[7] += 0.4 * squeeze_deg
                    # Gentle thumb opposition preload
                    g_cmd[16] += 0.8
                    g_cmd[17] -= 0.8

                    for cmc_open_delta in (4.0,):
                        p_cmd = b_pre.copy()
                        if not use_mid:
                            p_cmd[5], p_cmd[6], p_cmd[7] = 15.0, 20.0, 10.0
                        # Open thumb opposition generously; keep thumb_cmc strictly <= cmd_max_deg
                        p_cmd[16] = max(0.0, g_cmd[16] - 9.0)
                        p_cmd[17] = g_cmd[17] + cmc_open_delta
                        p_cmd[19] = th_ip

                        # Explicit bound check (NO silent clipping!)
                        if p_cmd[THUMB_CMC_IDX] > cmd_max_deg + 1e-9 or g_cmd[THUMB_CMC_IDX] > cmd_max_deg + 1e-9:
                            continue

                        pre_rows = _rows_allowed(rig, p_cmd)
                        grip_rows = _rows_allowed(rig, g_cmd)
                        if pre_rows[4][1] > cmd_max_deg + 1e-6 or grip_rows[4][1] > cmd_max_deg + 1e-6:
                            continue

                        digits = ("index", "middle", "thumb") if use_mid else ("index", "thumb")
                        tr = replace(card_template, pre=pre_rows, grip=grip_rows, digits=digits)
                        try:
                            grasp.check(rig, tr)
                        except ValueError:
                            continue

                        q_pre, q_grip = np.ravel(pre_rows), np.ravel(grip_rows)
                        max_self = 0
                        for frac in (0.0, 0.5, 1.0):
                            solids.place(rig.sk.frames(rig.named((1.0 - frac) * q_pre + frac * q_grip)))
                            max_self = max(max_self, len(solids.meeting() - mated_solids))
                        if max_self > 0:
                            continue

                        fg_touch = rig.sk.frames(rig.named(q_touch))
                        solids.place(fg_touch)
                        bvh_sh.setTransform(
                            fcl.Transform(fg_touch["thumb_ip"][:3, :3], fg_touch["thumb_ip"][:3, 3])
                        )

                        for tilt_deg in (15.0, 20.0):
                            R0, _ = compute_level_wrist_orientation(pt_ix, pt_th, tilt_deg=tilt_deg)
                            for yaw_deg in (10.0, 14.0):
                                R = Rotation.from_euler("z", yaw_deg, degrees=True).as_matrix() @ R0
                                app_axis = (
                                    Rotation.from_euler("x", tilt_deg, degrees=True).as_matrix()
                                    @ np.array([0.0, 0.0, 1.0])
                                )
                                app_axis = app_axis / np.linalg.norm(app_axis)
                                for z_grab in (58.0,):
                                    w_arr = np.array([0.0, 0.0, z_grab]) - R @ mid_p
                                    obj_touch = fcl.CollisionObject(
                                        card_fcl, fcl.Transform(R.T, R.T @ (card_w - w_arr))
                                    )
                                    d_shell = float(fcl.distance(bvh_sh, obj_touch, req, fcl.DistanceResult()))
                                    if d_shell < 2.0:
                                        continue
                                    d_np, nm_np = min(
                                        (
                                            float(fcl.distance(solids.bvh[n], obj_touch, req, fcl.DistanceResult())),
                                            n,
                                        )
                                        for n in non_pulp
                                    )
                                    if d_np < 0.25:
                                        continue

                                    fg_pre = rig.sk.frames(rig.named(q_pre))
                                    solids.place(fg_pre)
                                    min_app_card = float("inf")
                                    for s_mm in (45.0, 22.5, 0.0):
                                        w_s = w_arr + s_mm * app_axis
                                        obj_s = fcl.CollisionObject(
                                            card_fcl, fcl.Transform(R.T, R.T @ (card_w - w_s))
                                        )
                                        for nm in solids.names:
                                            d_val = float(
                                                fcl.distance(solids.bvh[nm], obj_s, req, fcl.DistanceResult())
                                            )
                                            if d_val < min_app_card:
                                                min_app_card = d_val
                                    min_table_z = float("inf")
                                    for nm in solids.names:
                                        tf = fg_pre[solids.parts[nm]]
                                        bnd = solids.mesh[nm].bounds
                                        corners = np.array(
                                            [
                                                [bnd[ix, 0], bnd[iy, 1], bnd[iz, 2]]
                                                for ix in (0, 1)
                                                for iy in (0, 1)
                                                for iz in (0, 1)
                                            ]
                                        )
                                        cw = (corners @ tf[:3, :3].T + tf[:3, 3]) @ R.T + w_arr
                                        min_table_z = min(min_table_z, float(cw[:, 2].min()))

                                    min_loom, near_loom = float("inf"), ""
                                    for rn in ref_names:
                                        tf = fg_touch[ref_bodies[rn]]
                                        ref_bvhs[rn].setTransform(fcl.Transform(tf[:3, :3], tf[:3, 3]))
                                        d_val = float(
                                            fcl.distance(ref_bvhs[rn], obj_touch, req, fcl.DistanceResult())
                                        )
                                        if d_val < min_loom:
                                            min_loom, near_loom = d_val, rn

                                    solids.place(fg_touch)
                                    passed = (
                                        min_app_card >= 2.0 and min_table_z >= 5.0 and min_loom >= 1.0
                                    )
                                    f_ix = _find_fk_touch_fraction(
                                        rig, bvh_ix, "index_dip", q_pre, q_grip, obj_touch
                                    )
                                    f_th = _find_fk_touch_fraction(
                                        rig, bvh_th, "thumb_ip", q_pre, q_grip, obj_touch
                                    )
                                    solids.place(fg_touch)

                                    cname = (
                                        f"lim{int(limit_deg)}_{fam}_cmc{int(round(cmc_touch*10))}"
                                        f"_op{int(round(cmc_open_delta*10))}_a{int(th_abd)}_i{int(th_ip)}"
                                        f"_sq{int(squeeze_deg*10)}_t{int(tilt_deg)}_y{int(yaw_deg)}_z{int(z_grab)}"
                                    )
                                    ob = ObliqueSpec(
                                        name=cname,
                                        trial=tr,
                                        r_world_from_palm=tuple(tuple(float(v) for v in row) for row in R),
                                        approach_axis_world=tuple(float(v) for v in app_axis),
                                        wrist_arrived_world_mm=tuple(round(float(v), 3) for v in w_arr),
                                        tilt_deg=tilt_deg,
                                        z_grab_mm=z_grab,
                                    )
                                    bs = BalancedSpec(
                                        oblique=ob,
                                        yaw_deg=yaw_deg,
                                        f_finger_touch=f_ix,
                                        f_thumb_touch=f_th,
                                        sync_u_target=0.55,
                                    )
                                    dz_mm = float((R @ (pt_th - pt_ix))[2])
                                    row = dict(
                                        candidate=cname,
                                        limit_deg=limit_deg,
                                        cmd_max_deg=cmd_max_deg,
                                        pre_thumb_cmc_deg=pre_rows[4][1],
                                        grip_thumb_cmc_deg=grip_rows[4][1],
                                        passed=passed,
                                        family=fam,
                                        tilt_deg=tilt_deg,
                                        yaw_deg=yaw_deg,
                                        z_grab_mm=z_grab,
                                        squeeze_deg=squeeze_deg,
                                        d_shell_mm=round(d_shell, 3),
                                        min_non_pulp_mm=round(d_np, 3),
                                        nearest_non_pulp=nm_np,
                                        approach_min_card_mm=round(min_app_card, 3),
                                        min_table_z_mm=round(min_table_z, 2),
                                        min_loom_mm=round(min_loom, 3),
                                        nearest_loom=near_loom,
                                        pad_dZ_mm=round(dz_mm, 3),
                                        f_finger_touch=f_ix,
                                        f_thumb_touch=f_th,
                                    )
                                    all_rows.append(row)
                                    if passed:
                                        survivors.append((bs, row))

    # Rank survivors by highest pad-first clearance, approach clearance, and balanced diversity
    survivors.sort(
        key=lambda pair: (
            pair[1]["min_non_pulp_mm"],
            pair[1]["d_shell_mm"],
            pair[1]["approach_min_card_mm"],
            -pair[1]["z_grab_mm"],
        ),
        reverse=True,
    )
    p2 = [s for s in survivors if s[1]["family"] == "pinch2"][: max_keep // 2]
    tr3 = [s for s in survivors if s[1]["family"] == "tripod"][: max_keep - len(p2)]
    kept = p2 + tr3
    if len(kept) < max_keep:
        used = {s[0].oblique.name for s in kept}
        kept.extend([s for s in survivors if s[0].oblique.name not in used][: max_keep - len(kept)])
    return all_rows, kept


def _row_from_sim(
    bs: BalancedSpec,
    split: str,
    case: str,
    sc: dict,
    wp: dict,
    tm: dict,
    ta: dict,
) -> dict:
    b = wp["full_sequence_contacts"]["buckets"]
    clean_soft_and_bounded = bool(wp["clean_whole_pickup_full_soft"]) and bool(ta["bounded_ok"])
    no_go = list(wp["no_go_reasons"])
    if not ta["bounded_ok"]:
        no_go.append(
            f"thumb_cmc_exceeds_limit(cmd={ta['max_cmd_deg']:.2f}deg,act={ta['max_actual_deg']:.2f}deg,lim={ta['limit_deg']}deg)"
        )
    return dict(
        candidate=bs.oblique.name,
        split=split,
        case=case,
        limit_deg=ta["limit_deg"],
        thumb_cmc_bounded_ok=ta["bounded_ok"],
        max_cmd_thumb_cmc_deg=ta["max_cmd_deg"],
        max_actual_thumb_cmc_deg=ta["max_actual_deg"],
        max_tracking_overshoot_deg=ta["max_tracking_overshoot_deg"],
        max_limit_overshoot_deg=ta["max_limit_overshoot_deg"],
        sim_retained=bool(sc["retained"]),
        whole_pickup_class=wp["whole_pickup_class"],
        clean_whole_pickup_full_soft=bool(wp["clean_whole_pickup_full_soft"]),
        clean_bounded_soft=clean_soft_and_bounded,
        no_go_reasons="; ".join(no_go),
        end_lift_mm=sc["end_lift_mm"],
        max_slip_mm=sc["max_slip_mm"],
        max_rotation_deg=sc["max_rotation_deg"],
        peak_torque_Nm=sc["peak_torque_Nm"],
        end_normal_N=sc["end_normal_N"],
        prelift_rot_deg=wp["prelift_kinematics"]["prelift_max_rotation_deg"],
        prelift_disp_mm=wp["prelift_kinematics"]["prelift_max_displacement_mm"],
        dt_contact_ms=tm["dt_contact_ms"],
        dv_contact_mm_s=tm["dv_contact_mm_s"],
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
    with path.open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, list(rows[0].keys()), lineterminator="\n")
        w.writeheader()
        w.writerows(rows)


def _emit_replay_and_sidecar(
    out_dir: Path,
    stem: str,
    rig,
    data: dict,
    minfo: dict,
    spec: BalancedSpec,
    sc: dict,
    wp: dict,
    tm: dict,
    ta: dict,
    rec: dict,
    effort_arrays: dict,
    *,
    case_label: str,
    qualification: str = "historic_calibration_plate_master58_non_publishable_standalone",
) -> dict:
    replay_path = out_dir / f"{stem}.replay.json"
    replay_doc = dict(
        schema="hand20.slim.short_card_replay.v0.1",
        qualification=qualification,
        eligible_or_publishable=False,
        publishable=False,
        case_label=case_label,
        spec=_bs_to_dict(spec),
        thumb_cmc_audit=ta,
        contact_timing=tm,
        verdict=dict(score=sc, whole_pickup=wp),
        frames=rec["frames"],
    )
    replay_bytes = (json.dumps(replay_doc, indent=2, allow_nan=False) + "\n").encode("utf-8")
    replay_path.write_bytes(replay_bytes)
    replay_sha = sha256(replay_bytes).hexdigest()

    sidecar_doc = build_balanced_effort_sidecar(
        replay_doc,
        t=effort_arrays["t"],
        q=effort_arrays["q"],
        speed=effort_arrays["speed"],
        torque=effort_arrays["torque"],
        targets=effort_arrays["targets"],
        rig=rig,
        data=data,
        minfo=minfo,
        replay_bytes=replay_bytes,
        replay_file=replay_path.name,
        qualification=qualification,
    )
    sidecar_path = out_dir / f"{stem}.effort.json.gz"
    sidecar_json = json.dumps(sidecar_doc, separators=(",", ":"), allow_nan=False).encode("utf-8")
    sidecar_path.write_bytes(gzip.compress(sidecar_json, compresslevel=6, mtime=0))
    sidecar_sha = sha256(sidecar_path.read_bytes()).hexdigest()

    return dict(
        replay_file=replay_path.name,
        replay_bytes=len(replay_bytes),
        replay_sha256=replay_sha,
        effort_sidecar_file=sidecar_path.name,
        effort_sidecar_bytes=sidecar_path.stat().st_size,
        effort_sidecar_sha256=sidecar_sha,
        effort_summary=dict(
            steps=sidecar_doc["summary"]["total_steps"],
            total_joint_step_clips=sidecar_doc["summary"]["total_joint_step_clips"],
            any_joint_clipped_steps=sidecar_doc["summary"]["any_joint_clipped_steps"],
            pre_cap_clamp_max_err_Nm=sidecar_doc["actuators"]["pre_cap_clamp_max_err_Nm"],
            thumb_cmc_effort=sidecar_doc["summary"]["per_joint"]["thumb_cmc"],
        ),
    )


def run_limit_study(
    rig,
    inert,
    data: dict,
    minfo: dict,
    solids: audits.Solids,
    cad,
    bare_rob: Trial,
    *,
    limit_deg: float,
    cmd_max_deg: float,
    max_keep: int,
    out_dir: Path,
) -> dict:
    """Run Stage-1 -> Stage-2a -> Stage-2b -> LOCK -> Stage-3 held-out + controls for one limit."""
    tag = f"lim{int(limit_deg)}"
    t0 = monotonic()
    s1_rows, kept = generate_bounded_candidates(
        rig, data, solids, bare_rob, limit_deg=limit_deg, cmd_max_deg=cmd_max_deg, max_keep=max_keep
    )
    _write_csv(out_dir / f"{tag}_stage1_fcl_screen.csv", s1_rows)
    n_pass = sum(r["passed"] for r in s1_rows)
    print(
        f"[{tag}] Stage 1 FK/FCL/Loom (cmd<={cmd_max_deg}deg): {n_pass}/{len(s1_rows)} passed (kept {len(kept)})",
        flush=True,
    )
    if not kept:
        return dict(
            limit_deg=limit_deg,
            cmd_max_deg=cmd_max_deg,
            status="infeasible_stage1_no_pad_first_candidates",
            wall_s=round(monotonic() - t0, 2),
            stage1_evaluated=len(s1_rows),
            stage1_passed=0,
            frozen_winner=None,
        )

    spec_map = {bs.oblique.name: bs for bs, _ in kept}
    sr_map = {bs.oblique.name: sr for bs, sr in kept}

    # Stage 2a: Nominal 1000 Hz evaluation (1 CPU sequential)
    nom_res: list[dict] = []
    for bs, _ in kept:
        sc, wp, tm, ta, _, _ = simulate_short_card(
            rig, inert, data, bs, cad=cad, solids=solids, limit_deg=limit_deg, case_label="nominal"
        )
        nom_res.append(_row_from_sim(bs, "train_nominal", "nominal", sc, wp, tm, ta))

    def _rank_nom(r):
        forb = r["hood_peak_N"] + r["stator_peak_N"] + r["nail_peak_N"] + r["metal_peak_N"]
        return (
            int(r["clean_bounded_soft"]),
            int(r["thumb_cmc_bounded_ok"]),
            int(r["clean_whole_pickup_full_soft"]),
            int(r["sim_retained"]),
            -forb,
            -round(r["peak_torque_Nm"], 3),
            -r["prelift_rot_deg"],
            -r["max_slip_mm"],
        )

    nom_res.sort(key=_rank_nom, reverse=True)
    n_clean_b = sum(r["clean_bounded_soft"] for r in nom_res)
    top0 = nom_res[0]
    print(
        f"[{tag}] Stage 2a Nominal: {n_clean_b}/{len(nom_res)} clean_bounded_soft | "
        f"top={top0['candidate']} (bounded={top0['thumb_cmc_bounded_ok']} cmd={top0['max_cmd_thumb_cmc_deg']} "
        f"act={top0['max_actual_thumb_cmc_deg']} lift={top0['end_lift_mm']}mm slip={top0['max_slip_mm']}mm "
        f"rot={top0['prelift_rot_deg']}deg)",
        flush=True,
    )

    # Stage 2b: Predeclared training (+/-2 mm world offsets) on top 3 nominal candidates
    top_names = [r["candidate"] for r in nom_res[:3]]
    t2_res: list[dict] = []
    for nm in top_names:
        bs = spec_map[nm]
        for cname, off in TRAIN_WORLD_2MM:
            sc, wp, tm, ta, _, _ = simulate_short_card(
                rig,
                inert,
                data,
                bs,
                cad=cad,
                solids=solids,
                limit_deg=limit_deg,
                world_offset_mm=off,
                case_label=cname,
            )
            t2_res.append(_row_from_sim(bs, "train_2mm", cname, sc, wp, tm, ta))

    _write_csv(out_dir / f"{tag}_stage2_train_results.csv", nom_res + t2_res)

    nom_by = {r["candidate"]: r for r in nom_res}
    best_nm, best_key, best_stats = None, None, None
    for nm in top_names:
        sub = [nom_by[nm]] + [r for r in t2_res if r["candidate"] == nm]
        n_cb = sum(r["clean_bounded_soft"] for r in sub)
        n_bnd = sum(r["thumb_cmc_bounded_ok"] for r in sub)
        n_soft = sum(r["clean_whole_pickup_full_soft"] for r in sub)
        n_ret = sum(r["sim_retained"] for r in sub)
        forb = sum(r["hood_peak_N"] + r["stator_peak_N"] + r["nail_peak_N"] + r["metal_peak_N"] for r in sub)
        max_act = max(r["max_actual_thumb_cmc_deg"] for r in sub)
        rots = [r["prelift_rot_deg"] for r in sub]
        torques = [r["peak_torque_Nm"] for r in sub]
        slips = [r["max_slip_mm"] for r in sub if r["sim_retained"]]
        m_slip = float(np.mean(slips)) if slips else 999.0
        key = (n_cb, n_bnd, n_soft, n_ret, -forb, -float(np.mean(torques)), -float(np.mean(rots)), -m_slip)
        print(
            f"  [{tag} TRAIN] {nm:52s} clean_bnd={n_cb}/7 bnd={n_bnd}/7 max_act={max_act:.2f}deg "
            f"forb_N={forb:.2f} rot={np.mean(rots):.1f}deg slip={m_slip:.2f}mm",
            flush=True,
        )
        if best_key is None or key > best_key:
            best_key = key
            best_nm = nm
            best_stats = dict(
                train_clean_bounded_soft=n_cb,
                train_bounded_ok=n_bnd,
                train_clean_soft=n_soft,
                train_retained=n_ret,
                train_total=7,
                train_max_actual_thumb_cmc_deg=round(max_act, 4),
            )

    # LOCK winner + SHA-256 fingerprint BEFORE unseen held-out evaluation
    w_spec = spec_map[best_nm]
    fp = balanced_fingerprint(w_spec)
    print(f"[{tag}] LOCKED WINNER: {best_nm} fp={fp[:16]} {best_stats}", flush=True)

    # Stage 3: Fresh unseen deterministic held-out + 4 mandatory controls + half_step
    ho_res: list[dict] = []
    for cname, off in NEW_HELD_OUT_SHORTCARD177:
        sc, wp, tm, ta, _, _ = simulate_short_card(
            rig,
            inert,
            data,
            w_spec,
            cad=cad,
            solids=solids,
            limit_deg=limit_deg,
            world_offset_mm=off,
            case_label=cname,
        )
        ho_res.append(_row_from_sim(w_spec, "held_out_new177", cname, sc, wp, tm, ta))
    _write_csv(out_dir / f"{tag}_stage3_heldout_new177.csv", ho_res)

    w_open = replace(
        w_spec,
        oblique=replace(w_spec.oblique, trial=replace(w_spec.oblique.trial, grip=w_spec.oblique.trial.pre)),
    )
    ctrl_specs = [
        (w_open, "held_open", {}),
        (w_spec, "unpowered", dict(unpowered=True)),
        (w_spec, "release", dict(release=True)),
        (w_spec, "slick_mu0.08", dict(mu=CONTACT["slick_friction"])),
        (w_spec, "half_step", dict(dt=0.0005)),
    ]
    ctrl_res: list[dict] = []
    for c_spec, cname, kw in ctrl_specs:
        sc, wp, tm, ta, _, _ = simulate_short_card(
            rig, inert, data, c_spec, cad=cad, solids=solids, limit_deg=limit_deg, case_label=cname, **kw
        )
        ctrl_res.append(_row_from_sim(c_spec, "control", cname, sc, wp, tm, ta))
    _write_csv(out_dir / f"{tag}_stage3_controls.csv", ctrl_res)

    # Record 30 fps replay + exact 1000 Hz effort sidecar for nominal locked winner
    sc_w, wp_w, tm_w, ta_w, rec_w, eff_w = simulate_short_card(
        rig,
        inert,
        data,
        w_spec,
        cad=cad,
        solids=solids,
        limit_deg=limit_deg,
        case_label=f"shortcard177_{tag}_{best_nm}",
        record_frames=True,
        fps=30,
        return_effort_arrays=True,
    )
    artifacts = _emit_replay_and_sidecar(
        out_dir,
        f"plate_master58_shortcard177_{tag}_winner",
        rig,
        data,
        minfo,
        w_spec,
        sc_w,
        wp_w,
        tm_w,
        ta_w,
        rec_w,
        eff_w,
        case_label=f"shortcard177_{tag}_{best_nm}",
    )

    c_map = {r["case"]: r for r in ctrl_res}
    ctrls_ok = (
        not c_map["held_open"]["sim_retained"]
        and c_map["held_open"]["end_lift_mm"] < 5.0
        and not c_map["unpowered"]["sim_retained"]
        and c_map["unpowered"]["peak_torque_Nm"] == 0.0
        and not c_map["release"]["sim_retained"]
        and c_map["release"]["end_normal_N"] < 0.02
        and c_map["release"]["end_lift_mm"] < 15.0
        and not c_map["slick_mu0.08"]["sim_retained"]
        and c_map["slick_mu0.08"]["end_lift_mm"] < 15.0
    )

    ho_clean_bnd = sum(r["clean_bounded_soft"] for r in ho_res)
    ho_bnd = sum(r["thumb_cmc_bounded_ok"] for r in ho_res)
    ho_ret = sum(r["sim_retained"] for r in ho_res)
    ho_max_act = max(r["max_actual_thumb_cmc_deg"] for r in ho_res)

    return dict(
        limit_deg=limit_deg,
        cmd_max_deg=cmd_max_deg,
        status="completed",
        wall_s=round(monotonic() - t0, 2),
        stage1_evaluated=len(s1_rows),
        stage1_passed=n_pass,
        stage2a_kept=len(kept),
        frozen_winner=dict(
            candidate_id=best_nm,
            fingerprint_sha256=fp,
            spec=_bs_to_dict(w_spec),
            stage1_screen=sr_map[best_nm],
            nominal_thumb_cmc_audit=ta_w,
            contact_timing_nominal=tm_w,
            **best_stats,
            held_out_clean_bounded_soft=ho_clean_bnd,
            held_out_bounded_ok=ho_bnd,
            held_out_retained=ho_ret,
            held_out_total=len(ho_res),
            held_out_max_actual_thumb_cmc_deg=round(ho_max_act, 4),
            half_step_clean_bounded_soft=bool(c_map["half_step"]["clean_bounded_soft"]),
            half_step_bounded_ok=bool(c_map["half_step"]["thumb_cmc_bounded_ok"]),
            half_step_max_actual_thumb_cmc_deg=c_map["half_step"]["max_actual_thumb_cmc_deg"],
            controls_ok=ctrls_ok,
            **artifacts,
        ),
    )


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--plate-manifest", type=Path, required=True)
    p.add_argument("--robust93-json", type=Path, required=True)
    p.add_argument("--baseline-summary-json", type=Path, required=True)
    p.add_argument("--limits", type=float, nargs="+", default=[60.0, 55.0])
    p.add_argument("--margin-deg", type=float, default=2.0)
    p.add_argument("--max-keep", type=int, default=12)
    p.add_argument("--out", type=Path, required=True)
    args = p.parse_args()

    t_all = monotonic()
    split_sha = verify_locked_split()
    rig = rigs.load("slim")
    data = inertia.read_manifest(rig, args.plate_manifest, provisional=False)
    minfo = _validate_manifest_header(args.plate_manifest, data)
    if minfo["variant"] != "mechanical" or minfo["part_count"] != 446 or minfo["provisional"]:
        raise SystemExit(f"Manifest failed strict 446 mechanical neutral gate: {minfo}")
    inert = inertia.resolve(rig, data)
    solids = audits.Solids(data)
    cad = replay.contacts(rig, replay.pieces(data, "slab"))
    bare_rob = _trial_from_dict(json.loads(args.robust93_json.read_text())["selected_trial"])

    args.out.mkdir(parents=True, exist_ok=True)

    summary_path = args.out / "shortcard177_summary.json"
    existing = json.loads(summary_path.read_text(encoding="utf-8")) if summary_path.exists() else {}
    studies = dict(existing.get("studies") or {})

    # 1. Record unmodified 65 deg baseline (cardbalance170 frozen winner) with 1000 Hz audit & effort sidecar
    if "baseline_65deg" in existing and (args.out / "plate_master58_shortcard177_baseline65.replay.json").exists():
        baseline_entry = existing["baseline_65deg"]
        print("[BASELINE 65deg] reusing existing recorded baseline65 artifacts", flush=True)
    else:
        cb_doc = json.loads(args.baseline_summary_json.read_text())
        base_spec = _bs_from_dict(cb_doc["frozen_winner"]["spec"])
        sc_b, wp_b, tm_b, ta_b, rec_b, eff_b = simulate_short_card(
            rig,
            inert,
            data,
            base_spec,
            cad=cad,
            solids=solids,
            limit_deg=65.0,
            case_label="baseline_65deg_cardbalance170",
            record_frames=True,
            fps=30,
            return_effort_arrays=True,
        )
        base_art = _emit_replay_and_sidecar(
            args.out,
            "plate_master58_shortcard177_baseline65",
            rig,
            data,
            minfo,
            base_spec,
            sc_b,
            wp_b,
            tm_b,
            ta_b,
            rec_b,
            eff_b,
            case_label="baseline_65deg_cardbalance170",
        )
        baseline_entry = dict(
            candidate_id=base_spec.oblique.name,
            fingerprint_sha256=balanced_fingerprint(base_spec),
            nominal_clean_soft=bool(wp_b["clean_whole_pickup_full_soft"]),
            nominal_end_lift_mm=sc_b["end_lift_mm"],
            nominal_max_slip_mm=sc_b["max_slip_mm"],
            nominal_peak_torque_Nm=sc_b["peak_torque_Nm"],
            nominal_prelift_rot_deg=wp_b["prelift_kinematics"]["prelift_max_rotation_deg"],
            thumb_cmc_audit=ta_b,
            contact_timing_nominal=tm_b,
            **base_art,
        )
        print(
            f"[BASELINE 65deg] {base_spec.oblique.name} cmd_max={ta_b['max_cmd_deg']}deg "
            f"act_max={ta_b['max_actual_deg']}deg overshoot={ta_b['max_tracking_overshoot_deg']}deg "
            f"clean_soft={wp_b['clean_whole_pickup_full_soft']}",
            flush=True,
        )

    # 2. Run bounded limit studies sequentially on 1 CPU
    for lim in args.limits:
        cmd_max = round(lim - args.margin_deg, 3)
        studies[f"limit_{int(lim)}deg"] = run_limit_study(
            rig,
            inert,
            data,
            minfo,
            solids,
            cad,
            bare_rob,
            limit_deg=lim,
            cmd_max_deg=cmd_max,
            max_keep=args.max_keep,
            out_dir=args.out,
        )

    summary = dict(
        schema="hand20.slim.search.short_card.v0.1",
        qualification="historic_calibration_plate_master58_non_publishable_standalone",
        eligible_or_publishable=False,
        publishable=False,
        note=(
            "Historical master58 Plate calibration study testing bounded thumb_cmc limits (<=60 deg, <=55 deg) "
            "against the 65 deg cardbalance170 baseline. Zero global joint limit or physics edits; "
            "no production or final-CAD validity claims."
        ),
        wall_s=round(monotonic() - t_all, 2),
        plate_manifest_sha256=minfo["manifest_sha256"],
        skeleton_sha256=minfo["skeleton_sha256"],
        locked_split_sha256=split_sha,
        geometry_id=rig.geometry_id(),
        mujoco_version=mj.__version__,
        baseline_65deg=baseline_entry,
        studies=studies,
    )
    (args.out / "shortcard177_summary.json").write_text(
        json.dumps(summary, indent=2, allow_nan=False) + "\n", encoding="utf-8"
    )
    print(f"SHORTCARD177 COMPLETE in {summary['wall_s']}s", flush=True)


if __name__ == "__main__":
    main()
