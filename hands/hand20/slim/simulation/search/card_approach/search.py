"""Lateral card whole-pickup study: zero-couple pad leveling + simultaneous-contact timing.

Diagnoses and tests whether leveling the vertical contact couple (Z_thumb_pad - Z_index_cup)
and synchronizing bilateral pad arrival inside [CLOSE=0.75, PRELOAD=1.50] recovers a genuinely
`clean_whole_pickup_full_soft` lateral card pickup on untouched card/table/physics/rules.

Protocol:
  - Stage 1: Kinematic & FCL screening (20-axis rules, solid self-clashes, 55-part wire/loom
    clearance including `tap_thumb_ip`, approach clearance, and pad vertical couple |dZ|).
  - Stage 2 (Predeclared Training ONLY): Full 1000 Hz `whole_pickup` on nominal, then 6 axial
    +/-2 mm offsets for top nominal survivors (max 2 one-thread nice15 workers).
  - Stage 3 (Frozen Winner -> Disjoint Held-Out + 4 Controls + half_step): Records SHA-256
    fingerprint before evaluating 6 disjoint oblique perturbations, 4 mandatory controls, and
    half-step convergence.

    OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 NUMEXPR_NUM_THREADS=1 \
    nice -n 15 python -m slim.simulation.search.card_approach.search \
      --plate-manifest <mechanical/manifest.json> \
      --plate-grasps slim/simulation/grasps_plate.json \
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

import mujoco as mj
import numpy as np

from ... import audit as audits, grasp, inertia, replay, rig as rigs, score
from ...comparative import clean_grasp_verdict
from ...grasp import (
    APPROACH, CLOSE, END, HOLD, LIFT, PRELOAD, RAISE, RELEASE_END, RELEASE_START, START,
    Trial, _ramp, _shake, compiled, dump, load, placement, shifted,
)
from ...rig import CONTACT, MM, SERVO
from ...tips_only.compare import classify_tips_only_verdict
from ...trial_replay.recorder import _validate_manifest_header, phase_at
from ...trial_replay.whole_pickup import StepContactAccumulator, evaluate_whole_pickup
from ..geometry import FCLWorkspace
from ..robustness import check_local_reachability_and_looms
from ..whole_cycle.search import HELD_OUT_WHOLE_CYCLE, TRAIN_AXIAL_2MM, candidate_fingerprint


@dataclass(frozen=True)
class BilateralTiming:
    name: str
    index_start_s: float = CLOSE
    index_end_s: float = PRELOAD
    thumb_start_s: float = CLOSE
    thumb_end_s: float = PRELOAD


TIMINGS: tuple[BilateralTiming, ...] = (
    BilateralTiming("sync", 0.75, 1.50, 0.75, 1.50),
    BilateralTiming("thumb_delay_120ms", 0.75, 1.50, 0.87, 1.50),
    BilateralTiming("thumb_delay_220ms", 0.75, 1.50, 0.97, 1.50),
    BilateralTiming("index_delay_120ms", 0.87, 1.50, 0.75, 1.50),
)


def timing_fractions(t: np.ndarray, timing: BilateralTiming, *, release: bool = False) -> np.ndarray:
    """Per-joint close fraction strictly inside [CLOSE, PRELOAD] (slow smooth cubic ramp)."""
    t = np.asarray(t, dtype=float)
    f = np.zeros((len(t), 20), dtype=float)
    f_idx = _ramp(t, timing.index_start_s, timing.index_end_s)
    f_th = _ramp(t, timing.thumb_start_s, timing.thumb_end_s)
    f[:, :16] = f_idx[:, None]
    f[:, 16:] = f_th[:, None]
    if release:
        f = f * (1.0 - _ramp(t, RELEASE_START, RELEASE_END))[:, None]
    return f


def simulate_bilateral_whole_pickup(
    rig,
    inertials: dict,
    data: dict,
    trial: Trial,
    timing: BilateralTiming,
    *,
    cad,
    solids: audits.Solids,
    unpowered: bool = False,
    release: bool = False,
    mu: float | None = None,
    dt: float = 0.001,
    case_label: str = "nominal",
    record_frames: bool = False,
    fps: int = 30,
) -> tuple[dict, dict, dict | None]:
    """Unmodified MuJoCo slab physics + 1000 Hz whole-pickup audit (bit-for-bit identical to grasp.simulate for sync)."""
    grasp.check(rig, trial)
    m = compiled(rig, inertials, trial, mu=mu, cad=cad)
    if m.neq or m.joint("object").type[0] != mj.mjtJoint.mjJNT_FREE:
        raise ValueError("Requires an unconstrained free object")
    m.opt.timestep = dt
    if unpowered:
        m.opt.disableactuator = 1
    d = mj.MjData(m)
    joints, digits = rig.sk.JOINTS, rig.sk.DIGITS
    pre, grip = np.deg2rad(np.ravel(trial.pre)), np.deg2rad(np.ravel(trial.grip))
    hand_q = np.array([m.joint(j).qposadr[0] for j in joints])
    hand_v = np.array([m.joint(j).dofadr[0] for j in joints])
    d.qpos[hand_q] = pre
    n = round(END / dt)
    t = np.arange(n) * dt
    fracs = timing_fractions(t, timing, release=release)
    targets = pre[None, :] + fracs * (grip - pre)[None, :]
    controls = np.column_stack((targets, -APPROACH * _ramp(t, START, CLOSE), LIFT * _ramp(t, RAISE, HOLD)))
    gravity = m.opt.gravity.copy()
    palm, obj, object_geom = m.body("palm").id, m.body("object").id, m.geom("object").id
    supports = {m.geom("table").id} | ({m.geom("stand").id} if trial.stand_mm else set())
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
        torque[i] = d.actuator_force[:m.nu - 2]

        capture = i in capture_steps
        step_obj: dict[str, list] = {}
        step_fix: list[tuple[str, str, float, float]] = []
        step_self: list[tuple[str, str, str, str, float, float]] = []
        f_patches = defaultdict(lambda: dict(f=0.0, fric=np.zeros(3), depth=0.0, pos_w=np.zeros(3), pos_l=np.zeros(3), n_w=np.zeros(3), body="")) if capture else None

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
                        local = d.xmat[link].reshape(3, 3).T
                        rec = f_patches[part_name]
                        rec["f"] += float(force[0])
                        rec["fric"] += force[1] * frame[1] + force[2] * frame[2]
                        rec["depth"] = max(rec["depth"], depth_mm)
                        rec["pos_w"] += float(force[0]) * (c.pos / MM)
                        rec["pos_l"] += float(force[0]) * (local @ (c.pos - d.xpos[link]) / MM)
                        rec["n_w"] += float(force[0]) * frame[0]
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
            c_out = []
            for pname, rec in sorted(f_patches.items()):
                fn = rec["f"]
                nn = float(np.linalg.norm(rec["n_w"]))
                mat = part_materials.get(pname, "")
                bkt = audits.classify_contact_part(pname, mat)
                c_out.append(dict(
                    part=pname, body=rec["body"], material=mat, bucket=bkt,
                    approved_soft=(bkt == "soft_elastomer_pad"), normal_N=round(fn, 4),
                    friction_world_N=[round(float(x), 4) for x in rec["fric"]],
                    max_depth_mm=round(rec["depth"], 4),
                    load_fraction=round(fn / total_f, 4) if total_f > 1e-9 else 0.0,
                    pos_world_mm=[round(float(x), 3) for x in (rec["pos_w"] / fn)],
                ))
            raw_frames.append(dict(
                step=int(i), t_s=round(float(t[i]), 4), phase=phase_at(float(t[i]), release=release),
                q_deg=[round(float(x), 3) for x in np.rad2deg(q[i])],
                palm_pos_mm=[round(float(x / MM), 3) for x in wrist[i]],
                palm_quat_wxyz=[round(float(x), 6) for x in d.xquat[palm]],
                object_pos_mm=[round(float(x / MM), 3) for x in center[i]],
                object_quat_wxyz=[round(float(x), 6) for x in rotation[i]],
                support_N=round(float(supported[i]), 4), contacts=c_out,
            ))

    m.opt.gravity[:] = gravity
    if np.any(d.warning.number) or not np.isclose(d.time, END, atol=dt):
        raise RuntimeError(f"{trial.name}: MuJoCo warning or reset {d.warning.number}")
    v = dict(
        t=t, q=q, speed=speed, torque=torque, wrist=wrist, center=center, rotation=rotation, normal=normal,
        supported=supported, table_touch=table_touch, self_depth=self_depth, object_depth=object_depth,
        start_gap=gap, initial_self_depth=initial_self_depth, hand_up=hand_up, palm_quat=d.xquat[palm].copy(),
        touches=touches, self_pairs=self_pairs, brushed=brushed, loads=None,
    )
    sc = score.score(rig, trial, case_label, v)
    ta = audits.audit(rig, solids, trial, v, samples=12)
    hc = clean_grasp_verdict(sc, ta)
    ht = classify_tips_only_verdict(sc, ta)
    wp = evaluate_whole_pickup(v, acc, sc, hc, ht, ta["path"], release=release)
    return sc, wp, (dict(timing=timing.name, frames=raw_frames) if record_frames else None)


def _rows_allowed(rig, vec20: np.ndarray) -> tuple:
    ok = np.rad2deg(rig.allowed(np.deg2rad(vec20))).reshape(5, 4).round(3).tolist()
    return tuple(tuple(r) for r in ok)


def _trial_from_dict(d: dict) -> Trial:
    def _tup(v):
        return tuple(_tup(x) for x in v) if isinstance(v, list) else v
    return Trial(**{k: _tup(v) for k, v in d.items()})


def generate_level_card_candidates(rig, seed: Trial, solids: audits.Solids | None = None) -> list[tuple[str, Trial]]:
    """Generate physics-grounded zero-couple (|dZ| < 1.5 mm) lateral card poses centered on the pad midpoint."""
    cands: list[tuple[str, Trial]] = [("plate_lat_seed0", seed)]
    p_grip = np.ravel(seed.grip).astype(float)
    # Exact zero-couple legal key-pinch poses found by kinematic leveling (|dZ| = 0.01..1.2 mm)
    # (tag, index_mcp, index_pip, index_dip, thumb_opp, thumb_cmc, thumb_mcp, thumb_ip)
    level_poses = [
        ("zc_50_95_0_15_25_45", 50.0, 95.0, 0.0, 15.0, 25.0, 45.0, 12.0),
        ("zc_35_95_20_25_15_30", 35.0, 95.0, 20.0, 25.0, 15.0, 30.0, 12.0),
        ("zc_50_80_20_25_25_30", 50.0, 80.0, 20.0, 25.0, 25.0, 30.0, 12.0),
        ("zc_35_95_0_25_15_15", 35.0, 95.0, 0.0, 25.0, 15.0, 15.0, 12.0),
        ("zc_35_80_40_25_15_15", 35.0, 80.0, 40.0, 25.0, 15.0, 15.0, 12.0),
        ("zc_35_105_0_25_15_30", 35.0, 105.0, 0.0, 25.0, 15.0, 30.0, 12.0),
        ("zc_35_95_20_15_5_45", 35.0, 95.0, 20.0, 15.0, 5.0, 45.0, 12.0),
        ("zc_50_80_20_22_22_34", 50.0, 80.0, 20.0, 22.0, 22.0, 34.0, 14.0),
        ("zc_45_90_15_22_20_32", 45.0, 90.0, 15.0, 22.0, 20.0, 32.0, 12.0),
        ("zc_40_95_10_20_18_35", 40.0, 95.0, 10.0, 20.0, 18.0, 35.0, 12.0),
    ]
    c_th = solids.mesh["thumb_ip_pad"].centroid if solids is not None else np.array([2.4, 18.0, -1.7])
    c_ix = solids.mesh["plate_index_dip_cup"].centroid if solids is not None else np.array([0.0, 18.5, -0.5])

    for tag, im, ip, idip, to, tc, tm, tip in level_poses:
        grip = p_grip.copy()
        grip[1], grip[2], grip[3] = im, ip, idip
        grip[16], grip[17], grip[18], grip[19] = to, tc, tm, tip
        # Symmetric pre-grasp opening: index opens along MCP/PIP, thumb opens along opp/CMC/MCP
        pre = grip.copy()
        pre[1] = max(0.0, im - 10.0)
        pre[2] = max(0.0, ip - 6.0)
        pre[16] = max(0.0, to - 6.0)
        pre[17] = tc + 6.0
        pre[18] = max(0.0, tm - 8.0)

        fg = rig.sk.frames(rig.named(grip))
        p_th = fg["thumb_ip"][:3, :3] @ c_th + fg["thumb_ip"][:3, 3]
        p_ix = fg["index_dip"][:3, :3] @ c_ix + fg["index_dip"][:3, 3]
        mid = 0.5 * (p_th + p_ix)
        # Try midpoint and small shifts in palm X (between pads) and palm Z (approach depth)
        for dx, dz in ((0.0, 0.0), (0.0, -3.0), (0.0, 3.0)):
            ctr = tuple((mid + np.array([dx, 0.0, dz], dtype=float)).round(3).tolist())
            cand = replace(seed, pre=_rows_allowed(rig, pre), grip=_rows_allowed(rig, grip), center_mm=ctr)
            try:
                grasp.check(rig, cand)
                cands.append((f"{tag}_z{dz:+g}", cand))
            except ValueError:
                continue
    return cands


_W = {}


def _init_worker(mp_str: str):
    rig = rigs.load("slim")
    data = inertia.read_manifest(rig, Path(mp_str), provisional=False)
    inert = inertia.resolve(rig, data)
    solids = audits.Solids(data)
    cad = replay.contacts(rig, replay.pieces(data, "slab"))
    _W.update(rig=rig, data=data, inert=inert, solids=solids, cad=cad)


def _eval_task(task: tuple) -> dict:
    cid, t_idx, split, cname, tr_dict, kw = task
    tr = _trial_from_dict(tr_dict)
    timing = TIMINGS[t_idx]
    sc, wp, _ = simulate_bilateral_whole_pickup(
        _W["rig"], _W["inert"], _W["data"], tr, timing,
        cad=_W["cad"], solids=_W["solids"], case_label=cname, **kw,
    )
    b = wp["full_sequence_contacts"]["buckets"]
    parts = wp["full_sequence_contacts"]["parts"]
    t_th = parts.get("thumb_ip_pad", {}).get("first_s")
    t_ix = parts.get("plate_index_dip_cup", {}).get("first_s")
    dt_lag = round(abs(t_th - t_ix), 4) if (t_th is not None and t_ix is not None) else None
    return dict(
        candidate=cid,
        timing=timing.name,
        split=split,
        case=cname,
        sim_retained=bool(sc["retained"]),
        whole_pickup_class=wp["whole_pickup_class"],
        clean_whole_pickup_full_soft=bool(wp["clean_whole_pickup_full_soft"]),
        no_go_reasons="; ".join(wp["no_go_reasons"]),
        end_lift_mm=sc["end_lift_mm"],
        max_slip_mm=sc["max_slip_mm"],
        max_rotation_deg=sc["max_rotation_deg"],
        peak_torque_Nm=sc["peak_torque_Nm"],
        end_normal_N=sc["end_normal_N"],
        prelift_rot_deg=wp["prelift_kinematics"]["prelift_max_rotation_deg"],
        prelift_disp_mm=wp["prelift_kinematics"]["prelift_max_displacement_mm"],
        support_lost_first_s=wp["prelift_kinematics"]["support_lost_first_s"],
        thumb_first_s=t_th,
        index_first_s=t_ix,
        arrival_lag_s=dt_lag,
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
    p.add_argument("--plate-grasps", type=Path, required=True)
    p.add_argument("--jobs", type=int, default=2)
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--scratch", type=Path, required=True)
    args = p.parse_args()

    jobs = max(1, min(2, args.jobs))
    t0 = monotonic()
    rig = rigs.load("slim")
    data = inertia.read_manifest(rig, args.plate_manifest, provisional=False)
    minfo = _validate_manifest_header(args.plate_manifest, data)
    fcl_ws = FCLWorkspace(rig, data)
    seed = {t.name: t for t in load(rig, args.plate_grasps)}["lateral"]

    args.out.mkdir(parents=True, exist_ok=True)
    args.scratch.mkdir(parents=True, exist_ok=True)

    # Stage 1: Screen candidates for approach clearance, rules, self-clashes, loom clearance, and pad dZ
    cands = generate_level_card_candidates(rig, seed, fcl_ws.solids)
    R_wfp = grasp.stage_rotation(seed)
    s1_rows, survivors = [], []
    for cid, tr in cands:
        gate = fcl_ws.gate_candidate(tr, min_approach_mm=1.5, min_forbidden_mm=-1e9)
        lrows = check_local_reachability_and_looms(rig, data, fcl_ws.solids, tr)
        min_loom = min(r["min_object_to_loom_mm"] for r in lrows)
        loom_clashes = max(r["new_loom_solid_clashes"] for r in lrows)
        # Exact world vertical offset dZ = Z_world(thumb_ip_pad) - Z_world(plate_index_dip_cup) at grip
        fg = rig.sk.frames(rig.named(np.ravel(tr.grip)))
        p_th = R_wfp @ (fg["thumb_ip"][:3, :3] @ fcl_ws.solids.mesh["thumb_ip_pad"].centroid + fg["thumb_ip"][:3, 3])
        p_ix = R_wfp @ (fg["index_dip"][:3, :3] @ fcl_ws.solids.mesh["plate_index_dip_cup"].centroid + fg["index_dip"][:3, 3])
        dz_couple_mm = float(p_th[2] - p_ix[2])
        passed = bool(gate.passed and loom_clashes == 0)
        s1_rows.append(dict(
            candidate=cid, passed=passed, approach_min_gap_mm=gate.approach_min_gap_mm,
            min_loom_mm=round(min_loom, 3), loom_clashes=loom_clashes,
            pad_vertical_couple_dZ_mm=round(dz_couple_mm, 2), reasons="; ".join(gate.reasons),
        ))
        if passed or cid == "plate_lat_seed0":
            survivors.append((cid, tr, min_loom, abs(dz_couple_mm)))
    _write_csv(args.out / "stage1_level_screen.csv", s1_rows)
    # Keep seed0 + top 18 best-leveled & loom-clear poses for nominal screening
    survivors_sorted = [survivors[0]] + sorted(survivors[1:], key=lambda x: (x[2] < 0.0, x[3], -x[2]))[:18]
    cand_map = {c[0]: c[1] for c in survivors_sorted}
    loom_map = {c[0]: c[2] for c in survivors_sorted}
    print(f"Stage 1: {len(survivors)}/{len(cands)} passed; sending {len(survivors_sorted)} poses x {len(TIMINGS)} timings to 1000 Hz nominal", flush=True)

    with ProcessPoolExecutor(jobs, initializer=_init_worker, initargs=(str(args.plate_manifest),)) as pool:
        # Stage 2a: Nominal screening across all selected poses x 4 bilateral timings
        nom_tasks = [
            (cid, ti, "train_nominal", "nominal", dump(cand_map[cid]), {})
            for cid in cand_map for ti in range(len(TIMINGS))
        ]
        nom_res = list(pool.map(_eval_task, nom_tasks))

        def _rank(r):
            forb = r["hood_peak_N"] + r["stator_peak_N"] + r["nail_peak_N"] + r["metal_peak_N"]
            return (
                int(r["clean_whole_pickup_full_soft"]),
                int(r["sim_retained"]),
                int(loom_map[r["candidate"]] >= 0.0),
                -forb,
                -r["prelift_rot_deg"],
                -r["max_slip_mm"],
            )
        nom_res.sort(key=_rank, reverse=True)
        n_clean = sum(r["clean_whole_pickup_full_soft"] for r in nom_res)
        print(f"Stage 2a Nominal: {n_clean}/{len(nom_res)} clean_whole_pickup_full_soft | top={nom_res[0]['candidate']}/{nom_res[0]['timing']} ({nom_res[0]['whole_pickup_class']}, pre_rot={nom_res[0]['prelift_rot_deg']}deg, hood={nom_res[0]['hood_peak_N']}, stat={nom_res[0]['stator_peak_N']})", flush=True)

        # Stage 2b: Evaluate top 4 (candidate, timing) pairs on 6 axial +/-2mm training offsets
        t_idx_by_name = {tm.name: idx for idx, tm in enumerate(TIMINGS)}
        top_pairs = [(r["candidate"], r["timing"]) for r in nom_res[:4]]
        t2_tasks = [
            (cid, t_idx_by_name[tname], "train_2mm", cname, dump(shifted(cand_map[cid], **delta)), {})
            for cid, tname in top_pairs for cname, delta in TRAIN_AXIAL_2MM
        ]
        t2_res = list(pool.map(_eval_task, t2_tasks))

        nom_by_pair = {(r["candidate"], r["timing"]): r for r in nom_res}
        best_pair, best_key = None, None
        for cid, tname in top_pairs:
            sub = [nom_by_pair[(cid, tname)]] + [r for r in t2_res if r["candidate"] == cid and r["timing"] == tname]
            n_soft = sum(r["clean_whole_pickup_full_soft"] for r in sub)
            n_ret = sum(r["sim_retained"] for r in sub)
            forb = sum(r["hood_peak_N"] + r["stator_peak_N"] + r["nail_peak_N"] + r["metal_peak_N"] for r in sub)
            m_rot = float(np.mean([r["prelift_rot_deg"] for r in sub]))
            key = (n_soft, n_ret, int(loom_map[cid] >= 0.0), -forb, -m_rot)
            print(f"  [TRAIN] {cid:34s} {tname:18s} clean_soft={n_soft}/7 ret={n_ret}/7 forb_N={forb:.2f} pre_rot={m_rot:.1f}deg loom={loom_map[cid]:.2f}mm", flush=True)
            if best_key is None or key > best_key:
                best_key, best_pair = key, (cid, tname)

        # FREEZE winner + SHA-256 fingerprint before touching held-out
        w_cid, w_tname = best_pair
        w_tr = cand_map[w_cid]
        w_ti = t_idx_by_name[w_tname]
        fp = sha256(f"{candidate_fingerprint(w_tr)}:{w_tname}".encode()).hexdigest()
        print(f"FROZEN WINNER: {w_cid} / {w_tname} fp={fp[:16]} (train_clean_soft={best_key[0]}/7)", flush=True)

        # Stage 3: Disjoint held-out oblique + 4 mandatory controls + half_step
        ho_tasks = [(w_cid, w_ti, "held_out_oblique", cname, dump(shifted(w_tr, **delta)), {}) for cname, delta in HELD_OUT_WHOLE_CYCLE]
        ho_res = list(pool.map(_eval_task, ho_tasks))
        ctrl_tasks = [
            (w_cid, w_ti, "control", "held_open", dump(replace(w_tr, grip=w_tr.pre)), {}),
            (w_cid, w_ti, "control", "unpowered", dump(w_tr), dict(unpowered=True)),
            (w_cid, w_ti, "control", "release", dump(w_tr), dict(release=True)),
            (w_cid, w_ti, "control", "slick_mu0.08", dump(w_tr), dict(mu=CONTACT["slick_friction"])),
            (w_cid, w_ti, "control", "half_step", dump(w_tr), dict(dt=0.0005)),
        ]
        ctrl_res = list(pool.map(_eval_task, ctrl_tasks))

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
        schema="hand20.slim.search.card_approach.v0.1",
        qualification="historic_calibration_plate_master58_non_publishable",
        publishable=False,
        wall_s=round(monotonic() - t0, 2),
        jobs=jobs,
        plate_manifest_sha256_16=minfo["manifest_sha256"][:16],
        geometry_id=rig.geometry_id(),
        frozen_winner=dict(
            candidate_id=w_cid,
            timing=w_tname,
            fingerprint_sha256=fp,
            trial=dump(w_tr),
            min_loom_mm=round(loom_map[w_cid], 3),
            train_clean_soft=best_key[0],
            train_total=7,
            held_out_clean_soft=sum(r["clean_whole_pickup_full_soft"] for r in ho_res),
            held_out_total=len(ho_res),
            half_step_clean_soft=bool(c_map["half_step"]["clean_whole_pickup_full_soft"]),
            controls_ok=ctrls_ok,
            controls=c_map,
        ),
        top5_nominal=nom_res[:5],
    )
    (args.out / "card_approach_summary.json").write_text(json.dumps(summary, indent=2, allow_nan=False) + "\n")
    print(f"CARD163 COMPLETE in {summary['wall_s']}s | winner={w_cid}/{w_tname} train_soft={best_key[0]}/7 held_out_soft={summary['frozen_winner']['held_out_clean_soft']}/6 half_step={summary['frozen_winner']['half_step_clean_soft']} ctrls={ctrls_ok} loom={loom_map[w_cid]:.2f}mm", flush=True)


if __name__ == "__main__":
    main()
