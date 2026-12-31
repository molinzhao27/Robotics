"""Insertion-depth approach-tolerance study: graded pre-close & thumb/finger lead vs simultaneous close.

Pure open-loop, feedback-free study on untouched canonical bare mechanism CAD (412 parts) using the
frozen training-selected 32 g sphere from robust93. No ground-truth offset or object pose is ever
provided to the controller. Original torque cap (0.21 N*m), timing budget (START..END), lift height,
slip, rotation, and strict material-truth criteria (clean_grasp_verdict) are kept unchanged.

  - Stage 1: Screens actual curved intermediate poses q(t) along [CLOSE, PRELOAD] against 20-axis
    profile rules, actual-STL solid self-clashes, and all 55 reference wire/loom STLs.
  - Stage 2 (Selection ONLY): Evaluates preregistered profiles on nominal + 6 axial +/-2 mm offsets.
  - Stage 3 (Disjoint Withheld Test + Controls): Evaluates comparator (simultaneous_baseline) and
    selected profile on 8 brand-new +/-1..3 mm oblique offsets (disjoint from TRAIN_2MM and HELD_OUT)
    plus mandatory held_open, release, unpowered, slick_mu0.08, and half_step controls, followed by
    a post-hoc 0.5 mm depth-bracket diagnostic to report physically useful depth tolerance in mm.

    python -m slim.simulation.search.depth_study \
        --manifest <final-core93/out/slim/mechanism/manifest.json> \
        --robust-json <robust93/out/robust_select_summary.json> \
        --out <out_dir>
"""
from __future__ import annotations

import argparse
import csv
from dataclasses import dataclass, replace
from hashlib import sha256
import json
from pathlib import Path
from time import monotonic

import fcl
import mujoco as mj
import numpy as np

from .. import audit as audits, grasp, inertia, replay, rig as rigs, score
from ..comparative import clean_grasp_verdict
from ..grasp import (
    APPROACH, CLOSE, END, HOLD, LIFT, PRELOAD, RAISE, RELEASE_END, RELEASE_START, START,
    Trial, _ramp, _shake, compiled, placement, shifted,
)
from ..rig import CONTACT, MM
from .geometry import FCLWorkspace, object_fcl
from .robust_select import TRAIN_2MM
from .robustness import build_reference_loom_fcl


@dataclass(frozen=True)
class CloseProfile:
    """Open-loop joint-ramp schedule strictly within [CLOSE, PRELOAD]."""
    name: str
    kind: str  # 'simultaneous', 'stagger', 'graded', 'graded_stagger'
    thumb_window: tuple[float, float] = (CLOSE, PRELOAD)
    finger_window: tuple[float, float] = (CLOSE, PRELOAD)
    preclose_frac: float = 0.0
    preclose_split_s: float = 1.15
    lead_digit: str = "none"  # 'thumb' or 'finger' for graded_stagger


PREREGISTERED_PROFILES: tuple[CloseProfile, ...] = (
    CloseProfile("simultaneous_baseline", "simultaneous"),
    CloseProfile("thumb_lead_20", "stagger", thumb_window=(0.75, 1.35), finger_window=(0.90, 1.50)),
    CloseProfile("thumb_lead_35", "stagger", thumb_window=(0.75, 1.24), finger_window=(1.01, 1.50)),
    CloseProfile("finger_lead_20", "stagger", thumb_window=(0.90, 1.50), finger_window=(0.75, 1.35)),
    CloseProfile("finger_lead_35", "stagger", thumb_window=(1.01, 1.50), finger_window=(0.75, 1.24)),
    CloseProfile("graded_preclose_40", "graded", preclose_frac=0.40, preclose_split_s=1.15),
    CloseProfile("graded_thumb_lead", "graded_stagger", preclose_frac=0.60, lead_digit="thumb"),
    CloseProfile("graded_finger_lead", "graded_stagger", preclose_frac=0.60, lead_digit="finger"),
)

# Brand-new disjoint withheld +/-1..3 mm oblique offsets (disjoint from TRAIN_2MM and HELD_OUT)
WITHHELD_OBLIQUE: tuple[tuple[str, dict[str, float]], ...] = (
    ("obl_d+1.5_u+1.5", dict(depth=1.5, up=1.5)),
    ("obl_d-1.5_u+1.5", dict(depth=-1.5, up=1.5)),
    ("obl_d+1.5_a-1.5", dict(depth=1.5, along=-1.5)),
    ("obl_d-1.5_a-1.5", dict(depth=-1.5, along=-1.5)),
    ("obl_d+1.0_u-1.5_a+1.0", dict(depth=1.0, up=-1.5, along=1.0)),
    ("obl_d-1.0_u+2.0_a-1.5", dict(depth=-1.0, up=2.0, along=-1.5)),
    ("obl_d+2.0_u+1.0_a-2.0", dict(depth=2.0, up=1.0, along=-2.0)),
    ("obl_d-2.0_u-1.0_a+1.5", dict(depth=-2.0, up=-1.0, along=1.5)),
)

# Post-hoc diagnostic bracket (NEVER used for selection) to report plain-English depth tolerance
DEPTH_BRACKET_MM: tuple[float, ...] = (-2.0, -1.5, -1.0, -0.5, 0.0, 0.5, 1.0, 1.5, 2.0)


def profile_fractions(t: np.ndarray, profile: CloseProfile, *, release: bool = False) -> np.ndarray:
    """Return (len(t), 20) close fractions in [0, 1] strictly inside [CLOSE, PRELOAD]."""
    t = np.asarray(t, dtype=float)
    f = np.zeros((len(t), 20), dtype=float)
    if profile.kind == "simultaneous":
        c = _ramp(t, CLOSE, PRELOAD)
        f[:, :] = c[:, None]
    elif profile.kind == "stagger":
        f_fing = _ramp(t, *profile.finger_window)
        f_thmb = _ramp(t, *profile.thumb_window)
        f[:, :16] = f_fing[:, None]
        f[:, 16:] = f_thmb[:, None]
    elif profile.kind == "graded":
        p = profile.preclose_frac
        s = profile.preclose_split_s
        c = p * _ramp(t, CLOSE, s) + (1.0 - p) * _ramp(t, s, PRELOAD)
        f[:, :] = c[:, None]
    elif profile.kind == "graded_stagger":
        p = profile.preclose_frac
        lead = p * _ramp(t, 0.75, 1.05) + (1.0 - p) * _ramp(t, 1.20, PRELOAD)
        follow = p * _ramp(t, 0.90, 1.20) + (1.0 - p) * _ramp(t, 1.20, PRELOAD)
        if profile.lead_digit == "thumb":
            f[:, :16] = follow[:, None]
            f[:, 16:] = lead[:, None]
        else:
            f[:, :16] = lead[:, None]
            f[:, 16:] = follow[:, None]
    else:
        raise ValueError(f"Unknown profile kind: {profile.kind}")
    if release:
        f = f * (1.0 - _ramp(t, RELEASE_START, RELEASE_END))[:, None]
    return f


def screen_staged_path(rig, data: dict, solids: audits.Solids, trial: Trial,
                       profile: CloseProfile, *, n_samples: int = 9) -> dict:
    """Screen actual curved intermediate poses q(t) along [CLOSE, PRELOAD] against rules, solids, and 55 looms."""
    ref_names, ref_bodies, ref_bvhs, ref_radii = build_reference_loom_fcl(data)
    neutral_frames = rig.sk.frames()
    solids.place(neutral_frames)
    mated_solids = solids.meeting()

    def ref_solid_clashes(frames):
        hits = set()
        for rn in ref_names:
            t_m = frames[ref_bodies[rn]]
            ref_bvhs[rn].setTransform(fcl.Transform(t_m[:3, :3], t_m[:3, 3]))
            rc = t_m[:3, :3] @ ref_radii[rn][0] + t_m[:3, 3]
            rrad = ref_radii[rn][1]
            rb = ref_bodies[rn]
            for i, sn in enumerate(solids.names):
                if solids.parts[sn] == rb:
                    continue
                if np.linalg.norm(rc - solids.centre[i]) >= rrad + solids.size[i]:
                    continue
                if fcl.collide(ref_bvhs[rn], solids.bvh[sn], fcl.CollisionRequest(), fcl.CollisionResult()):
                    hits.add((rn, sn))
        return hits

    mated_ref = ref_solid_clashes(neutral_frames)
    ts = np.linspace(CLOSE, PRELOAD, n_samples)
    fracs = profile_fractions(ts, profile)
    pre = np.ravel(trial.pre).astype(float)
    grip = np.ravel(trial.grip).astype(float)
    r_stage = grasp.stage_rotation(trial)
    x_palm = np.asarray(trial.center_mm, dtype=float)
    obj = fcl.CollisionObject(object_fcl(trial), fcl.Transform(r_stage.T, x_palm))
    req = fcl.DistanceRequest(enable_nearest_points=False)

    all_warnings = set()
    max_solid_clashes = 0
    max_loom_clashes = 0
    min_loom_mm = float("inf")
    for k in range(n_samples):
        qk = pre + fracs[k] * (grip - pre)
        for w in rig.warnings(qk):
            all_warnings.add(w)
        frames = rig.sk.frames(rig.named(qk))
        solids.place(frames)
        max_solid_clashes = max(max_solid_clashes, len(solids.meeting() - mated_solids))
        max_loom_clashes = max(max_loom_clashes, len(ref_solid_clashes(frames) - mated_ref))
        for rn in ref_names:
            dres = fcl.DistanceResult()
            d = float(fcl.distance(ref_bvhs[rn], obj, req, dres))
            if d < min_loom_mm:
                min_loom_mm = d

    passed = (not all_warnings and max_solid_clashes == 0 and max_loom_clashes == 0 and min_loom_mm >= 0.5)
    return dict(
        profile=profile.name,
        path_passed=passed,
        rule_warnings=";".join(sorted(all_warnings)),
        max_solid_clashes=max_solid_clashes,
        max_loom_clashes=max_loom_clashes,
        min_object_to_loom_mm=round(min_loom_mm, 3),
    )


def simulate_staged(rig, inertials, trial: Trial, profile: CloseProfile, *,
                    unpowered: bool = False, release: bool = False, mu=None,
                    shake: float = 0.0, dt: float = 0.001, cad=None) -> dict:
    """Identical MuJoCo physics loop to grasp.simulate(), differing ONLY in open-loop close profile."""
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
    fracs = profile_fractions(t, profile, release=release)
    targets = pre[None, :] + fracs * (grip - pre)[None, :]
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
    for i, ctrl in enumerate(controls):
        d.ctrl[:] = ctrl
        m.opt.gravity[:] = gravity - sway[i]
        q[i], speed[i] = d.qpos[hand_q], d.qvel[hand_v]
        mj.mj_step(m, d)
        wrist[i], center[i], rotation[i] = d.xpos[palm], d.xpos[obj], d.xquat[obj]
        torque[i] = d.actuator_force[:m.nu - 2]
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
                touches=touches, self_pairs=self_pairs, brushed=brushed, loads=None)


def _eval_case(rig, inertials, solids, cad, profile: CloseProfile, split: str, case_name: str,
               trial: Trial, **sim_kw) -> dict:
    v = simulate_staged(rig, inertials, trial, profile, cad=cad, **sim_kw)
    sc = score.score(rig, trial, case_name, v)
    ta = audits.audit(rig, solids, trial, v, samples=12)
    gv = clean_grasp_verdict(sc, ta)
    ch = ta["contact_hygiene"]
    return dict(
        profile=profile.name,
        split=split,
        case=case_name,
        sim_retained=bool(sc["retained"]),
        clean_functional_grasp=bool(gv["clean_functional_grasp"]),
        clean_soft_pad_grasp=bool(gv["clean_soft_pad_grasp"]),
        contact_surface_class=gv["contact_surface_class"],
        reject_reasons="; ".join(gv["reject_reasons"]),
        end_lift_mm=sc["end_lift_mm"],
        max_slip_mm=sc["max_slip_mm"],
        hold_slip_mm=sc["hold_slip_mm"],
        max_rotation_deg=sc["max_rotation_deg"],
        peak_torque_Nm=sc["peak_torque_Nm"],
        at_cap_s=sc["at_cap_s"],
        end_normal_N=sc["end_normal_N"],
        soft_elastomer_share=gv["soft_elastomer_share"],
        intended_rigid_tip_share=gv["intended_rigid_tip_share"],
        other_hard_part_share=gv["other_hard_part_share"],
        unknown_material_share=gv["unknown_material_share"],
        new_clashes=len(ta["path"]["new_part_contacts"]),
        screw_contact=bool(ch["screw_head_contact"]),
        backing_parts=json.dumps(ch["backing_or_hardware_parts"], sort_keys=True),
        other_hard_parts=json.dumps(ch["other_hard_parts"], sort_keys=True),
    )


def _trial_from_dict(d: dict) -> Trial:
    def _tup(v):
        return tuple(_tup(x) for x in v) if isinstance(v, list) else v
    return Trial(**{k: _tup(v) for k, v in d.items()})


def _write_csv(path: Path, rows: list[dict]):
    if not rows:
        return
    with path.open("w", newline="") as f:
        w = csv.DictWriter(f, list(rows[0].keys()), lineterminator="\n")
        w.writeheader()
        w.writerows(rows)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--manifest", type=Path, required=True)
    p.add_argument("--robust-json", type=Path, required=True)
    p.add_argument("--out", type=Path, required=True)
    args = p.parse_args()

    t0 = monotonic()
    rig = rigs.load("slim")
    data = inertia.read_manifest(rig, args.manifest, provisional=False)
    if data["variant"] != "mechanism":
        raise SystemExit(f"Expected bare mechanism manifest, got {data['variant']!r}")
    inertials = inertia.resolve(rig, data)
    solids = audits.Solids(data)
    cad = replay.contacts(rig, replay.pieces(data, "slab"))

    rob_doc = json.loads(args.robust_json.read_text())
    trial = _trial_from_dict(rob_doc["selected_trial"])
    grasp.check(rig, trial)
    args.out.mkdir(parents=True, exist_ok=True)

    # Stage 1: Curved-path screening against rules, solids, and 55 reference wire/loom STLs
    t_s1 = monotonic()
    path_rows, path_clean_profiles = [], []
    for prof in PREREGISTERED_PROFILES:
        pr = screen_staged_path(rig, data, solids, trial, prof)
        path_rows.append(pr)
        if pr["path_passed"]:
            path_clean_profiles.append(prof)
    t_s1 = round(monotonic() - t_s1, 2)
    _write_csv(args.out / "stage1_curved_path_screen.csv", path_rows)
    print(f"Stage 1 Curved Path Screen: {len(path_clean_profiles)}/{len(PREREGISTERED_PROFILES)} passed in {t_s1}s", flush=True)

    # Stage 2: Tuning STRICTLY on nominal + 6 axial +/-2 mm offsets (zero peeking at withheld set)
    t_s2 = monotonic()
    train_rows, train_board = [], []
    for prof in path_clean_profiles:
        prows = [_eval_case(rig, inertials, solids, cad, prof, "train_nominal", "baseline", trial)]
        for cname, delta in TRAIN_2MM:
            prows.append(_eval_case(rig, inertials, solids, cad, prof, "train_2mm", cname, shifted(trial, **delta)))
        train_rows.extend(prows)
        n_tot = sum(r["clean_functional_grasp"] for r in prows)
        n_2mm = sum(r["clean_functional_grasp"] for r in prows[1:])
        n_depth = sum(r["clean_functional_grasp"] for r in prows if r["case"] in ("depth_-2mm", "depth_+2mm"))
        slips = [r["max_slip_mm"] for r in prows if r["clean_functional_grasp"]]
        rots = [r["max_rotation_deg"] for r in prows if r["clean_functional_grasp"]]
        entry = dict(
            profile=prof.name,
            train_total_clean=n_tot,
            train_2mm_clean=n_2mm,
            train_depth_2mm_clean=n_depth,
            nom_clean=prows[0]["clean_functional_grasp"],
            nom_slip_mm=prows[0]["max_slip_mm"],
            nom_torque_Nm=prows[0]["peak_torque_Nm"],
            train_mean_slip_mm=round(float(np.mean(slips)), 3) if slips else 999.0,
            train_max_rot_deg=round(float(max(rots)), 3) if rots else 999.0,
            depth_m2_status=next(r["reject_reasons"] or "CLEAN" for r in prows if r["case"] == "depth_-2mm"),
            depth_p2_status=next(r["reject_reasons"] or "CLEAN" for r in prows if r["case"] == "depth_+2mm"),
        )
        train_board.append(entry)
        print(
            f"  [TRAIN] {prof.name:22s} tot={n_tot}/7 depth2mm={n_depth}/2 "
            f"slip={entry['train_mean_slip_mm']:.2f}mm d-2={entry['depth_m2_status'][:24]} d+2={entry['depth_p2_status'][:24]}",
            flush=True,
        )
    t_s2 = round(monotonic() - t_s2, 2)
    train_board.sort(key=lambda r: (r["train_total_clean"], r["train_depth_2mm_clean"], -r["train_mean_slip_mm"], -r["train_max_rot_deg"], -r["nom_torque_Nm"]), reverse=True)
    _write_csv(args.out / "stage2_train_2mm_detail.csv", train_rows)
    _write_csv(args.out / "stage2_train_leaderboard.csv", train_board)

    # Select winner strictly by training leaderboard; always compare against simultaneous_baseline
    prof_by_name = {p.name: p for p in PREREGISTERED_PROFILES}
    selected_name = train_board[0]["profile"]
    best_non_base = next((r["profile"] for r in train_board if r["profile"] != "simultaneous_baseline"), None)
    eval_names = list(dict.fromkeys([n for n in ("simultaneous_baseline", selected_name, best_non_base) if n]))

    # Stage 3: Disjoint Withheld +/-1..3 mm Oblique Test + Mandatory 5 Controls + Post-Hoc Depth Bracket
    t_s3 = monotonic()
    withheld_rows, control_rows, bracket_rows = [], [], []
    for pname in eval_names:
        prof = prof_by_name[pname]
        for cname, delta in WITHHELD_OBLIQUE:
            r = _eval_case(rig, inertials, solids, cad, prof, "withheld_oblique", cname, shifted(trial, **delta))
            withheld_rows.append(r)
        for cname, obj, kw in (
            ("held_open", replace(trial, grip=trial.pre), {}),
            ("unpowered", trial, dict(unpowered=True)),
            ("release", trial, dict(release=True)),
            ("slick_mu0.08", trial, dict(mu=CONTACT["slick_friction"])),
            ("half_step", trial, dict(dt=0.0005)),
        ):
            r = _eval_case(rig, inertials, solids, cad, prof, "control", cname, obj, **kw)
            control_rows.append(r)
        for d_mm in DEPTH_BRACKET_MM:
            r = _eval_case(rig, inertials, solids, cad, prof, "diagnostic_depth_bracket", f"depth_{d_mm:+g}mm", shifted(trial, depth=d_mm))
            bracket_rows.append(r)
    t_s3 = round(monotonic() - t_s3, 2)

    _write_csv(args.out / "stage3_withheld_oblique.csv", withheld_rows)
    _write_csv(args.out / "stage3_controls.csv", control_rows)
    _write_csv(args.out / "diagnostic_depth_bracket.csv", bracket_rows)

    # Summarize per evaluated profile
    comp = {}
    for pname in eval_names:
        wsub = [r for r in withheld_rows if r["profile"] == pname]
        csub = {r["case"]: r for r in control_rows if r["profile"] == pname}
        bsub = [r for r in bracket_rows if r["profile"] == pname]
        ctrl_ok = (
            not csub["held_open"]["sim_retained"] and csub["held_open"]["end_lift_mm"] < 5.0
            and not csub["unpowered"]["sim_retained"] and csub["unpowered"]["peak_torque_Nm"] == 0.0
            and not csub["release"]["sim_retained"] and csub["release"]["end_normal_N"] < 0.02 and csub["release"]["end_lift_mm"] < 15.0
            and not csub["slick_mu0.08"]["sim_retained"] and csub["slick_mu0.08"]["end_lift_mm"] < 15.0
            and csub["half_step"]["clean_functional_grasp"]
        )
        clean_depths = [float(r["case"].replace("depth_", "").replace("mm", "")) for r in bsub if r["clean_functional_grasp"]]
        comp[pname] = dict(
            train_total_clean=next(r["train_total_clean"] for r in train_board if r["profile"] == pname),
            train_depth_2mm_clean=next(r["train_depth_2mm_clean"] for r in train_board if r["profile"] == pname),
            withheld_oblique_clean=sum(r["clean_functional_grasp"] for r in wsub),
            withheld_oblique_total=len(wsub),
            clean_soft_pad_count=sum(r["clean_soft_pad_grasp"] for r in wsub + bsub),
            unknown_material_count=sum(1 for r in wsub + bsub if r["unknown_material_share"] > 0.0),
            controls_ok=ctrl_ok,
            half_step_clean=csub["half_step"]["clean_functional_grasp"],
            clean_depth_window_mm=[min(clean_depths), max(clean_depths)] if clean_depths else [],
            clean_depth_points_mm=clean_depths,
        )

    summary = dict(
        schema="slim.simulation.search.depth_study.v0.1",
        variant=data["variant"],
        manifest_sha256_16=sha256(args.manifest.read_bytes()).hexdigest()[:16],
        geometry_id=rig.geometry_id(),
        base_trial_id=rob_doc["selected_candidate_id"],
        timings_s=dict(stage1_path_s=t_s1, stage2_train_s=t_s2, stage3_eval_s=t_s3, total_wall_s=round(monotonic() - t0, 2)),
        selected_by_train=selected_name,
        evaluated_profiles=eval_names,
        path_screen=path_rows,
        train_leaderboard=train_board,
        comparison=comp,
    )
    (args.out / "depth_study_summary.json").write_text(json.dumps(summary, indent=2, allow_nan=False) + "\n")
    print(f"DEPTH101 COMPLETE in {summary['timings_s']['total_wall_s']}s | selected={selected_name}", flush=True)
    for k, v in comp.items():
        print(f"  {k:22s}: train={v['train_total_clean']}/7 (d2={v['train_depth_2mm_clean']}/2) | withheld_obl={v['withheld_oblique_clean']}/{v['withheld_oblique_total']} | depth_win={v['clean_depth_window_mm']} | ctrls={v['controls_ok']}", flush=True)


if __name__ == "__main__":
    main()
