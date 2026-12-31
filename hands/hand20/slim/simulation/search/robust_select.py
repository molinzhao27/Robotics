"""Material-honest robust placement selection & independent held-out audit for bare mechanism sphere.

Strict train/held-out separation:
  - Stage 1: Actual-STL FCL gate (canonical FCLWorkspace + 55-part reference wire/loom clearance).
  - Stage 2 (Selection ONLY): Nominal + 6 axial +/-2 mm training offsets (mu=0.25, unmodified
    timing/physics/object). Held-out +/-3 mm & diagonal cases are NEVER evaluated during selection.
  - Stage 3 (Independent Held-Out Audit): Evaluates frozen baseline_seed0, frozen shift_z+2, and
    the training-selected physical feedback-free candidate on all 8 HELD_OUT (+/-3 mm + diagonals),
    both 0.21 N*m nominal and 0.105 N*m (50%) torque caps, friction/payload/shake/half-step
    sensitivity, and all 4 safety controls.

    python -m slim.simulation.search.robust_select \
        --manifest <mechanism/manifest.json> \
        --seed-grasps slim/simulation/grasps_bare_retuned.json \
        --shift-json <search_summary.json> \
        --out <out_dir>
"""
from __future__ import annotations

import argparse
import csv
from dataclasses import replace
from hashlib import sha256
import json
from pathlib import Path
from time import monotonic

import numpy as np

from .. import audit as audits, grasp, inertia, replay, rig as rigs, score
from ..comparative import clean_grasp_verdict
from ..grasp import Trial, dump, load, shifted
from ..plate_retune import HELD_OUT
from ..rig import CONTACT, SERVO
from .geometry import FCLWorkspace
from .robustness import check_local_reachability_and_looms, simulate_with_torque_scale

TRAIN_2MM = (
    ("up_-2mm", dict(up=-2.0)),
    ("up_+2mm", dict(up=2.0)),
    ("along_-2mm", dict(along=-2.0)),
    ("along_+2mm", dict(along=2.0)),
    ("depth_-2mm", dict(depth=-2.0)),
    ("depth_+2mm", dict(depth=2.0)),
)


def _trial_from_dict(d: dict) -> Trial:
    def _tup(v):
        return tuple(_tup(x) for x in v) if isinstance(v, list) else v
    return Trial(**{k: _tup(v) for k, v in d.items()})


def generate_physical_candidates(rig, base: Trial) -> list[tuple[str, Trial]]:
    """Deterministic, feedback-free pocket-centering + modest close-scale grid (no held-out info)."""
    cands: list[tuple[str, Trial]] = []
    pre_arr = np.ravel(base.pre).astype(float)
    grip_arr = np.ravel(base.grip).astype(float)
    base_ctr = np.asarray(base.center_mm, dtype=float)

    # Palm-frame offsets: -X = world up, +Y = along, +Z = -depth.
    # Modest close scales stay strictly within rig.allowed and unmodified timing.
    grid = [
        # (tag, dx_mm, dy_mm, dz_mm, close_scale)
        ("c_x-2_y-1.5_z+2_s1.00", -2.0, -1.5, 2.0, 1.00),
        ("c_x-2_y-2.5_z+2_s1.00", -2.0, -2.5, 2.0, 1.00),
        ("c_x-3_y-2.0_z+2_s1.00", -3.0, -2.0, 2.0, 1.00),
        ("c_x-2_y-1.5_z+3_s1.00", -2.0, -1.5, 3.0, 1.00),
        ("c_x-2_y-2.5_z+3_s1.00", -2.0, -2.5, 3.0, 1.00),
        ("c_x-3_y-2.0_z+3_s1.00", -3.0, -2.0, 3.0, 1.00),
        ("c_x-1_y-2.0_z+3_s1.00", -1.0, -2.0, 3.0, 1.00),
        ("c_x-2_y-1.5_z+3.5_s1.00", -2.0, -1.5, 3.5, 1.00),
        ("c_x-3_y-2.5_z+3.5_s1.00", -3.0, -2.5, 3.5, 1.00),
        ("c_x-2_y-2.0_z+2.5_s1.08", -2.0, -2.0, 2.5, 1.08),
        ("c_x-2_y-2.0_z+3.0_s1.08", -2.0, -2.0, 3.0, 1.08),
        ("c_x-3_y-2.0_z+3.0_s1.08", -3.0, -2.0, 3.0, 1.08),
        ("c_x-2_y-2.5_z+3.0_s1.08", -2.0, -2.5, 3.0, 1.08),
        ("c_x-3_y-2.5_z+3.0_s1.08", -3.0, -2.5, 3.0, 1.08),
        ("c_x-2_y-1.5_z+3.5_s1.08", -2.0, -1.5, 3.5, 1.08),
        ("c_x-2_y-2.0_z+3.5_s1.08", -2.0, -2.0, 3.5, 1.08),
        ("c_x-2_y-2.0_z+2.5_s1.15", -2.0, -2.0, 2.5, 1.15),
        ("c_x-2_y-2.0_z+3.0_s1.15", -2.0, -2.0, 3.0, 1.15),
        ("c_x-3_y-2.0_z+3.0_s1.15", -3.0, -2.0, 3.0, 1.15),
        ("c_x-2_y-2.5_z+3.0_s1.15", -2.0, -2.5, 3.0, 1.15),
        ("c_x-3_y-2.5_z+3.0_s1.15", -3.0, -2.5, 3.0, 1.15),
        ("c_x-2_y-2.0_z+3.5_s1.15", -2.0, -2.0, 3.5, 1.15),
        ("c_x-1_y-1.5_z+2.5_s1.12", -1.0, -1.5, 2.5, 1.12),
        ("c_x-2.5_y-2.0_z+2.5_s1.12", -2.5, -2.0, 2.5, 1.12),
    ]
    for tag, dx, dy, dz, scale in grid:
        grip = pre_arr + scale * (grip_arr - pre_arr)
        grip_ok = tuple(map(tuple, np.rad2deg(rig.allowed(np.deg2rad(grip))).reshape(5, 4).round(3).tolist()))
        ctr = tuple((base_ctr + np.array([dx, dy, dz], dtype=float)).round(3).tolist())
        cand = replace(base, grip=grip_ok, center_mm=ctr)
        try:
            grasp.check(rig, cand)
            cands.append((tag, cand))
        except ValueError:
            continue
    return cands


def _eval_one(rig, inertials, solids, cad, candidate: str, group: str, case_name: str,
              trial: Trial, *, torque_scale: float = 1.0, samples: int = 12, **sim_kw) -> dict:
    v = simulate_with_torque_scale(rig, inertials, trial, cad, torque_scale=torque_scale, **sim_kw)
    sc = score.score(rig, trial, case_name, v)
    ta = audits.audit(rig, solids, trial, v, samples=samples)
    gv = clean_grasp_verdict(sc, ta)
    ch = ta["contact_hygiene"]
    return dict(
        candidate=candidate,
        group=group,
        case=case_name,
        torque_cap_Nm=round(SERVO["torque_cap_Nm"] * torque_scale, 4),
        mass_g=trial.mass_g,
        sim_retained=bool(sc["retained"]),
        clean_functional_grasp=bool(gv["clean_functional_grasp"]),
        clean_soft_pad_grasp=bool(gv["clean_soft_pad_grasp"]),
        contact_surface_class=gv["contact_surface_class"],
        reject_reasons="; ".join(gv["reject_reasons"]),
        end_lift_mm=sc["end_lift_mm"],
        min_hold_clearance_mm=sc["min_hold_clearance_mm"],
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
        max_point_to_surface_mm=ta["contact"]["max_point_to_surface_mm"],
        new_clashes=len(ta["path"]["new_part_contacts"]),
        backing_parts=json.dumps(ch["backing_or_hardware_parts"], sort_keys=True),
        shell_parts=json.dumps(ch["flank_or_shell_parts"], sort_keys=True),
        screw_contact=bool(ch["screw_head_contact"]),
        part_materials=json.dumps(ch["part_materials"], sort_keys=True),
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
    p.add_argument("--manifest", type=Path, required=True)
    p.add_argument("--seed-grasps", type=Path, required=True)
    p.add_argument("--shift-json", type=Path, required=True, help="search_summary.json containing frozen shift_z+2")
    p.add_argument("--max-train-eval", type=int, default=12, help="Max FCL+nominal survivors evaluated on +/-2mm train set")
    p.add_argument("--out", type=Path, required=True)
    args = p.parse_args()

    t0 = monotonic()
    rig = rigs.load("slim")
    data = inertia.read_manifest(rig, args.manifest, provisional=False)
    if data["variant"] != "mechanism":
        raise SystemExit(f"Expected bare mechanism manifest, got {data['variant']!r}")
    inertials = inertia.resolve(rig, data)
    fcl_ws = FCLWorkspace(rig, data)
    solids = fcl_ws.solids
    cad = replay.contacts(rig, replay.pieces(data, "slab"))

    base_trial = {t.name: t for t in load(rig, args.seed_grasps)}["sphere"]
    shift_raw = json.loads(args.shift_json.read_text())["accepted_best"]["sphere"]["trial"]
    shift_trial = _trial_from_dict(shift_raw)
    grasp.check(rig, shift_trial)

    # Verify canonical FCL geometry filter classifies hybrid surfaces vs metal/unknown properly
    filter_check = dict(
        thumb_ip_pad=fcl_ws.classes.get("thumb_ip_pad"),
        index_dip_tip=fcl_ws.classes.get("index_dip_tip"),
        middle_dip_tip=fcl_ws.classes.get("middle_dip_tip"),
        thumb_ip_blade=fcl_ws.classes.get("thumb_ip_blade"),
        drive_index_dip_stator=fcl_ws.classes.get("drive_index_dip_stator"),
        index_dip_tip_screw_1=fcl_ws.classes.get("index_dip_tip_screw_1"),
        pad_count=len(fcl_ws.pad_idx),
        forbidden_count=len(fcl_ws.forbid_idx),
    )

    args.out.mkdir(parents=True, exist_ok=True)

    # Stage 1: FCL + Loom gate on physical candidate grid
    t_s1 = monotonic()
    phys_cands = generate_physical_candidates(rig, base_trial)
    fcl_rows, fcl_survivors = [], []
    for cid, cand in phys_cands:
        gate = fcl_ws.gate_candidate(cand, min_approach_mm=2.0, min_forbidden_mm=0.25)
        loom_ok = False
        min_loom_mm = -999.0
        loom_clashes = 0
        if gate.passed:
            lrows = check_local_reachability_and_looms(rig, data, solids, cand)
            min_loom_mm = min(r["min_object_to_loom_mm"] for r in lrows)
            loom_clashes = max(r["new_loom_solid_clashes"] for r in lrows)
            loom_ok = (min_loom_mm >= 0.5 and loom_clashes == 0)
        passed_all = bool(gate.passed and loom_ok)
        fcl_rows.append(dict(
            candidate=cid, fcl_passed=gate.passed, loom_ok=loom_ok, passed=passed_all,
            reasons="; ".join(gate.reasons), approach_min_gap_mm=gate.approach_min_gap_mm,
            min_forbidden_gap_mm=gate.min_forbidden_gap_mm, worst_forbidden_part=gate.worst_forbidden_part,
            min_loom_mm=round(min_loom_mm, 3), loom_clashes=loom_clashes,
        ))
        if passed_all:
            fcl_survivors.append((cid, cand))
    t_s1 = round(monotonic() - t_s1, 2)
    _write_csv(args.out / "stage1_fcl_candidates.csv", fcl_rows)
    print(f"Stage 1 FCL+Loom: {len(fcl_survivors)}/{len(phys_cands)} survived in {t_s1}s", flush=True)

    # Stage 2: Selection STRICTLY on training set (nominal + 6 +/-2mm axial offsets, 0.21 N*m cap)
    # Held-out +/-3mm & diagonals are NEVER touched here.
    t_s2 = monotonic()
    train_summary_rows = []
    nom_survivors = []
    for cid, cand in fcl_survivors:
        nom = _eval_one(rig, inertials, solids, cad, cid, "train_nominal", "baseline", cand, torque_scale=1.0)
        if nom["clean_functional_grasp"]:
            nom_survivors.append((cid, cand, nom))
        else:
            train_summary_rows.append(dict(
                candidate=cid, train_nominal_clean=False, train_2mm_clean=0, train_total_clean=0,
                nom_slip_mm=nom["max_slip_mm"], nom_rot_deg=nom["max_rotation_deg"],
                nom_peak_torque_Nm=nom["peak_torque_Nm"], nom_class=nom["contact_surface_class"],
            ))

    # Rank nominal survivors by nominal slip+rot and evaluate up to --max-train-eval on 6 +/-2mm offsets
    nom_survivors.sort(key=lambda x: (x[2]["max_slip_mm"] + 0.1 * x[2]["max_rotation_deg"] + 2.0 * x[2]["at_cap_s"]))
    best_cand = None
    best_key = None
    for cid, cand, nom in nom_survivors[: args.max_train_eval]:
        t_rows = [nom]
        for cname, delta in TRAIN_2MM:
            t_rows.append(_eval_one(rig, inertials, solids, cad, cid, "train_2mm", cname, shifted(cand, **delta), torque_scale=1.0))
        n_2mm = sum(r["clean_functional_grasp"] for r in t_rows[1:])
        n_tot = int(nom["clean_functional_grasp"]) + n_2mm
        clean_slips = [r["max_slip_mm"] for r in t_rows if r["clean_functional_grasp"]]
        mean_slip = float(np.mean(clean_slips)) if clean_slips else 999.0
        max_rot = max((r["max_rotation_deg"] for r in t_rows if r["clean_functional_grasp"]), default=999.0)
        train_summary_rows.append(dict(
            candidate=cid, train_nominal_clean=True, train_2mm_clean=n_2mm, train_total_clean=n_tot,
            nom_slip_mm=nom["max_slip_mm"], nom_rot_deg=nom["max_rotation_deg"],
            nom_peak_torque_Nm=nom["peak_torque_Nm"], nom_class=nom["contact_surface_class"],
            train_mean_slip_mm=round(mean_slip, 3), train_max_rot_deg=round(max_rot, 3),
        ))
        key = (n_tot, -mean_slip, -max_rot, -nom["peak_torque_Nm"])
        print(f"  [TRAIN] {cid:28s} total={n_tot}/7 (2mm={n_2mm}/6) slip={mean_slip:.2f}mm tau={nom['peak_torque_Nm']:.4f}Nm", flush=True)
        if best_key is None or key > best_key:
            best_key = key
            best_cand = (cid, cand)
    t_s2 = round(monotonic() - t_s2, 2)
    train_summary_rows.sort(key=lambda r: (r["train_total_clean"], -r.get("train_mean_slip_mm", 999.0)), reverse=True)
    _write_csv(args.out / "stage2_train_selection.csv", train_summary_rows)
    print(f"Stage 2 Train Selection done in {t_s2}s | selected={best_cand[0] if best_cand else None}", flush=True)

    # Stage 3: Independent Held-Out & Dual-Cap (0.21 N*m and 0.105 N*m) Comparative Evaluation
    t_s3 = monotonic()
    eval_targets: list[tuple[str, Trial]] = [
        ("baseline_seed0", base_trial),
        ("frozen_shift_z+2", shift_trial),
    ]
    if best_cand is not None:
        eval_targets.append((f"selected_{best_cand[0]}", best_cand[1]))

    eval_rows = []
    loom_summary = {}
    for label, tr in eval_targets:
        lrows = check_local_reachability_and_looms(rig, data, solids, tr)
        loom_summary[label] = dict(
            min_loom_mm=round(min(r["min_object_to_loom_mm"] for r in lrows), 3),
            max_loom_clashes=max(r["new_loom_solid_clashes"] for r in lrows),
            nearest_loom_at_grip=lrows[-1]["nearest_loom_part"],
            min_joint_margin_deg=min(r["min_joint_limit_margin_deg"] for r in lrows),
        )
        for cap_label, t_scale in (("cap_0.21Nm", 1.0), ("cap_0.105Nm", 0.5)):
            # Nominal
            eval_rows.append(_eval_one(rig, inertials, solids, cad, label, f"nominal_{cap_label}", "baseline", tr, torque_scale=t_scale))
            # +/-2mm
            for cname, delta in TRAIN_2MM:
                eval_rows.append(_eval_one(rig, inertials, solids, cad, label, f"offset2mm_{cap_label}", cname, shifted(tr, **delta), torque_scale=t_scale))
            # Independent HELD_OUT (+/-3mm + diagonals)
            for cname, delta in HELD_OUT:
                eval_rows.append(_eval_one(rig, inertials, solids, cad, label, f"heldout3mm_{cap_label}", cname, shifted(tr, **delta), torque_scale=t_scale))
            # Safety controls
            for cname, obj, kw in (
                ("held_open", replace(tr, grip=tr.pre), {}),
                ("unpowered", tr, dict(unpowered=True)),
                ("release", tr, dict(release=True)),
                ("slick_mu0.08", tr, dict(mu=CONTACT["slick_friction"])),
            ):
                eval_rows.append(_eval_one(rig, inertials, solids, cad, label, f"control_{cap_label}", cname, obj, torque_scale=t_scale, **kw))

        # Additional sensitivity on the selected candidate (friction, payload, shake, half-step at 0.105 N*m cap)
        if label.startswith("selected_"):
            for grp, cname, obj, kw, ts in (
                ("sensitivity_cap0.105", "mu_0.15", tr, dict(mu=0.15), 0.5),
                ("sensitivity_cap0.105", "mu_0.20", tr, dict(mu=0.20), 0.5),
                ("sensitivity_cap0.105", "mu_0.35", tr, dict(mu=0.35), 0.5),
                ("sensitivity_cap0.105", "soft_pads_mu0.55", tr, dict(soft_mu=CONTACT["elastomer_friction"]), 0.5),
                ("sensitivity_cap0.105", "mass_1.5x", replace(tr, mass_g=round(1.5 * tr.mass_g, 2)), {}, 0.5),
                ("sensitivity_cap0.105", "mass_2.0x", replace(tr, mass_g=round(2.0 * tr.mass_g, 2)), {}, 0.5),
                ("sensitivity_cap0.105", "shake_2mps2", tr, dict(shake=2.0), 0.5),
                ("sensitivity_cap0.105", "half_step", tr, dict(dt=0.0005), 0.5),
            ):
                eval_rows.append(_eval_one(rig, inertials, solids, cad, label, grp, cname, obj, torque_scale=ts, **kw))
    t_s3 = round(monotonic() - t_s3, 2)
    _write_csv(args.out / "comparative_heldout_matrix.csv", eval_rows)

    # Aggregate scorecard per candidate & torque cap
    scorecard = {}
    for label, _ in eval_targets:
        sub_all = [r for r in eval_rows if r["candidate"] == label]
        scorecard[label] = {}
        for cap_label in ("cap_0.21Nm", "cap_0.105Nm"):
            nom = [r for r in sub_all if r["group"] == f"nominal_{cap_label}"]
            o2 = [r for r in sub_all if r["group"] == f"offset2mm_{cap_label}"]
            h3 = [r for r in sub_all if r["group"] == f"heldout3mm_{cap_label}"]
            ctrl = {r["case"]: r for r in sub_all if r["group"] == f"control_{cap_label}"}
            ctrl_ok = (
                not ctrl["held_open"]["sim_retained"] and ctrl["held_open"]["end_lift_mm"] < 5.0
                and not ctrl["unpowered"]["sim_retained"] and ctrl["unpowered"]["peak_torque_Nm"] == 0.0
                and not ctrl["release"]["sim_retained"] and ctrl["release"]["end_normal_N"] < 0.02 and ctrl["release"]["end_lift_mm"] < 15.0
                and not ctrl["slick_mu0.08"]["sim_retained"] and ctrl["slick_mu0.08"]["end_lift_mm"] < 15.0
            )
            scorecard[label][cap_label] = dict(
                nominal_clean=sum(r["clean_functional_grasp"] for r in nom),
                offset2mm_clean=sum(r["clean_functional_grasp"] for r in o2),
                heldout3mm_clean=sum(r["clean_functional_grasp"] for r in h3),
                spatial_total_clean=sum(r["clean_functional_grasp"] for r in nom + o2 + h3),
                clean_soft_pad_count=sum(r["clean_soft_pad_grasp"] for r in nom + o2 + h3),
                unknown_material_count=sum(1 for r in nom + o2 + h3 if r["unknown_material_share"] > 0.0),
                nominal_class=nom[0]["contact_surface_class"],
                nominal_soft_share=nom[0]["soft_elastomer_share"],
                nominal_rigid_tip_share=nom[0]["intended_rigid_tip_share"],
                nominal_peak_torque_Nm=nom[0]["peak_torque_Nm"],
                controls_ok=ctrl_ok,
            )

    summary = dict(
        schema="slim.simulation.search.robust_select.v0.1",
        variant=data["variant"],
        manifest_sha256_16=sha256(args.manifest.read_bytes()).hexdigest()[:16],
        geometry_id=rig.geometry_id(),
        timings_s=dict(stage1_fcl_s=t_s1, stage2_train_s=t_s2, stage3_heldout_s=t_s3, total_wall_s=round(monotonic() - t0, 2)),
        canonical_filter_check=filter_check,
        selected_candidate_id=best_cand[0] if best_cand else None,
        selected_trial=dump(best_cand[1]) if best_cand else None,
        loom_reachability=loom_summary,
        scorecard=scorecard,
    )
    (args.out / "robust_select_summary.json").write_text(json.dumps(summary, indent=2, allow_nan=False) + "\n")
    print(f"ROBUST93 COMPLETE in {summary['timings_s']['total_wall_s']}s", flush=True)
    for k, v in scorecard.items():
        print(f"  {k}: 0.21Nm={v['cap_0.21Nm']['spatial_total_clean']}/15 (h3={v['cap_0.21Nm']['heldout3mm_clean']}/8) | 0.105Nm={v['cap_0.105Nm']['spatial_total_clean']}/15 (h3={v['cap_0.105Nm']['heldout3mm_clean']}/8)", flush=True)


if __name__ == "__main__":
    main()
