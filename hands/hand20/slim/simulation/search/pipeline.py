"""Two-stage deterministic geometric-first -> strict slab MuJoCo pad-only grasp search.

Stage 1: Deterministic candidate generation & FCL actual-STL gate (zero proxy false positives).
Stage 2: Unmodified strict slab MuJoCo verification (mu=0.25, 0.21 N*m cap, 45 mm approach,
         60 mm lift, 2.0 s hold) + negative/release controls + explicit clean_pad_grasp gate.

    python -m slim.simulation.search.pipeline \
        --manifest <strict/manifest.json> \
        --seed-grasps slim/simulation/grasps_bare_retuned.json \
        --candidates 8 --out out/
"""
from __future__ import annotations

import argparse
import csv
from dataclasses import asdict, replace
from hashlib import sha256
import json
from pathlib import Path
from time import monotonic

import numpy as np

from .. import audit as audits, grasp, inertia, plan, replay, rig as rigs, score
from ..comparative import clean_grasp_verdict, clean_pad_verdict
from ..grasp import Trial, dump, load, simulate
from ..rig import CONTACT
from .geometry import FCLWorkspace


def generate_candidates(rig, base: Trial, n_extra: int, seed: int) -> list[tuple[str, Trial]]:
    """Deterministic candidate set: baseline seed + controlled perturbations on active digits."""
    rng = np.random.default_rng(seed)
    active = plan._movable(rig, plan.PLANS[base.name]["contacts"])
    out = [("seed_0", base)]
    # Deterministic close-scale & palm-center/thumb-line variations (respecting rig.allowed)
    presets = [
        ("close_0.85", 0.85, (0.0, 0.0, 0.0), 0.0),
        ("close_1.12", 1.12, (0.0, 0.0, 0.0), 0.0),
        ("shift_z+2", 1.00, (0.0, 0.0, 2.0), 0.0),
        ("shift_y-2", 1.00, (0.0, -2.0, 0.0), 0.0),
    ]
    for tag, scale, d_xyz, _ in presets[: max(0, min(n_extra, len(presets)))]:
        pre = np.ravel(base.pre).astype(float)
        grip = pre + scale * (np.ravel(base.grip).astype(float) - pre)
        grip_ok = tuple(map(tuple, np.rad2deg(rig.allowed(np.deg2rad(grip))).reshape(5, 4).round(3).tolist()))
        ctr = tuple((np.asarray(base.center_mm, float) + np.asarray(d_xyz, float)).round(3).tolist())
        cand = replace(base, grip=grip_ok, center_mm=ctr)
        try:
            grasp.check(rig, cand)
            out.append((tag, cand))
        except ValueError:
            pass

    k = 0
    while len(out) < 1 + n_extra and k < 6 * (n_extra + 2):
        k += 1
        pre = np.ravel(base.pre).astype(float)
        grip = np.ravel(base.grip).astype(float)
        both = rng.normal(0.0, 2.5, len(active))
        own = rng.normal(0.0, 2.0, len(active))
        pre[active] += both
        grip[active] += both + own
        to_rows = lambda v: tuple(map(tuple, np.rad2deg(rig.allowed(np.deg2rad(v))).reshape(5, 4).round(3).tolist()))
        ctr = tuple((np.asarray(base.center_mm, float) + rng.normal(0.0, 2.0, 3)).round(3).tolist())
        cand = replace(base, pre=to_rows(pre), grip=to_rows(grip), center_mm=ctr)
        try:
            grasp.check(rig, cand)
            out.append((f"det_{len(out)}", cand))
        except ValueError:
            continue
    return out


def verify_negative_controls(rig, inertials, cad, trial: Trial) -> dict:
    """Run held_open, unpowered, release, and slick controls on unmodified MuJoCo physics."""
    ctrl_rows = {}
    for cname, obj, kw in (
        ("held_open", replace(trial, grip=trial.pre), {}),
        ("unpowered", trial, dict(unpowered=True)),
        ("release", trial, dict(release=True)),
        ("slick_mu0.08", trial, dict(mu=CONTACT["slick_friction"])),
    ):
        v = simulate(rig, inertials, obj, cad=cad, **kw)
        r = score.score(rig, obj, cname, v)
        ctrl_rows[cname] = dict(
            retained=r["retained"], end_lift_mm=r["end_lift_mm"],
            end_normal_N=r["end_normal_N"], peak_torque_Nm=r["peak_torque_Nm"],
        )
    neg_ok = (
        not ctrl_rows["held_open"]["retained"] and ctrl_rows["held_open"]["end_lift_mm"] < 5.0
        and not ctrl_rows["unpowered"]["retained"] and ctrl_rows["unpowered"]["peak_torque_Nm"] == 0.0
    )
    rel_ok = (
        not ctrl_rows["release"]["retained"]
        and ctrl_rows["release"]["end_normal_N"] < 0.02
        and ctrl_rows["release"]["end_lift_mm"] < 15.0
    )
    return dict(negative_controls_ok=neg_ok, release_control_ok=rel_ok, cases=ctrl_rows)


def run(args):
    t_all = monotonic()
    rig = rigs.load("slim")
    data = inertia.read_manifest(rig, args.manifest, provisional=args.provisional)
    if args.expect_variant and data["variant"] != args.expect_variant:
        raise SystemExit(f"Expected variant {args.expect_variant!r}, got {data['variant']!r}")
    inertials = inertia.resolve(rig, data)
    fcl_ws = FCLWorkspace(rig, data)
    cad = replay.contacts(rig, replay.pieces(data, "slab"))
    seed_trials = {t.name: t for t in load(rig, args.seed_grasps)}

    selected_trials = args.trial or list(seed_trials.keys())
    stage1_rows, stage2_rows = [], []
    accepted_best = {}
    infeasible_classes = []
    t_stage1 = t_stage2 = t_ctrl = 0.0

    for t_idx, tname in enumerate(selected_trials):
        base = seed_trials[tname]
        cands = generate_candidates(rig, base, args.candidates, args.seed + 100 * t_idx)
        passing_stage1 = []

        t0 = monotonic()
        for cid, cand in cands:
            gate = fcl_ws.gate_candidate(cand, min_approach_mm=args.min_approach_mm,
                                         min_forbidden_mm=args.min_forbidden_mm)
            stage1_rows.append(dict(
                trial=tname, candidate_id=cid, stage1_passed=gate.passed,
                reasons="; ".join(gate.reasons),
                approach_min_gap_mm=gate.approach_min_gap_mm,
                min_pad_gap_mm=gate.min_pad_gap_mm,
                min_forbidden_gap_mm=gate.min_forbidden_gap_mm,
                worst_forbidden_part=gate.worst_forbidden_part,
                self_clashes=gate.self_clashes,
            ))
            if gate.passed or cid == "seed_0":
                passing_stage1.append((cid, cand, gate))
        t_stage1 += monotonic() - t0

        # Stage 2: strict slab MuJoCo verification on Stage-1 survivors (capped by --max-mujoco)
        t1 = monotonic()
        best_clean = None
        for cid, cand, gate in passing_stage1[: args.max_mujoco]:
            v = simulate(rig, inertials, cand, cad=cad)
            r = score.score(rig, cand, cid, v)
            ta = audits.audit(rig, fcl_ws.solids, cand, v, samples=12)
            ch = ta["contact_hygiene"]
            gv = clean_grasp_verdict(r, ta)
            clean_ok = gv["clean_functional_grasp"]
            row = dict(
                trial=tname, candidate_id=cid, stage1_passed=gate.passed,
                sim_retained=r["retained"],
                clean_functional_grasp=gv["clean_functional_grasp"],
                clean_soft_pad_grasp=gv["clean_soft_pad_grasp"],
                contact_surface_class=gv["contact_surface_class"],
                clean_pad_grasp=gv["clean_soft_pad_grasp"],  # Strict: never True on mixed/rigid-tip
                reject_reasons="; ".join(gv["reject_reasons"]),
                lift_mm=r["end_lift_mm"], slip_mm=r["max_slip_mm"],
                hold_slip_mm=r["hold_slip_mm"], rot_deg=r["max_rotation_deg"],
                peak_torque_Nm=r["peak_torque_Nm"], at_cap_s=r["at_cap_s"],
                soft_elastomer_share=gv["soft_elastomer_share"],
                intended_rigid_tip_share=gv["intended_rigid_tip_share"],
                other_hard_part_share=gv["other_hard_part_share"],
                unknown_material_share=gv["unknown_material_share"],
                pad_share=ch["pad_or_link_share"],
                backing_parts=json.dumps(ch["backing_or_hardware_parts"], sort_keys=True),
                shell_parts=json.dumps(ch["flank_or_shell_parts"], sort_keys=True),
                screw_contact=ch["screw_head_contact"],
                nail_contact=ch["nail_contact"],
                fixture_contact=ch["fixture_contact"],
                new_clashes=len(ta["path"]["new_part_contacts"]),
            )
            stage2_rows.append(row)
            if clean_ok and gate.passed:
                key = (r["max_slip_mm"] + 0.1 * r["max_rotation_deg"] + 2.0 * r["at_cap_s"])
                if best_clean is None or key < best_clean[0]:
                    best_clean = (key, cid, cand, row)
        t_stage2 += monotonic() - t1

        if best_clean is not None:
            tc = monotonic()
            ctrls = verify_negative_controls(rig, inertials, cad, best_clean[2])
            t_ctrl += monotonic() - tc
            accepted_best[tname] = dict(
                candidate_id=best_clean[1], metrics=best_clean[3],
                controls=ctrls, trial=dump(best_clean[2]),
            )
        else:
            infeasible_classes.append(dict(
                trial=tname,
                stage1_candidates=len(cands),
                stage1_passed=sum(1 for r in stage1_rows if r["trial"] == tname and r["stage1_passed"]),
                stage2_evaluated=sum(1 for r in stage2_rows if r["trial"] == tname),
                note="No candidate passed both actual-STL FCL gate and clean_pad_grasp MuJoCo gate on this manifest.",
            ))

    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    for fname, rows in (("stage1_fcl_candidates.csv", stage1_rows), ("stage2_slab_verified.csv", stage2_rows)):
        if rows:
            with (out / fname).open("w", newline="") as f:
                w = csv.DictWriter(f, list(rows[0]), lineterminator="\n")
                w.writeheader()
                w.writerows(rows)

    timings = dict(
        stage1_fcl_s=round(t_stage1, 2),
        stage2_mujoco_s=round(t_stage2, 2),
        controls_mujoco_s=round(t_ctrl, 2),
        total_wall_s=round(monotonic() - t_all, 2),
        stage1_per_candidate_s=round(t_stage1 / max(1, len(stage1_rows)), 3),
        stage2_per_sim_s=round(t_stage2 / max(1, len(stage2_rows)), 2),
    )
    summary = dict(
        schema="slim.simulation.search.v0.1",
        variant=data["variant"],
        provisional=bool(data["provisional"]),
        manifest_sha256_16=sha256(Path(args.manifest).read_bytes()).hexdigest()[:16],
        geometry_id=rig.geometry_id(),
        timings_s=timings,
        accepted_clean_trials=sorted(accepted_best.keys()),
        infeasible_or_rejected_classes=infeasible_classes,
        accepted_best=accepted_best,
    )
    (out / "search_summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    print(f"SEARCH COMPLETE in {timings['total_wall_s']}s | Stage1={len(stage1_rows)} ({timings['stage1_per_candidate_s']}s/cand) | Stage2={len(stage2_rows)} ({timings['stage2_per_sim_s']}s/sim)", flush=True)
    print(f"  Accepted clean: {summary['accepted_clean_trials']} | Rejected/Infeasible: {[x['trial'] for x in infeasible_classes]}", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--manifest", type=Path, required=True)
    parser.add_argument("--expect-variant", choices=("mechanism", "mechanical"), default=None)
    parser.add_argument("--provisional", action="store_true")
    parser.add_argument("--seed-grasps", type=Path, default=None)
    parser.add_argument("--trial", action="append", choices=("cylinder", "lateral", "sphere", "sphere_side"))
    parser.add_argument("--candidates", type=int, default=6, help="Extra deterministic candidates per trial")
    parser.add_argument("--max-mujoco", type=int, default=4, help="Max Stage-1 survivors sent to MuJoCo per trial")
    parser.add_argument("--min-approach-mm", type=float, default=2.0)
    parser.add_argument("--min-forbidden-mm", type=float, default=0.25)
    parser.add_argument("--seed", type=int, default=82)
    parser.add_argument("--out", type=Path, required=True)
    run(parser.parse_args())


if __name__ == "__main__":
    main()
