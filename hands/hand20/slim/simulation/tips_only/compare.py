"""Compact 412 (bare) vs 422 (tips-only) vs 443 (Option C Plate; or archived 446 pre-C) MuJoCo slab comparison CLI.

Strictly distinguishes:
  - clean_full_soft: 100% approved soft elastomer pad contact, zero snag/hood/nail/metal/clash
  - clean_hybrid:    soft elastomer + intended rigid PETG tip ONLY, zero snag/hood/nail/metal/clash
  - snag:            ANY contact on clearance hood (plate_thumb_ip_shell), nail (*_nail),
                     hard Plate panel/clamp/back/shield, bare metal, screw, fixture, unknown
                     material, or cross-link/loom clash (ZERO tolerance; never relaxed)
  - dropped:         failed physical retention criteria (lift/slip/rot/opposed/torque cap)

    python -m slim.simulation.tips_only.compare \
        --bare-manifest <mechanism/manifest.json> \
        --plate-manifest <mechanical/manifest.json> \
        --grasps slim/simulation/grasps_plate.json \
        --trials sphere lateral \
        --mode smoke \
        --out <out_dir> --scratch <scratch_dir>
"""
from __future__ import annotations

import argparse
import csv
from dataclasses import replace
import json
from pathlib import Path
from time import monotonic

from .. import audit as audits, grasp, inertia, replay, rig as rigs, score
from ..grasp import Trial, load, shifted, simulate
from ..rig import CONTACT
from ..search.robustness import check_local_reachability_and_looms
from .derive import CLEARANCE_HOOD_PARTS, derive_tips422_manifest

SMOKE_SHIFTS = (
    ("up_+2mm", dict(up=2.0)),
    ("depth_-2mm", dict(depth=-2.0)),
)
FULL_SHIFTS = (
    ("up_-2mm", dict(up=-2.0)),
    ("up_+2mm", dict(up=2.0)),
    ("along_-2mm", dict(along=-2.0)),
    ("along_+2mm", dict(along=2.0)),
    ("depth_-2mm", dict(depth=-2.0)),
    ("depth_+2mm", dict(depth=2.0)),
)


def classify_tips_only_verdict(outcome: dict, ta: dict) -> dict:
    """Strict 3-way verdict: clean_full_soft | clean_hybrid | snag | dropped (zero hood/nail tolerance)."""
    ch = ta["contact_hygiene"]
    snag_reasons = []

    if ch["screw_head_contact"]:
        snag_reasons.append("screw_head_contact")
    if ch["fixture_contact"]:
        snag_reasons.append("fixture_contact")
    if ch["nail_contact"]:
        parts = ",".join(f"{k}:{v:.2f}" for k, v in sorted(ch["nail_parts"].items()))
        snag_reasons.append(f"nail_contact({parts})")
    if ch["backing_or_hardware_contact"]:
        parts = ",".join(f"{k}:{v:.2f}" for k, v in sorted(ch["backing_or_hardware_parts"].items()))
        snag_reasons.append(f"backing_or_hardware({parts})")
    # ZERO tolerance on clearance hood (plate_thumb_ip_shell) AND any hard shell/clamp/palm/shield!
    shell_parts = ch.get("flank_or_shell_parts", {})
    if shell_parts:
        hood_hits = {k: v for k, v in shell_parts.items() if k in CLEARANCE_HOOD_PARTS}
        other_shell = {k: v for k, v in shell_parts.items() if k not in CLEARANCE_HOOD_PARTS}
        if hood_hits:
            parts = ",".join(f"{k}:{v:.2f}" for k, v in sorted(hood_hits.items()))
            snag_reasons.append(f"clearance_hood({parts})")
        if other_shell:
            parts = ",".join(f"{k}:{v:.2f}" for k, v in sorted(other_shell.items()))
            snag_reasons.append(f"shell_or_panel({parts})")
    if ch.get("other_hard_part_contact"):
        parts = ",".join(f"{k}:{v:.2f}" for k, v in sorted(ch.get("other_hard_parts", {}).items()))
        snag_reasons.append(f"bare_metal_or_hard({parts})")
    if ch.get("unknown_material_contact"):
        parts = ",".join(f"{k}:{v:.2f}" for k, v in sorted(ch.get("unknown_material_parts", {}).items()))
        snag_reasons.append(f"unknown_material({parts})")
    if ta["path"]["new_part_contacts"]:
        snag_reasons.append(f"hard_interference({len(ta['path']['new_part_contacts'])})")
    if float(outcome.get("self_overlap_mm", 0.0)) > 0.0:
        snag_reasons.append(f"self_overlap({outcome['self_overlap_mm']}mm)")

    retained = bool(outcome.get("retained"))
    soft_share = float(ch.get("soft_elastomer_share", 0.0))
    rigid_tip_share = float(ch.get("intended_rigid_tip_share", 0.0))
    other_hard_share = float(ch.get("other_hard_part_share", 0.0))
    unknown_share = float(ch.get("unknown_material_share", 0.0))

    if snag_reasons:
        verdict = "snag"
        reasons = ([f"sim_failed:{outcome.get('failed', '')}"] if not retained else []) + snag_reasons
    elif not retained:
        verdict = "dropped"
        reasons = [f"sim_failed:{outcome.get('failed', '')}"]
    elif ch.get("pure_soft_elastomer", False) and soft_share >= 1.0 - 1e-4:
        verdict = "clean_full_soft"
        reasons = []
    elif soft_share > 0.0 and rigid_tip_share > 0.0:
        verdict = "clean_hybrid"
        reasons = []
    elif rigid_tip_share > 0.0:
        verdict = "clean_rigid_tip_only"
        reasons = []
    else:
        verdict = "snag"
        reasons = ["no_valid_contact"]

    return dict(
        verdict=verdict,
        clean_full_soft=(verdict == "clean_full_soft"),
        clean_hybrid=(verdict == "clean_hybrid"),
        is_snag=(verdict == "snag"),
        reasons=reasons,
        soft_elastomer_share=round(soft_share, 4),
        intended_rigid_tip_share=round(rigid_tip_share, 4),
        other_hard_part_share=round(other_hard_share, 4),
        unknown_material_share=round(unknown_share, 4),
        contact_parts=sorted(ta["contact"]["parts"].keys()),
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
    p.add_argument("--bare-manifest", type=Path, required=True)
    p.add_argument("--plate-manifest", type=Path, required=True)
    p.add_argument("--grasps", type=Path, required=True, help="Grasps JSON (e.g. slim/simulation/grasps_plate.json)")
    p.add_argument("--trials", nargs="+", default=["sphere", "lateral"])
    p.add_argument("--mode", choices=("smoke", "full"), default="smoke")
    p.add_argument("--allow-stl-drift", action="store_true", help="Disable strict_stl_hash check on shared parts")
    p.add_argument("--allow-archived-pre-c", action="store_true", help="Explicitly opt in to archived pre-C 446-part Plate reproduction")
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--scratch", type=Path, required=True)
    args = p.parse_args()

    t0 = monotonic()
    rig = rigs.load("slim")
    args.out.mkdir(parents=True, exist_ok=True)
    args.scratch.mkdir(parents=True, exist_ok=True)

    # 1. Derive exact 422-part tips-only manifest
    tips422_manifest, derive_report = derive_tips422_manifest(
        args.bare_manifest, args.plate_manifest, args.scratch / "tips422",
        rig=rig,
        strict_stl_hash=not args.allow_stl_drift,
        allow_archived_pre_c=args.allow_archived_pre_c,
    )
    excluded_panels = set(derive_report["excluded_plate_panels"])
    plate_cfg = f"plate_{derive_report['plate_parts']}"

    # 2. Load trials (geometry-locked via grasp.load)
    all_trials = {t.name: t for t in load(rig, args.grasps)}
    selected_trials = [all_trials[name] for name in args.trials]
    shifts = SMOKE_SHIFTS if args.mode == "smoke" else FULL_SHIFTS

    # 3. Evaluate 412 (bare), 422 (tips-only), and Plate (443 Option C or archived 446) on identical cases
    configs = [
        ("bare_412", args.bare_manifest),
        ("tips_422", tips422_manifest),
        (plate_cfg, args.plate_manifest),
    ]
    rows, mass_inertia, loom_rows, control_status = [], {}, [], {}
    for cfg_name, mpath in configs:
        data = inertia.read_manifest(rig, mpath, provisional=False, allow_archived_pre_c=args.allow_archived_pre_c)
        inertials = inertia.resolve(rig, data)
        solids = audits.Solids(data)
        cad = replay.contacts(rig, replay.pieces(data, "slab"))
        mass_inertia[cfg_name] = dict(
            parts=len(data["parts"]),
            total_mass_g=round(float(inertials["info"]["total_g"]), 2),
            mass_source=inertials["info"]["source"],
            provisional=bool(inertials["info"]["provisional"]),
        )
        ctrl_ok_all = True
        for tr in selected_trials:
            # Loom & path reachability check on nominal pose
            lrs = check_local_reachability_and_looms(rig, data, solids, tr)
            loom_rows.append(dict(
                config=cfg_name, trial=tr.name,
                min_loom_mm=round(min(r["min_object_to_loom_mm"] for r in lrs), 3),
                max_solid_clashes=max(r["new_solid_clashes"] for r in lrs),
                max_loom_clashes=max(r["new_loom_solid_clashes"] for r in lrs),
                nearest_loom=lrs[-1]["nearest_loom_part"],
            ))
            # Nominal + shifts + 4 controls
            cases = [("nominal", "nominal", tr, {})]
            for sname, delta in shifts:
                cases.append(("shift", sname, shifted(tr, **delta), {}))
            cases.extend([
                ("control", "held_open", replace(tr, grip=tr.pre), {}),
                ("control", "unpowered", tr, dict(unpowered=True)),
                ("control", "release", tr, dict(release=True)),
                ("control", "slick_mu0.08", tr, dict(mu=CONTACT["slick_friction"])),
            ])
            c_map = {}
            for group, cname, obj, kw in cases:
                v = simulate(rig, inertials, obj, cad=cad, **kw)
                sc = score.score(rig, obj, cname, v)
                ta = audits.audit(rig, solids, obj, v, samples=12)
                tv = classify_tips_only_verdict(sc, ta)
                ch = ta["contact_hygiene"]
                # Track whether any excluded non-tip Plate hard panels made contact or clashed
                panel_hits = sorted(set(tv["contact_parts"]) & excluded_panels)
                panel_clashes = [
                    c for c in ta["path"]["new_part_contacts"]
                    if set(c["parts"]) & excluded_panels
                ]
                row = dict(
                    config=cfg_name, trial=tr.name, group=group, case=cname,
                    sim_retained=bool(sc["retained"]),
                    verdict=tv["verdict"],
                    clean_full_soft=tv["clean_full_soft"],
                    clean_hybrid=tv["clean_hybrid"],
                    is_snag=tv["is_snag"],
                    reasons="; ".join(tv["reasons"]),
                    end_lift_mm=sc["end_lift_mm"],
                    max_slip_mm=sc["max_slip_mm"],
                    max_rotation_deg=sc["max_rotation_deg"],
                    peak_torque_Nm=sc["peak_torque_Nm"],
                    at_cap_s=sc["at_cap_s"],
                    end_normal_N=sc["end_normal_N"],
                    soft_elastomer_share=tv["soft_elastomer_share"],
                    intended_rigid_tip_share=tv["intended_rigid_tip_share"],
                    other_hard_part_share=tv["other_hard_part_share"],
                    unknown_material_share=tv["unknown_material_share"],
                    hood_or_shell_parts=json.dumps(ch["flank_or_shell_parts"], sort_keys=True),
                    nail_parts=json.dumps(ch["nail_parts"], sort_keys=True),
                    backing_parts=json.dumps(ch["backing_or_hardware_parts"], sort_keys=True),
                    new_clashes=len(ta["path"]["new_part_contacts"]),
                    excluded_panel_contacts=";".join(panel_hits),
                    excluded_panel_clashes=len(panel_clashes),
                )
                rows.append(row)
                if group == "control":
                    c_map[cname] = sc
                if group != "control":
                    print(
                        f"[{cfg_name:9s}] {tr.name:7s} {cname:10s} ret={str(sc['retained']):5s} "
                        f"verdict={tv['verdict']:15s} soft={tv['soft_elastomer_share']:.2f} "
                        f"lift={sc['end_lift_mm']:6.2f}mm slip={sc['max_slip_mm']:5.2f}mm "
                        f"panels={row['excluded_panel_contacts']}",
                        flush=True,
                    )
            c_ok = (
                not c_map["held_open"]["retained"] and c_map["held_open"]["end_lift_mm"] < 5.0
                and not c_map["unpowered"]["retained"] and c_map["unpowered"]["peak_torque_Nm"] == 0.0
                and not c_map["release"]["retained"] and c_map["release"]["end_normal_N"] < 0.02 and c_map["release"]["end_lift_mm"] < 15.0
                and not c_map["slick_mu0.08"]["retained"] and c_map["slick_mu0.08"]["end_lift_mm"] < 15.0
            )
            ctrl_ok_all = ctrl_ok_all and c_ok
        control_status[cfg_name] = ctrl_ok_all

    # 4. Explicit non-tip panel obstruction diff: where tips_422 works cleanly but Plate fails/snags
    by_key = {(r["config"], r["trial"], r["case"]): r for r in rows if r["group"] != "control"}
    obstructions = []
    for tr in selected_trials:
        for cname in ("nominal", *[s for s, _ in shifts]):
            r422 = by_key[("tips_422", tr.name, cname)]
            r_plate = by_key[(plate_cfg, tr.name, cname)]
            if r422["verdict"] in ("clean_full_soft", "clean_hybrid") and r_plate["verdict"] not in ("clean_full_soft", "clean_hybrid"):
                obstructions.append(dict(
                    trial=tr.name, case=cname,
                    tips422_verdict=r422["verdict"],
                    plate_config=plate_cfg,
                    plate_verdict=r_plate["verdict"],
                    plate_reasons=r_plate["reasons"],
                    obstructing_panels=r_plate["excluded_panel_contacts"],
                    obstructing_panel_clashes=r_plate["excluded_panel_clashes"],
                ))

    _write_csv(args.out / "tips_only_comparison.csv", rows)
    _write_csv(args.out / "tips_only_loom_paths.csv", loom_rows)

    scorecard = {}
    for cfg_name, _ in configs:
        sub = [r for r in rows if r["config"] == cfg_name and r["group"] != "control"]
        scorecard[cfg_name] = dict(
            cases=len(sub),
            clean_full_soft=sum(r["clean_full_soft"] for r in sub),
            clean_hybrid=sum(r["clean_hybrid"] for r in sub),
            snag=sum(r["is_snag"] for r in sub),
            dropped=sum(r["verdict"] == "dropped" for r in sub),
            controls_ok=control_status[cfg_name],
        )

    summary = dict(
        schema="hand20.slim.tips_only.compare.v0.2",
        qualification="simulation_study_only",
        archived_pre_c=bool(args.allow_archived_pre_c),
        mode=args.mode,
        trials=args.trials,
        geometry_id=rig.geometry_id(),
        wall_s=round(monotonic() - t0, 2),
        derivation=derive_report,
        mass_and_inertia=mass_inertia,
        scorecard=scorecard,
        excluded_panel_obstruction_cases=obstructions,
        loom_reachability=loom_rows,
    )
    (args.out / "tips_only_summary.json").write_text(json.dumps(summary, indent=2, allow_nan=False) + "\n")
    print(f"TIPS_ONLY COMPARE COMPLETE in {summary['wall_s']}s | scorecard={scorecard}", flush=True)


if __name__ == "__main__":
    main()
