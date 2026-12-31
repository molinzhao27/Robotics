"""Reproducible comparative simulation pass: Strict Bare vs Strict Plate vs 2 mm Stand-in Control.

Runs cleanly on 1 CPU (--jobs 1) against pre-exported strict mechanism & mechanical manifests
plus an optional uniform 2 mm stand-in control. Enforces explicit `clean_pad_grasp` rejection
of wedged stators, dorsal shells/lips, exposed backing hardware, screws, nails, fixtures, and
self-contact, and audits `proxy` vs `slab` discrepancies and guard semantics (joints-in-bounds
vs actual 3D self-contact).

    python -m slim.simulation.comparative \
        --bare-manifest .../mechanism/manifest.json \
        --plate-manifest .../mechanical/manifest.json \
        --pads2mm-manifest .../control-pads2mm/manifest.json \
        --jobs 1 --out out/ --scratch scratch/
"""
from __future__ import annotations

import argparse
import csv
from hashlib import sha256
import json
from pathlib import Path
import subprocess
import sys
from time import monotonic

import mujoco as mj
import numpy as np

from . import audit as audits, grasp, inertia, model as models, rig as rigs, verify
from simulation.model import xml


def _run(cmd, *, label):
    t0 = monotonic()
    print(f"=== {label} ===", flush=True)
    res = subprocess.run(cmd)
    dt = round(monotonic() - t0, 2)
    if res.returncode != 0:
        raise SystemExit(f"{label} failed (rc={res.returncode}) after {dt}s")
    print(f"  done in {dt}s", flush=True)
    return dt


def clean_grasp_verdict(outcome: dict, ta: dict, *, max_shell_share: float = 0.25) -> dict:
    """Explicit material-truth grasp verdict: separates clean soft pad from hybrid/rigid-tip and fails closed on unknown material."""
    reasons = []
    if not outcome.get("retained"):
        reasons.append(f"sim_failed:{outcome.get('failed', '')}")
    ch = ta["contact_hygiene"]
    if ch["screw_head_contact"]:
        reasons.append("screw_head_contact")
    if ch["fixture_contact"]:
        reasons.append("fixture_contact")
    if ch["nail_contact"]:
        reasons.append("nail_contact")
    if ch.get("clearance_hood_contact"):
        parts = ",".join(f"{k}:{v:.2f}" for k, v in sorted(ch.get("clearance_hood_parts", {}).items()))
        reasons.append(f"clearance_hood({parts})")
    if ch["backing_or_hardware_contact"]:
        parts = ",".join(f"{k}:{v:.2f}" for k, v in sorted(ch["backing_or_hardware_parts"].items()))
        reasons.append(f"backing_or_stator({parts})")
    if ch.get("other_hard_part_contact"):
        parts = ",".join(f"{k}:{v:.2f}" for k, v in sorted(ch.get("other_hard_parts", {}).items()))
        reasons.append(f"other_hard_part({parts})")
    if ch.get("unknown_material_contact"):
        parts = ",".join(f"{k}:{v:.2f}" for k, v in sorted(ch.get("unknown_material_parts", {}).items()))
        reasons.append(f"unknown_material({parts})")
    # Historical non-hood shell threshold (> max_shell_share); clearance hoods already fail at > 0% above
    hood_names = set(ch.get("clearance_hood_parts", {}))
    non_hood_shell = {k: v for k, v in ch["flank_or_shell_parts"].items() if k not in hood_names}
    shell_share = sum(non_hood_shell.values())
    if shell_share > max_shell_share:
        parts = ",".join(f"{k}:{v:.2f}" for k, v in sorted(non_hood_shell.items()))
        reasons.append(f"shell_hijack({parts})")
    if ta["path"]["new_part_contacts"]:
        reasons.append(f"hard_interference({len(ta['path']['new_part_contacts'])})")
    if float(outcome.get("self_overlap_mm", 0.0)) > 0.0:
        reasons.append(f"self_overlap({outcome['self_overlap_mm']}mm)")

    clean_func = (len(reasons) == 0)
    soft_share = float(ch.get("soft_elastomer_share", 0.0))
    rigid_tip_share = float(ch.get("intended_rigid_tip_share", 0.0))
    clean_soft = bool(clean_func and ch.get("pure_soft_elastomer", False))

    if ch.get("unknown_material_contact"):
        surface_class = "rejected_unknown_material"
    elif not clean_func:
        surface_class = "rejected_non_functional"
    elif clean_soft:
        surface_class = "clean_soft_pad"
    elif soft_share > 0.0 and rigid_tip_share > 0.0:
        surface_class = "clean_hybrid_soft_and_rigid_tip"
    elif rigid_tip_share > 0.0:
        surface_class = "clean_rigid_tip_only"
    else:
        surface_class = "rejected_non_functional"
        clean_func = False
        reasons.append("no_functional_contact")

    return dict(
        clean_functional_grasp=clean_func,
        clean_soft_pad_grasp=clean_soft,
        contact_surface_class=surface_class,
        reject_reasons=reasons,
        soft_elastomer_share=round(soft_share, 4),
        intended_rigid_tip_share=round(rigid_tip_share, 4),
        other_hard_part_share=round(float(ch.get("other_hard_part_share", 0.0)), 4),
        unknown_material_share=round(float(ch.get("unknown_material_share", 0.0)), 4),
    )


def clean_pad_verdict(outcome: dict, ta: dict, *, max_shell_share: float = 0.25) -> tuple[bool, list[str]]:
    """Compatibility wrapper returning (clean_functional_grasp, reject_reasons); fails closed on unknown material."""
    v = clean_grasp_verdict(outcome, ta, max_shell_share=max_shell_share)
    return v["clean_functional_grasp"], v["reject_reasons"]


def audit_guard_semantics(rig, bare_manifest: Path, plate_manifest: Path) -> dict:
    """Prove whether joints-in-bounds (zero profile warnings) implies zero self-contact on named poses."""
    bare_data = inertia.read_manifest(rig, bare_manifest, provisional=False)
    plate_data = inertia.read_manifest(rig, plate_manifest, provisional=False)
    inert = inertia.resolve(rig, bare_data)
    m = mj.MjModel.from_xml_string(xml(models.hand(rig, inert)))
    d = mj.MjData(m)
    sol_bare = audits.Solids(bare_data)
    sol_plate = audits.Solids(plate_data)
    sol_bare.place(rig.sk.frames())
    mated_bare = sol_bare.meeting()
    sol_plate.place(rig.sk.frames())
    mated_plate = sol_plate.meeting()

    rows = {}
    for pname in rig.sk.POSES:
        q_rad = rig.angles(pname)
        q_deg = np.rad2deg(q_rad)
        d.qpos[:] = q_rad
        mj.mj_forward(m, d)
        frames_p = rig.sk.frames(rig.named(q_deg))
        sol_bare.place(frames_p)
        clashes_b = sorted(f"{sol_bare.names[i]} / {sol_bare.names[j]}" for i, j in (sol_bare.meeting() - mated_bare))
        sol_plate.place(frames_p)
        clashes_p = sorted(f"{sol_plate.names[i]} / {sol_plate.names[j]}" for i, j in (sol_plate.meeting() - mated_plate))
        rows[pname] = dict(
            profile_warnings=list(rig.warnings(q_deg)),
            proxy_self_contacts=int(d.ncon),
            bare_cad_new_clashes=len(clashes_b),
            plate_cad_new_clashes=len(clashes_p),
            plate_clash_sample=clashes_p[:3],
        )
    return dict(
        note="Joints in bounds (profile_warnings=[]) do NOT guarantee zero self-contact on real CAD or proxy.",
        poses=rows,
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--bare-manifest", type=Path, required=True)
    parser.add_argument("--plate-manifest", type=Path, required=True)
    parser.add_argument("--pads2mm-manifest", type=Path, required=True)
    parser.add_argument("--jobs", type=int, default=1)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--scratch", type=Path, required=True)
    args = parser.parse_args()

    py = sys.executable
    out, scr = args.out, args.scratch
    out.mkdir(parents=True, exist_ok=True)
    scr.mkdir(parents=True, exist_ok=True)

    timings = {}
    t_total = monotonic()

    # 1. Pytest unit & negative controls
    timings["pytest_s"] = _run(
        [py, "-m", "pytest", "-o", f"cache_dir={scr / 'pytest_cache'}", "-q", "slim/simulation/tests"],
        label="1. Pytest smoke & negative controls",
    )

    # 2. Strict Bare Mechanism (proxy + slab, full 17-case suite on slab, quick on proxy to record discrepancies)
    timings["bare_slab_s"] = _run([
        py, "-m", "slim.simulation.check",
        "--manifest", str(args.bare_manifest),
        "--expect-variant", "mechanism",
        "--grasps", "slim/simulation/grasps_bare_retuned.json",
        "--surface", "slab",
        "--jobs", str(args.jobs),
        "--out", str(scr / "check-bare-slab"),
    ], label="2a. Strict Bare Mechanism full slab (68 runs)")

    timings["bare_proxy_s"] = _run([
        py, "-m", "slim.simulation.check",
        "--manifest", str(args.bare_manifest),
        "--expect-variant", "mechanism",
        "--grasps", "slim/simulation/grasps_bare_retuned.json",
        "--surface", "proxy", "--quick",
        "--jobs", str(args.jobs),
        "--out", str(scr / "check-bare-proxy"),
    ], label="2b. Strict Bare Mechanism proxy discrepancy check (16 runs)")

    # 3. Strict Superseded Plate (176-run prior_pads53 vs retuned_plate57 comparative suite)
    timings["plate_eval_s"] = _run([
        py, "-m", "slim.simulation.plate_retune", "evaluate",
        "--manifest", str(args.plate_manifest),
        "--prior", "slim/simulation/grasps_pads.json",
        "--retuned", "slim/simulation/grasps_plate.json",
        "--jobs", str(args.jobs),
        "--out", str(scr / "plate-eval"),
    ], label="3. Strict Plate prior vs retuned comparative suite (176 runs)")

    # 4. Uniform 2 mm Stand-in Control (slab full 68 runs + proxy quick 16 runs)
    timings["pads2mm_slab_s"] = _run([
        py, "-m", "slim.simulation.check",
        "--manifest", str(args.pads2mm_manifest),
        "--grasps", "slim/simulation/grasps_pads.json",
        "--provisional", "--surface", "slab",
        "--jobs", str(args.jobs),
        "--out", str(scr / "check-pads2mm-slab"),
    ], label="4a. Uniform 2 mm stand-in control full slab (68 runs)")

    timings["pads2mm_proxy_s"] = _run([
        py, "-m", "slim.simulation.check",
        "--manifest", str(args.pads2mm_manifest),
        "--grasps", "slim/simulation/grasps_pads.json",
        "--provisional", "--surface", "proxy", "--quick",
        "--jobs", str(args.jobs),
        "--out", str(scr / "check-pads2mm-proxy"),
    ], label="4b. Uniform 2 mm stand-in proxy discrepancy check (16 runs)")

    # 5. Guard semantics audit on all named poses (joints in bounds vs self-contact)
    t_g = monotonic()
    rig = rigs.load("slim")
    guard_audit = audit_guard_semantics(rig, args.bare_manifest, args.plate_manifest)
    timings["guard_audit_s"] = round(monotonic() - t_g, 2)
    timings["total_wall_s"] = round(monotonic() - t_total, 2)

    # 6. Collate clean portable evidence into out/ (NO absolute paths!)
    def _load_json(p): return json.loads(Path(p).read_text())
    bare_s = _load_json(scr / "check-bare-slab/summary.json")
    bare_p = _load_json(scr / "check-bare-proxy/summary.json")
    p2_s = _load_json(scr / "check-pads2mm-slab/summary.json")
    p2_p = _load_json(scr / "check-pads2mm-proxy/summary.json")
    pl_e = _load_json(scr / "plate-eval/summary.json")

    # Build explicit material-truth verdict table across all 4 configurations
    verdicts = []
    for label, summ in (("bare_mechanism", bare_s), ("pads2mm_control", p2_s)):
        for tr, rep in summ["experiments"]["slab"].items():
            gv = clean_grasp_verdict(rep["outcome"], rep["triangle_audit"])
            ch = rep["triangle_audit"]["contact_hygiene"]
            verdicts.append(dict(
                config=label, trial=tr, case="baseline_mu0.25",
                sim_retained=rep["outcome"]["retained"],
                clean_functional_grasp=gv["clean_functional_grasp"],
                clean_soft_pad_grasp=gv["clean_soft_pad_grasp"],
                contact_surface_class=gv["contact_surface_class"],
                clean_pad_grasp=gv["clean_soft_pad_grasp"],  # Strict: never True on mixed/rigid-tip
                reject_reasons="; ".join(gv["reject_reasons"]),
                lift_mm=rep["outcome"]["end_lift_mm"], slip_mm=rep["outcome"]["max_slip_mm"],
                rot_deg=rep["outcome"]["max_rotation_deg"],
                peak_torque_Nm=rep["outcome"]["peak_torque_Nm"], at_cap_s=rep["outcome"]["at_cap_s"],
                soft_elastomer_share=gv["soft_elastomer_share"],
                intended_rigid_tip_share=gv["intended_rigid_tip_share"],
                other_hard_part_share=gv["other_hard_part_share"],
                unknown_material_share=gv["unknown_material_share"],
                pad_share=ch["pad_or_link_share"],
                backing_parts=json.dumps(ch["backing_or_hardware_parts"], sort_keys=True),
                clearance_hood_parts=json.dumps(ch.get("clearance_hood_parts", {}), sort_keys=True),
                shell_parts=json.dumps(ch["flank_or_shell_parts"], sort_keys=True),
                screw_contact=ch["screw_head_contact"], nail_contact=ch["nail_contact"],
                clearance_hood_contact=ch.get("clearance_hood_contact", False),
                new_clashes=len(rep["triangle_audit"]["path"]["new_part_contacts"]),
            ))
    for a in pl_e["audits"]:
        if a["case"] == "baseline_mu0.25":
            # Find matching outcome row in plate-eval/nominal.csv
            with (scr / "plate-eval/nominal.csv").open() as f:
                out_row = next(r for r in csv.DictReader(f)
                               if r["command_set"] == a["command_set"] and r["trial"] == a["trial"] and r["case"] == a["case"])
            out_dict = dict(retained=(out_row["retained"] == "True"), failed=out_row["failed"],
                            self_overlap_mm=float(out_row["self_overlap_mm"]))
            gv = clean_grasp_verdict(out_dict, a["triangle_audit"])
            ch = a["triangle_audit"]["contact_hygiene"]
            verdicts.append(dict(
                config=f"plate_{a['command_set']}", trial=a["trial"], case=a["case"],
                sim_retained=out_dict["retained"],
                clean_functional_grasp=gv["clean_functional_grasp"],
                clean_soft_pad_grasp=gv["clean_soft_pad_grasp"],
                contact_surface_class=gv["contact_surface_class"],
                clean_pad_grasp=gv["clean_soft_pad_grasp"],
                reject_reasons="; ".join(gv["reject_reasons"]),
                lift_mm=float(out_row["end_lift_mm"]), slip_mm=float(out_row["max_slip_mm"]),
                rot_deg=float(out_row["max_rotation_deg"]),
                peak_torque_Nm=float(out_row["peak_torque_Nm"]), at_cap_s=float(out_row["at_cap_s"]),
                soft_elastomer_share=gv["soft_elastomer_share"],
                intended_rigid_tip_share=gv["intended_rigid_tip_share"],
                other_hard_part_share=gv["other_hard_part_share"],
                unknown_material_share=gv["unknown_material_share"],
                pad_share=ch["pad_or_link_share"],
                backing_parts=json.dumps(ch["backing_or_hardware_parts"], sort_keys=True),
                clearance_hood_parts=json.dumps(ch.get("clearance_hood_parts", {}), sort_keys=True),
                shell_parts=json.dumps(ch["flank_or_shell_parts"], sort_keys=True),
                screw_contact=ch["screw_head_contact"], nail_contact=ch["nail_contact"],
                clearance_hood_contact=ch.get("clearance_hood_contact", False),
                new_clashes=len(a["triangle_audit"]["path"]["new_part_contacts"]),
            ))

    # Proxy vs Slab discrepancy table
    proxy_discrepancies = []
    for label, ps, ss in (("bare_mechanism", bare_p, bare_s), ("pads2mm_control", p2_p, p2_s)):
        for tr in ("cylinder", "lateral", "sphere", "sphere_side"):
            po = ps["experiments"]["proxy"][tr]["outcome"]
            so = ss["experiments"]["slab"][tr]["outcome"]
            proxy_discrepancies.append(dict(
                config=label, trial=tr,
                proxy_retained=po["retained"], slab_retained=so["retained"],
                disagreement=bool(po["retained"] != so["retained"]),
                proxy_lift_mm=po["end_lift_mm"], slab_lift_mm=so["end_lift_mm"],
                proxy_slip_mm=po["max_slip_mm"], slab_slip_mm=so["max_slip_mm"],
                proxy_rot_deg=po["max_rotation_deg"], slab_rot_deg=so["max_rotation_deg"],
            ))

    # Write clean CSVs & summary JSON into out/
    for fname, rows in (("clean_pad_verdicts.csv", verdicts), ("proxy_vs_slab_discrepancies.csv", proxy_discrepancies)):
        with (out / fname).open("w", newline="") as f:
            w = csv.DictWriter(f, list(rows[0]), lineterminator="\n")
            w.writeheader()
            w.writerows(rows)

    # Copy key compact CSVs from scratch into out/ (no absolute paths in CSVs)
    import shutil
    for src_rel, dst_name in (
        ("check-bare-slab/grasps.csv", "bare_slab_grasps.csv"),
        ("check-pads2mm-slab/grasps.csv", "pads2mm_slab_grasps.csv"),
        ("plate-eval/nominal.csv", "plate_nominal.csv"),
        ("plate-eval/stress_2mm.csv", "plate_stress_2mm.csv"),
        ("plate-eval/holdout_3mm.csv", "plate_holdout_3mm.csv"),
        ("plate-eval/controls.csv", "plate_controls.csv"),
    ):
        shutil.copy2(scr / src_rel, out / dst_name)

    summary = dict(
        schema="slim.simulation.comparative.v0.1",
        jobs=args.jobs,
        timings_s=timings,
        total_mujoco_runs=68 + 16 + 176 + 68 + 16,
        input_sha256_16={
            "bare_manifest": sha256(args.bare_manifest.read_bytes()).hexdigest()[:16],
            "plate_manifest": sha256(args.plate_manifest.read_bytes()).hexdigest()[:16],
            "pads2mm_manifest": sha256(args.pads2mm_manifest.read_bytes()).hexdigest()[:16],
        },
        controls=dict(
            bare_negative=bare_s["negative_controls"], bare_release=bare_s["release_controls"],
            pads2mm_negative=p2_s["negative_controls"], pads2mm_release=p2_s["release_controls"],
            plate_negative=pl_e["controls"]["negative_controls"], plate_release=pl_e["controls"]["release_controls"],
        ),
        retained_counts_slab=dict(
            bare_mechanism={k: len(v) for k, v in bare_s["retained"]["slab"].items()},
            pads2mm_control={k: len(v) for k, v in p2_s["retained"]["slab"].items()},
        ),
        proxy_vs_slab_discrepancies=proxy_discrepancies,
        guard_semantics_audit=guard_audit,
        clean_pad_verdicts=verdicts,
    )
    (out / "comparative_summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    print(f"COMPARATIVE PASS COMPLETE in {timings['total_wall_s']}s. Controls: {summary['controls']}", flush=True)


if __name__ == "__main__":
    main()
