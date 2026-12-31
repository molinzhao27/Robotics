"""Held-out perturbation, raw-vs-retuned pad, mass/friction sensitivity, and exploratory glove sweeps.

    python -m slim.simulation.study \
        --bare-manifest .work/bare/manifest.json \
        --pads-manifest .work/pads/manifest.json \
        --pads-grasps slim/simulation/grasps_pads.json \
        --provisional --jobs 2 --out .work/study
"""
import argparse
from concurrent.futures import ProcessPoolExecutor
import csv
from dataclasses import replace
import json
from pathlib import Path

from . import audit as audits, rig as rigs
from .grasp import load, patches, shifted, simulate
from .inertia import read_manifest, resolve
from .replay import contacts, pieces
from .rig import CONTACT
from .score import score

_STATE = {}

HELD_OUT = (
    ("up_+3mm", dict(up=3.0)),
    ("up_-3mm", dict(up=-3.0)),
    ("along_+3mm", dict(along=3.0)),
    ("along_-3mm", dict(along=-3.0)),
    ("depth_+3mm", dict(depth=3.0)),
    ("depth_-3mm", dict(depth=-3.0)),
    ("diag_up+2_along+2", dict(up=2.0, along=2.0)),
    ("diag_up-2_depth+2", dict(up=-2.0, depth=2.0)),
)


def _csv(path, rows):
    if not rows:
        return
    with path.open("w", newline="") as stream:
        writer = csv.DictWriter(stream, list(rows[0]), lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


def _start(bare_manifest, pads_manifest, bare_grasps, pads_grasps, provisional):
    rig = rigs.load("slim")
    bare_data = read_manifest(rig, bare_manifest, provisional=provisional)
    pads_data = read_manifest(rig, pads_manifest, provisional=provisional)
    _STATE.update(
        rig=rig,
        manifests={"bare": bare_data, "pads": pads_data},
        inertials={"bare": resolve(rig, bare_data), "pads": resolve(rig, pads_data)},
        cad={
            "bare": contacts(rig, pieces(bare_data, "slab")),
            "pads": contacts(rig, pieces(pads_data, "slab")),
        },
        solids={"bare": audits.Solids(bare_data), "pads": audits.Solids(pads_data)},
        trials={
            "bare": {t.name: t for t in load(rig, bare_grasps)},
            "pads": {t.name: t for t in load(rig, pads_grasps)},
        },
    )


def _run_one(job):
    table, label, manifest_key, trial_set, trial_name, case_name, shift_kw, mass_scale, sim_kw, do_audit = job
    rig = _STATE["rig"]
    base = _STATE["trials"][trial_set][trial_name]
    obj = shifted(base, **shift_kw) if shift_kw else base
    if mass_scale != 1.0:
        obj = replace(obj, mass_g=round(obj.mass_g * mass_scale, 3))
    if case_name == "held_open":
        obj = replace(obj, grip=obj.pre)
    v = simulate(rig, _STATE["inertials"][manifest_key], obj, cad=_STATE["cad"][manifest_key], **sim_kw)
    row = dict(config=label, manifest=manifest_key, command_set=trial_set, **score(rig, obj, case_name, v))
    audit_info = None
    if do_audit:
        ta = audits.audit(rig, _STATE["solids"][manifest_key], obj, v, samples=16)
        ch = ta["contact_hygiene"]
        row["screw_head_contact"] = ch["screw_head_contact"]
        row["fixture_contact"] = ch["fixture_contact"]
        row["brace_or_non_pad_contact"] = ch["brace_or_non_pad_contact"]
        row["pad_or_link_share"] = ch["pad_or_link_share"]
        row["non_pad_parts"] = json.dumps(ch["brace_or_non_pad_parts"], sort_keys=True)
        row["on_real_surface"] = ta["contact"]["force_on_real_surface"]
        row["new_part_clashes"] = len(ta["path"]["new_part_contacts"])
        audit_info = dict(config=label, trial=trial_name, case=case_name,
                          hold_patches=patches(v), triangle_audit=ta)
    return table, row, audit_info


def build_jobs(trial_names):
    jobs = []
    # 1. Direct comparison: bare, raw pads (bare cmds), retuned pads (pad cmds)
    for label, mkey, tset in (
        ("bare_calibrated", "bare", "bare"),
        ("pads_raw_bare_cmd", "pads", "bare"),
        ("pads_retuned_cmd", "pads", "pads"),
    ):
        for t in trial_names:
            jobs.append(("comparison", label, mkey, tset, t, "baseline", None, 1.0, {}, True))
            jobs.append(("comparison", label, mkey, tset, t, "soft_pads", None, 1.0,
                         dict(soft_mu=CONTACT["elastomer_friction"]), True))
            jobs.append(("comparison", label, mkey, tset, t, "held_open", None, 1.0, {}, False))
            jobs.append(("comparison", label, mkey, tset, t, "unpowered", None, 1.0, dict(unpowered=True), False))
            jobs.append(("comparison", label, mkey, tset, t, "release", None, 1.0, dict(release=True), False))
            jobs.append(("comparison", label, mkey, tset, t, "half_step", None, 1.0, dict(dt=0.0005), False))
            jobs.append(("comparison", label, mkey, tset, t, "shake", None, 1.0, dict(shake=2.0), False))

    # 2. Held-out perturbation sweeps (outside plan.py +/-2mm stress set)
    for label, mkey, tset in (("bare_calibrated", "bare", "bare"), ("pads_retuned_cmd", "pads", "pads")):
        for t in trial_names:
            for cname, skw in HELD_OUT:
                jobs.append(("held_out", label, mkey, tset, t, cname, skw, 1.0, {}, False))

    # 3. Mass & friction sensitivity curves
    for label, mkey, tset in (("bare_calibrated", "bare", "bare"), ("pads_retuned_cmd", "pads", "pads")):
        for t in trial_names:
            for scale in (1.25, 1.5, 2.0):
                jobs.append(("sensitivity", label, mkey, tset, t, f"mass_{scale:g}x", None, scale, {}, False))
            for mu in (0.08, 0.12, 0.15, 0.20, 0.35, 0.55):
                jobs.append(("sensitivity", label, mkey, tset, t, f"mu_{mu:.2f}", None, 1.0, dict(mu=mu), False))

    # 4. Exploratory integral white glove (clearly separated, plausible compliance + torsional patch)
    for t in trial_names:
        for mu in (0.25, 0.35, 0.45, 0.55):
            for torsion in (0.0, 0.0002, 0.0004):
                cname = f"glove_mu{mu:.2f}_tor{int(round(torsion * 1e4))}e-4_t12ms"
                jobs.append(("exploratory_glove", "EXPLORATORY_INTEGRAL_GLOVE", "pads", "pads", t, cname, None, 1.0,
                             dict(mu=mu, torsion=torsion, solref_t=0.012), False))
        # Truthful release control at the stickiest exploratory glove setting
        jobs.append(("exploratory_glove", "EXPLORATORY_INTEGRAL_GLOVE", "pads", "pads", t,
                     "glove_release_mu0.55_tor4e-4_t12ms", None, 1.0,
                     dict(mu=0.55, torsion=0.0004, solref_t=0.012, release=True), False))
    return jobs


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--bare-manifest", type=Path, required=True)
    parser.add_argument("--pads-manifest", type=Path, required=True)
    parser.add_argument("--bare-grasps", type=Path, default=None)
    parser.add_argument("--pads-grasps", type=Path, required=True)
    parser.add_argument("--provisional", action="store_true")
    parser.add_argument("--jobs", type=int, default=2)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()

    rig = rigs.load("slim")
    trial_names = [t.name for t in load(rig, args.bare_grasps)]
    jobs = build_jobs(trial_names)
    args.out.mkdir(parents=True, exist_ok=True)

    buckets = {"comparison": [], "held_out": [], "sensitivity": [], "exploratory_glove": []}
    audits_out = []
    init = (str(args.bare_manifest), str(args.pads_manifest),
            str(args.bare_grasps) if args.bare_grasps else None, str(args.pads_grasps), args.provisional)
    with ProcessPoolExecutor(args.jobs, initializer=_start, initargs=init) as pool:
        for table, row, ainfo in pool.map(_run_one, jobs):
            buckets[table].append(row)
            if ainfo:
                audits_out.append(ainfo)

    for name, rows in buckets.items():
        _csv(args.out / f"{name}.csv", rows)

    glove_releases = [r for r in buckets["exploratory_glove"] if "release" in r["case"]]
    glove_release_ok = all(not r["retained"] and r["end_normal_N"] < 0.02 and r["end_lift_mm"] < 15 for r in glove_releases)
    comp_releases = [r for r in buckets["comparison"] if r["case"] == "release"]
    comp_release_ok = all(not r["retained"] and r["end_normal_N"] < 0.02 and r["end_lift_mm"] < 15 for r in comp_releases)
    comp_neg = [r for r in buckets["comparison"] if r["case"] in ("held_open", "unpowered")]
    comp_neg_ok = all(not r["retained"] and r["end_lift_mm"] < 5 and r["wrist_lift_mm"] > 50
                      and (r["case"] != "unpowered" or r["peak_torque_Nm"] == 0) for r in comp_neg)

    summary = dict(
        provisional=args.provisional,
        total_runs=len(jobs),
        counts={k: len(v) for k, v in buckets.items()},
        controls=dict(negative_controls=comp_neg_ok, release_controls=comp_release_ok,
                      exploratory_glove_release_controls=glove_release_ok),
        audits=audits_out,
    )
    (args.out / "study_summary.json").write_text(json.dumps(summary, indent=2, allow_nan=False) + "\n")
    print(f"Completed {len(jobs)} runs. Controls: {summary['controls']}", flush=True)
    raise SystemExit(0 if all(summary["controls"].values()) else 1)


if __name__ == "__main__":
    main()
