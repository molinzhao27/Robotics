"""Plate-first contact-quality retuning & reproducible controls study on strict mechanical CAD.

Optimizes strictly on nominal + +/-2 mm stress at assumed mu=0.25 (never on holdout).
Explicitly penalizes loaded dorsal/backing/stator/nail/screw contact, shell flank hijack
(plate_thumb_ip_shell), and servo torque clipping (0.21 N*m cap), while enforcing all joint
limits and thumb_cmc >= 5 deg during opposition 20-70 deg.

    python -m slim.simulation.plate_retune plan --manifest .../strict-mechanical/manifest.json \
        --trial sphere_side --seconds 90 --workers 2 --out .work/plans-plate
    python -m slim.simulation.plate_retune evaluate --manifest .../strict-mechanical/manifest.json \
        --prior slim/simulation/grasps_pads.json --retuned slim/simulation/grasps_plate.json \
        --jobs 2 --out .work/plate-eval
"""
import argparse
from concurrent.futures import ProcessPoolExecutor
import csv
from dataclasses import replace
import json
from pathlib import Path
from time import monotonic

import numpy as np

from . import audit as audits, grasp, inertia, plan, replay, rig as rigs, score
from .grasp import HOLD, RAISE, Trial, compiled, dump, load, patches, shifted, simulate
from .rig import CONTACT

THUMB_SOLE = ((0.20, 0.0, -0.98), 25.0)
PLATE_PLANS = {
    **plan.PLANS,
    "sphere": {
        **plan.PLANS["sphere"],
        "contacts": {
            "index_dip": (0.5, *plan.SOLE),
            "middle_dip": (0.5, *plan.SOLE),
            "thumb_ip": (1.0, *THUMB_SOLE),
        },
        "squeeze_N": 2.6,
    },
    "sphere_side": {
        **plan.PLANS["sphere_side"],
        "contacts": {
            "index_dip": (1.0, *plan.SOLE),
            "thumb_ip": (1.0, *THUMB_SOLE),
        },
        "squeeze_N": 2.2,
    },
}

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

_EVAL_STATE = {}


def _contact_penalties(v):
    """(backing_share, nail_share, shell_share, dorsal_share) from held touches."""
    backing_tok = ("_back", "brace", "stator", "rotor", "cheek", "guard", "board", "interposer",
                   "screw", "bolt", "fastener", "nut", "insert", "washer")
    nail_tok = ("_nail",)
    shell_tok = ("_clamp", "_shell", "_spread_cap", "plate_palm", "plate_shield")
    total = backing = nail = shell = dorsal = 0.0
    for t, geom, _, f, _, outward, _ in v["touches"]:
        if t >= RAISE and f > 1e-4:
            total += f
            low = geom.lower()
            if any(tok in low for tok in backing_tok):
                backing += f
            elif any(tok in low for tok in nail_tok):
                nail += f
            elif any(tok in low for tok in shell_tok) and not low.endswith("_grip"):
                shell += f
            if outward[2] > 0.5:
                dorsal += f
    if total <= 1e-6:
        return 0.0, 0.0, 0.0, 0.0
    return backing / total, nail / total, shell / total, dorsal / total


def plate_loss(rig, trial, v):
    """Physical objective: retain + low slip/rot + zero backing/nail/dorsal + pad contact + no cap clip."""
    r = score.score(rig, trial, "plate_plan", v)
    bad = max(0.0, 57.0 - max(r["min_hold_clearance_mm"], -20.0))
    backing, nail, shell, dorsal = _contact_penalties(v)
    shell_w = 8.0 if trial.name == "cylinder" else 28.0
    cost = (
        bad
        + 4.0 * min(r["hold_slip_mm"], 20.0)
        + min(r["max_slip_mm"], 40.0)
        + min(r["max_rotation_deg"], 90.0) / 5.0
        + 20.0 * (1.0 - r["opposed_fraction"])
        + 15.0 * (not r["retained"])
        + 20.0 * max(0.0, r["object_overlap_mm"] - 0.6)
        + 15.0 * r["at_cap_s"]
        + 40.0 * backing
        + 40.0 * nail
        + shell_w * shell
        + 30.0 * dorsal
        + 5.0 * min(r["preclose_motion_mm"], 3.0)
        + (15.0 + 20.0 * min(1.0, r["hand_support_touch_s"])) * bool(r["hand_support_touch_s"])
    )
    return float(cost), r


def _evaluate_plan(rig, inertials, trial, cad, stress=plan.STRESS, stop=np.inf, cache={}):
    key = (rig.name, trial.name, id(cad))
    if key not in cache:
        cache[key] = compiled(rig, inertials, trial, cad=cad)
    worst, rows = 0.0, []
    for s in stress:
        try:
            cost, row = plate_loss(rig, trial, simulate(rig, inertials, shifted(trial, **s), model=cache[key], give_up=True))
        except grasp.Dropped as drop:
            cost, row = 180.0 - min(60.0, drop.args[0]), None
        except (ValueError, RuntimeError):
            cost, row = 220.0, None
        rows.append(row)
        worst = max(worst, cost)
        if worst > stop:
            break
    return worst, rows


def _plan_context(args):
    rig = rigs.load("slim")
    data = inertia.read_manifest(rig, args["manifest"], provisional=False)
    if data["variant"] != "mechanical":
        raise ValueError(f"Expected strict mechanical (Plate) manifest, got {data['variant']!r}")
    digits = dict.fromkeys(k.split("_")[0] for k in PLATE_PLANS[args["trial"]]["contacts"])
    near = lambda p: (
        p["body"].split("_")[0] in digits
        and "screw" not in p["name"].lower()
        and not p["body"].endswith(("_spread", "_opposition"))
    )
    cad = replay.contacts(rig, replay.pieces(data, "slab", keep=near))
    return rig, inertia.resolve(rig, data), cad


def _local_plate(rig, inertials, cad, best, cost, trial, info, rng, end, name):
    active = plan._movable(rig, PLATE_PLANS[name]["contacts"])
    fails = 0
    sigma = 2.5 if cost > 100 else 0.9
    base = trial
    for close in (0.65, 0.75, 0.85, 0.92, 1.05, 1.12):
        grip = np.ravel(base.pre) + close * (np.ravel(base.grip) - np.ravel(base.pre))
        new = replace(
            base,
            grip=tuple(map(tuple, np.rad2deg(rig.allowed(np.deg2rad(grip))).reshape(5, 4).round(3).tolist())),
        )
        c, _ = _evaluate_plan(rig, inertials, new, cad, stop=cost)
        if c < cost:
            cost, trial = c, new
    while monotonic() < end and fails < 50:
        pre, grip = np.ravel(trial.pre).astype(float), np.ravel(trial.grip).astype(float)
        both = rng.normal(0, 2.0 * sigma, len(active))
        own = rng.normal(0, 1.8 * sigma, len(active))
        # Extra exploration on thumb joints to find clean thumb_ip_pad line of action
        thumb_only = rng.random() < 0.30
        if thumb_only:
            t_idx = [k for k, j in enumerate(active) if rig.sk.JOINTS[j].startswith("thumb_")]
            for k in t_idx:
                pre[active[k]] += rng.normal(0, 3.0 * sigma)
                grip[active[k]] += rng.normal(0, 3.0 * sigma)
        elif rng.random() < 0.30:
            pre[active] += 2.0 * both
        else:
            pre[active] += both
            grip[active] += both + own
        rows = lambda v: tuple(map(tuple, np.rad2deg(rig.allowed(np.deg2rad(v))).reshape(5, 4).round(3).tolist()))
        new = replace(
            trial,
            pre=rows(pre),
            grip=rows(grip),
            center_mm=tuple((np.array(trial.center_mm) + rng.normal(0, 0.8 * sigma, 3)).round(3).tolist()),
        )
        c, _ = _evaluate_plan(rig, inertials, new, cad, stop=cost)
        if c < cost:
            cost, trial, fails, sigma = c, new, 0, min(2.5, sigma * 1.25)
        else:
            fails, sigma = fails + 1, max(0.15, sigma * 0.90)
    return (cost, trial, info) if cost < best[0] else best


def _plan_worker(args):
    begin, rng = monotonic(), np.random.default_rng(args["seed"])
    rig, inertials, cad = _plan_context(args)
    spec, pool, k = PLATE_PLANS[args["trial"]], [], 0
    if args.get("start"):
        old = args["start"]
        c0, _ = _evaluate_plan(rig, inertials, old, cad, stress=plan.STRESS[:1])
        pool.append((c0, old, {"seed": "start"}))
        if "pre" not in spec:
            spec = {**spec, "center": old.center_mm, "rows": old.grip}
    # Always explore fresh palmar-aligned statics on pinches if start has high cost
    ready = bool(pool and (pool[0][0] < 8.0 or "pre" in spec))
    while not ready and (monotonic() < begin + 0.45 * args["seconds"] or not (k or pool)):
        seed_spec = spec if (k == 0 and args["seed"] % 2 == 0) else plan._scatter(spec, rng, 0.8)
        trial, info = plan.solve(rig, inertials, plan.blank(rig, args["trial"]), seed_spec, cad)
        k += 1
        if info["contact_cost"] < 5.0:
            c, _ = _evaluate_plan(rig, inertials, trial, cad, stress=plan.STRESS[:1])
            pool.append((c, trial, info))
        if "pre" in spec:
            break
    best = (np.inf, None, None)
    for _, trial, info in sorted(pool, key=lambda r: r[0])[:2]:
        c, _ = _evaluate_plan(rig, inertials, trial, cad)
        if c < best[0]:
            best = (c, trial, info)
    if best[1] is not None:
        best = _local_plate(rig, inertials, cad, best, *best, rng, begin + args["seconds"], args["trial"])
    return best


def cmd_plan(args):
    job = dict(manifest=str(args.manifest), trial=args.trial, seconds=args.seconds)
    if args.start:
        if args.start.name.startswith("grasps"):
            rig = rigs.load("slim")
            job["start"] = next(t for t in load(rig, args.start) if t.name == args.trial)
        else:
            raw = json.loads(args.start.read_text())["trial"]
            job["start"] = Trial(**{k: grasp._tuple(v) for k, v in raw.items()})
    with ProcessPoolExecutor(args.workers) as pool:
        results = list(pool.map(_plan_worker, [dict(job, seed=args.seed + i) for i in range(args.workers)]))
    cost, trial, info = min(results, key=lambda r: r[0])
    if trial is None:
        raise SystemExit("No Plate contact solution found")
    args.out.mkdir(parents=True, exist_ok=True)
    out_file = args.out / f"{args.trial}.json"
    out_file.write_text(json.dumps(
        dict(rig="slim", variant="mechanical", surface="slab", cost=round(float(cost), 4),
             statics=info, trial=dump(trial)),
        indent=1,
    ) + "\n")
    print(f"plate {args.trial}: worst-case cost {cost:.2f} (all {[round(float(r[0]), 2) for r in results]})", flush=True)


def _eval_init(manifest, prior_path, retuned_path):
    rig = rigs.load("slim")
    data = inertia.read_manifest(rig, manifest, provisional=False)
    if data["variant"] != "mechanical":
        raise ValueError(f"Expected strict mechanical (Plate) manifest, got {data['variant']!r}")
    _EVAL_STATE.update(
        rig=rig,
        inertials=inertia.resolve(rig, data),
        cad=replay.contacts(rig, replay.pieces(data, "slab")),
        solids=audits.Solids(data),
        trials={
            "prior_pads53": {t.name: t for t in load(rig, prior_path)},
            "retuned_plate57": {t.name: t for t in load(rig, retuned_path)},
        },
    )


def _eval_one(job):
    bucket, label, trial_name, case_name, shift_kw, sim_kw, do_audit = job
    rig = _EVAL_STATE["rig"]
    base = _EVAL_STATE["trials"][label][trial_name]
    obj = shifted(base, **shift_kw) if shift_kw else base
    if case_name == "held_open":
        obj = replace(obj, grip=obj.pre)
    v = simulate(rig, _EVAL_STATE["inertials"], obj, cad=_EVAL_STATE["cad"], **sim_kw)
    row = dict(command_set=label, **score.score(rig, obj, case_name, v))
    audit_rec = None
    if do_audit:
        ta = audits.audit(rig, _EVAL_STATE["solids"], obj, v, samples=16)
        ch = ta["contact_hygiene"]
        row.update(
            on_real_surface=ta["contact"]["force_on_real_surface"],
            max_point_to_surface_mm=ta["contact"]["max_point_to_surface_mm"],
            object_depth_mm=ta["path"]["object_depth_mm"],
            new_part_clashes=len(ta["path"]["new_part_contacts"]),
            pad_share=ch["pad_or_link_share"],
            nail_contact=ch["nail_contact"],
            backing_contact=ch["backing_or_hardware_contact"],
            shell_contact=ch["flank_or_shell_contact"],
            screw_contact=ch["screw_head_contact"],
            fixture_contact=ch["fixture_contact"],
            backing_parts=json.dumps(ch["backing_or_hardware_parts"], sort_keys=True),
            shell_parts=json.dumps(ch["flank_or_shell_parts"], sort_keys=True),
            nail_parts=json.dumps(ch["nail_parts"], sort_keys=True),
            orient_sole=ch["normal_orientation_share"]["sole"],
            orient_flank=ch["normal_orientation_share"]["flank"],
            orient_dorsal=ch["normal_orientation_share"]["dorsal"],
        )
        audit_rec = dict(command_set=label, trial=trial_name, case=case_name,
                         hold_patches=patches(v), triangle_audit=ta)
    return bucket, row, audit_rec


def _write_csv(path, rows):
    if not rows:
        return
    with path.open("w", newline="") as f:
        w = csv.DictWriter(f, list(rows[0]), lineterminator="\n")
        w.writeheader()
        w.writerows(rows)


def cmd_evaluate(args):
    rig = rigs.load("slim")
    trial_names = [t.name for t in load(rig, args.retuned)]
    jobs = []
    for label in ("prior_pads53", "retuned_plate57"):
        for t in trial_names:
            # Nominal assumed mu=0.25 & separate simulation-only assumed 95A soft_mu=0.55
            jobs.append(("nominal", label, t, "baseline_mu0.25", None, {}, True))
            jobs.append(("nominal", label, t, "assumed_95A_mu0.55", None,
                         dict(soft_mu=CONTACT["elastomer_friction"]), True))
            # +/-2 mm stress perturbations (in-distribution)
            for mm in (-2.0, 2.0):
                jobs.append(("stress_2mm", label, t, f"up_{mm:+g}mm", dict(up=mm), {}, False))
                jobs.append(("stress_2mm", label, t, f"along_{mm:+g}mm", dict(along=mm), {}, False))
                jobs.append(("stress_2mm", label, t, f"depth_{mm:+g}mm", dict(depth=mm), {}, False))
            # Held-out perturbations (+/-3 mm & diagonals, NEVER tuned on)
            for cname, skw in HELD_OUT:
                jobs.append(("holdout_3mm", label, t, cname, skw, {}, False))
            # Truthful controls
            jobs.append(("controls", label, t, "held_open", None, {}, False))
            jobs.append(("controls", label, t, "unpowered", None, dict(unpowered=True), False))
            jobs.append(("controls", label, t, "release", None, dict(release=True), False))
            jobs.append(("controls", label, t, "half_step", None, dict(dt=0.0005), False))
            jobs.append(("controls", label, t, "slick_mu0.08", None, dict(mu=CONTACT["slick_friction"]), False))
            jobs.append(("controls", label, t, "shake_2ms2", None, dict(shake=2.0), False))

    args.out.mkdir(parents=True, exist_ok=True)
    buckets = {"nominal": [], "stress_2mm": [], "holdout_3mm": [], "controls": []}
    audits_out = []
    with ProcessPoolExecutor(args.jobs, initializer=_eval_init,
                             initargs=(str(args.manifest), str(args.prior), str(args.retuned))) as pool:
        for bucket, row, ainfo in pool.map(_eval_one, jobs):
            buckets[bucket].append(row)
            if ainfo:
                audits_out.append(ainfo)
    for name, rows in buckets.items():
        _write_csv(args.out / f"{name}.csv", rows)

    neg = [r for r in buckets["controls"] if r["case"] in ("held_open", "unpowered")]
    neg_ok = all(not r["retained"] and r["end_lift_mm"] < 5 and r["wrist_lift_mm"] > 50
                 and (r["case"] != "unpowered" or r["peak_torque_Nm"] == 0) for r in neg)
    rel = [r for r in buckets["controls"] if r["case"] == "release"]
    rel_ok = all(not r["retained"] and r["end_normal_N"] < 0.02 and r["end_lift_mm"] < 15 for r in rel)
    summary = dict(
        variant="mechanical",
        total_runs=len(jobs),
        controls=dict(negative_controls=neg_ok, release_controls=rel_ok),
        audits=audits_out,
    )
    (args.out / "summary.json").write_text(json.dumps(summary, indent=2, allow_nan=False) + "\n")
    print(f"Evaluated {len(jobs)} runs. Controls: {summary['controls']}", flush=True)
    raise SystemExit(0 if (neg_ok and rel_ok) else 1)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest="cmd", required=True)

    p = sub.add_parser("plan")
    p.add_argument("--manifest", type=Path, required=True)
    p.add_argument("--trial", choices=tuple(PLATE_PLANS), required=True)
    p.add_argument("--start", type=Path, default=None)
    p.add_argument("--seconds", type=float, default=90.0)
    p.add_argument("--workers", type=int, default=2)
    p.add_argument("--seed", type=int, default=57)
    p.add_argument("--out", type=Path, required=True)

    e = sub.add_parser("evaluate")
    e.add_argument("--manifest", type=Path, required=True)
    e.add_argument("--prior", type=Path, required=True)
    e.add_argument("--retuned", type=Path, required=True)
    e.add_argument("--jobs", type=int, default=2)
    e.add_argument("--out", type=Path, required=True)

    args = parser.parse_args()
    if args.cmd == "plan":
        cmd_plan(args)
    else:
        cmd_evaluate(args)


if __name__ == "__main__":
    main()
