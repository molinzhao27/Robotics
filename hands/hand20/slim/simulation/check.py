"""Verify the rig, then run every free-object pickup and its controls.

    python -m slim.simulation.check --out .work/proxy
    python -m slim.build --variant mechanism --final --out .work/neutral
    python -m slim.simulation.check --manifest .work/neutral/manifest.json --out .work/full
"""
import argparse
from concurrent.futures import ProcessPoolExecutor
import csv
from dataclasses import asdict
from hashlib import sha256
import json
from pathlib import Path

import mujoco as mj
import numpy as np

from simulation.model import xml
from . import rig as rigs
from .grasp import END, HOLD, load, patches, simulate
from .inertia import read_manifest
from .model import calibration, hand, options
from .rig import CONTACT, DRIVE, HERE, SERVO
from .score import CONTROLS, cases, reactions, score, trajectory
from .verify import drive_screen, verify

SURFACES = ("proxy", "hull", "slab")
SHORT = ("baseline", *CONTROLS, "release")
_STATE = {}


def _json(path, data):
    path.write_text(json.dumps(data, indent=2, allow_nan=False) + "\n")


def _csv(path, rows):
    with path.open("w", newline="") as stream:
        writer = csv.DictWriter(stream, list(rows[0]), lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


def _start(rig, inertials, manifest, provisional, grasps):
    rig = rigs.load(rig)
    data = read_manifest(rig, manifest, provisional=provisional) if manifest else None
    _STATE.update(rig=rig, inertials=inertials, data=data, trials={t.name: t for t in load(rig, grasps)}, cad={})


def _cad(surface):
    if surface not in _STATE["cad"]:
        from .replay import contacts, pieces
        _STATE["cad"][surface] = contacts(_STATE["rig"], pieces(_STATE["data"], surface))
    return _STATE["cad"][surface]


def _job(surface, name, case):
    """One independent simulation. Order and process count cannot change it."""
    rig, trial = _STATE["rig"], _STATE["trials"][name]
    obj, opts = next((o, k) for c, o, k in cases(trial) if c == case)
    v = simulate(rig, _STATE["inertials"], obj, cad=None if surface == "proxy" else _cad(surface), **opts)
    row = dict(surface=surface, **score(rig, obj, case, v))
    if case == "soft_pads" and surface == "slab":
        from .audit import Solids, audit
        return row, dict(soft_audit=dict(outcome=row, hold_patches=patches(v),
                                         support_touch_first_s=v["brushed"],
                                         triangle_audit=audit(rig, Solids(_STATE["data"]), obj, v)))
    if case != "baseline":
        return row, None
    tag = lambda items: [dict(surface=surface, **r) for r in items]
    extra = dict(frames=tag(trajectory(rig, obj, case, v)), reactions=tag(reactions(rig, name, v)),
                 report=dict(outcome=row, palm_quat_wxyz=v["palm_quat"].round(9).tolist(),
                             drive_screen_50Hz=drive_screen(rig, v["q"][::20]), hold_patches=patches(v),
                             support_touch_first_s=v["brushed"],
                             deepest_self_contacts_mm={" / ".join(k): round(x, 3) for k, x in v["self_pairs"].items()}))
    if surface == "slab":
        from .audit import Solids, audit
        extra["report"]["triangle_audit"] = audit(rig, Solids(_STATE["data"]), obj, v)
    return row, extra


def _inputs(rig, manifest):
    """Short hashes of the geometry sources and the export, so a result names its exact revision."""
    root = Path(rig.sk.__file__).parent
    files = {p.name: p for p in sorted(root.glob("*.py")) if p.name != "__init__.py"}
    for cand in (root / "architecture" / "profile.json", root / "profile.json"):
        if cand.is_file():
            files["profile.json"] = cand
            break
    if manifest:
        files["export manifest"] = Path(manifest)
    return {k: sha256(p.read_bytes()).hexdigest()[:16] for k, p in files.items() if p.is_file()}


def run(args):
    rig, inertials, data = calibration(args)
    if args.expect_variant and (data is None or data["variant"] != args.expect_variant):
        got = None if data is None else data["variant"]
        raise SystemExit(f"Expected manifest variant {args.expect_variant!r}, got {got!r}")
    out = args.out
    out.mkdir(parents=True, exist_ok=True)
    _json(out / "inertials.json", inertials)
    text = xml(hand(rig, inertials))
    (out / "hand.xml").write_text(text)
    checks, commands = verify(rig, mj.MjModel.from_xml_string(text))
    _csv(out / "commands.csv", commands)
    trials = load(rig, args.grasps)
    surfaces = args.surface or (SURFACES if data else SURFACES[:1])
    if data is None and set(surfaces) != {"proxy"}:
        raise SystemExit("hull and slab need --manifest")
    jobs = [(s, t.name, c) for s in surfaces for t in trials for c, *_ in cases(t)
            if (s != "hull" or c in SHORT) and (not args.quick or c in SHORT)]
    rows, frames, loads, reports, soft_reports = [], [], [], {s: {} for s in surfaces}, {}
    init = (rig.name, inertials, args.manifest, args.provisional, args.grasps)
    with ProcessPoolExecutor(args.jobs, initializer=_start, initargs=init) as pool:
        for (surface, name, case), (row, extra) in zip(jobs, pool.map(_job, *zip(*jobs))):
            rows.append(row)
            if extra and "soft_audit" in extra:
                soft_reports[name] = extra["soft_audit"]
            elif extra:
                frames += extra["frames"]
                loads += extra["reactions"]
                reports[surface][name] = extra["report"]
                print(f"{surface:5} {name:11} lift {row['end_lift_mm']:7.2f} mm, slip {row['max_slip_mm']:6.2f} mm, "
                      f"turn {row['max_rotation_deg']:5.1f} deg, "
                      f"{'retained' if row['retained'] else 'failed ' + row['failed']}", flush=True)
    _csv(out / "grasps.csv", rows)
    _csv(out / "trajectories.csv", frames)
    _csv(out / "reactions.csv", loads)
    controls = [r for r in rows if r["case"] in CONTROLS]
    sane = all(not r["retained"] and r["end_lift_mm"] < 5 and r["wrist_lift_mm"] > 50
               and (r["case"] != "unpowered" or r["peak_torque_Nm"] == 0) for r in controls)
    releases = [r for r in rows if r["case"] == "release"]
    release_ok = all(not r["retained"] and r["end_normal_N"] < 0.02 and r["end_lift_mm"] < 15 for r in releases)
    _json(out / "summary.json", dict(
        rig=rig.name, provisional=inertials["info"]["provisional"], mass_basis=inertials["info"]["source"],
        profile_schema=rig.sk.CONFIG["schema"], geometry_id=rig.geometry_id(), mass_g=inertials["info"]["total_g"],
        pose_rules=["slim.profile.motion_warnings", "slim.fingers.feasible"][:1 + bool(rig.links_rule)]
        if rig.name == "slim" else ["handcad.skeleton.motion_warnings"],
        placeholder_modules=(data or {}).get("standin_modules", []),
        placeholder_parts=sum(bool(p["meta"].get("standin")) for p in (data or {"parts": []})["parts"]),
        trial_pads=bool((data or {}).get("trial_pads")),
        inputs_sha256_16=_inputs(rig, args.manifest),
        mujoco=mj.__version__, numpy=np.__version__,
        sha256={k: sha256(p.read_bytes()).hexdigest() for k, p in (
            ("hand", out / "hand.xml"), ("inertials", out / "inertials.json"),
            ("assumptions", HERE / "assumptions.json"), ("grasps", args.grasps or HERE / "grasps.json"))},
        servo=SERVO, contact=CONTACT, rated_output_Nm=DRIVE["rated_torque_Nm"], hold_s=END - HOLD,
        digit_order=rig.sk.DIGITS, rig_checks=checks, setups=[asdict(t) for t in trials],
        retained={s: {t.name: [r["case"] for r in rows if r["retained"] and r["surface"] == s and r["trial"] == t.name]
                      for t in trials} for s in surfaces},
        experiments=reports, soft_pads_slab_audit=soft_reports,
        negative_controls=sane, release_controls=release_ok))
    print(f"Rig checks {checks['checks']}, negative controls {sane}, release controls {release_ok}")
    # A dropped object is a result. A broken rig or a control that lifts/sticks is a failure.
    return all(checks["checks"].values()) and sane and release_ok


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    options(parser)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--surface", action="append", choices=SURFACES, help="repeat to select, default all available")
    parser.add_argument("--expect-variant", choices=("mechanism", "mechanical"), default=None,
                        help="fail unless the manifest variant matches this exact value")
    parser.add_argument("--quick", action="store_true", help="nominal runs and negative controls only")
    parser.add_argument("--grasps", type=Path, help="another tuned set, default grasps.json beside this file")
    parser.add_argument("--jobs", type=int, default=2)
    raise SystemExit(not run(parser.parse_args()))


if __name__ == "__main__":
    main()
