"""Verify the hand and run the free-object experiments from hands/hand20."""
import argparse
import csv
from dataclasses import asdict
from hashlib import sha256
import json
from pathlib import Path

import mujoco as mj
import numpy as np

from handcad import skeleton as sk
from .cad_replay import hulls
from .grasp import END, HOLD, TRIALS, simulate
from .mass import DRIVE, HERE, PARAM
from .metrics import bearing_rows, cases, score, trajectory
from .model import calibration, hand, mass_options, xml
from .rig_checks import motion_screen, verify


def _json(path, data):
    path.write_text(json.dumps(data, indent=2, allow_nan=False) + "\n")


def _csv(path, rows):
    with path.open("w", newline="") as stream:
        writer = csv.DictWriter(stream, list(rows[0]), lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


def _digest(path):
    return sha256(path.read_bytes()).hexdigest()


def _run_trials(inertials, manifest, out, full_hull=False):
    rows, frames, bearings = [], [], []
    reports = {}
    modes = {"proxy": None}
    if manifest:
        modes["hull"] = hulls(manifest)
    for mode, cad in modes.items():
        reports[mode] = {}
        for trial in TRIALS:
            for case, obj, options in cases(trial, friction_steps=bool(cad and full_hull)):
                # Match the key controls and integration check on the actual
                # per-part hulls. Location, mass and material sweeps are optional.
                if cad and not full_hull and case not in ("baseline", "held_open", "unpowered", "half_step", "slick"):
                    continue
                v = simulate(inertials, obj, cad_contacts=cad, **options)
                row = dict(surface=mode, **score(obj, case, v))
                rows.append(row)
                if case != "baseline":
                    continue
                print(f"{mode:5} {trial.name:11} lift {row['end_lift_mm']:7.2f} mm, "
                      f"slip {row['max_slip_mm']:6.2f} mm, turn {row['max_rotation_deg']:6.1f} deg, "
                      f"{'retained' if row['retained'] else 'failed ' + row['failed']}", flush=True)
                frames.extend(dict(surface=mode, **entry) for entry in trajectory(obj, case, v))
                bearings.extend(dict(surface=mode, **entry) for entry in bearing_rows(trial.name, v))
                reports[mode][trial.name] = dict(
                    outcome=row, palm_quat_wxyz=v["palm_quat"].round(9).tolist(),
                    drive_screen_50Hz=motion_screen(v["q"][::20]), hold_patches=v["patches"],
                )
    _csv(out / "grasps.csv", rows)
    _csv(out / "trajectories.csv", frames)
    _csv(out / "reactions.csv", bearings)
    controls = [r for r in rows if r["case"] in ("unpowered", "held_open")]
    sanity = all(not r["retained"] and r["end_lift_mm"] < 5 and r["wrist_lift_mm"] > 50
                 and (r["case"] != "unpowered" or r["peak_torque_Nm"] == 0) for r in controls)
    return reports, sanity


def run(args):
    out = args.out
    out.mkdir(parents=True, exist_ok=True)
    inertials = calibration(args)
    _json(out / "inertials.json", inertials)
    model_file = out / "hand.xml"
    model_file.write_text(xml(hand(inertials)))
    m = mj.MjModel.from_xml_path(str(model_file))
    checks, commands = verify(m)
    _csv(out / "commands.csv", commands)
    report = dict(
        mujoco=mj.__version__, numpy=np.__version__,
        hand_sha256=_digest(model_file), inertials_sha256=_digest(out / "inertials.json"),
        assumptions_sha256=_digest(HERE / "assumptions.json"),
        current_skeleton_sha256=sha256(json.dumps(sk.CONFIG, sort_keys=True).encode()).hexdigest(),
        mass_g=inertials["info"]["total_g"], mass_basis=inertials["info"]["source"],
        rated_output_Nm=DRIVE["rated_torque_Nm"], servo=PARAM["output_servo"],
        contact=PARAM["contact"], hold_s=END-HOLD, digit_order=sk.DIGITS,
        rig=checks, setups=[asdict(tr) for tr in TRIALS],
    )
    report["experiments"], sanity = _run_trials(inertials, args.manifest, out, args.full_hull)
    report["negative_controls"] = sanity
    _json(out / "summary.json", report)
    print(f"Rig checks {checks['checks']}, negative controls {sanity}, output {out}")
    # A failed lift is a reported experimental result. Broken controls, FK,
    # stability or a negative control that lifts invalidate the experiment.
    return all(checks["checks"].values()) and sanity


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    mass_options(parser)
    parser.add_argument("--full-hull", action="store_true",
                        help="With --manifest, run every sensitivity on the CAD hulls too")
    parser.add_argument("--out", type=Path, default=HERE / ".work" / "run")
    raise SystemExit(not run(parser.parse_args()))
