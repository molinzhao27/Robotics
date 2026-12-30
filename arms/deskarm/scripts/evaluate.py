"""Reproducible, headless evaluation. Sampling assumptions are in docs/SIMULATION.md."""

from __future__ import annotations

import json
from argparse import ArgumentParser
from pathlib import Path

import numpy as np

from deskarm.geometry import ROOT, inverse, tcp
from deskarm.grasp import Grasp, run_trial, trial_set
from deskarm.keypad import SwitchRig, press
from deskarm.plant import Plant
from deskarm.train import Policy


def trials(plant, policy, count, noise=False, grasp=Grasp(), seed=42, noise_seed=32):
    results = [
        run_trial(plant, policy, trial, grasp)
        for trial in trial_set(count, seed, noise_seed, noise)
    ]
    errors = [r["error_mm"] for r in results]
    return dict(
        trials=count,
        successes=sum(r["success"] for r in results),
        held=sum(r["held"] for r in results),
        incidental_contact=sum(bool(r["incidents"]) for r in results),
        median_error_mm=round(float(np.median(errors)), 3),
        worst_error_mm=max(errors),
        p95_error_mm=round(float(np.percentile(errors, 95)), 3),
        peak_nm=np.max([r["peak_nm"] for r in results], axis=0).tolist(),
        failures=[
            dict(trial=i, held=r["held"], error_mm=r["error_mm"], incidents=r["incidents"])
            for i, r in enumerate(results, start=1)
            if not r["success"]
        ],
    )


def moment(plant):
    # The straight reference violates the design windows and is only for load accounting.
    report = {}
    for name, q in [("straight_reference", np.zeros(6)), ("vertical_pick", inverse(235, 0, 14))]:
        plant.reset(q=q)
        lever = np.linalg.norm(tcp(q)[:2]) / 1000.0
        report[name] = dict(
            xy_lever_m=round(lever, 4),
            empty_nm=round(float(plant.d.qfrc_bias[1]), 4),
            with_18_g_nm=round(float(plant.d.qfrc_bias[1] + lever * 0.018 * 9.81), 4),
        )
    return report


def evaluate(count):
    plant = Plant(audit=True)
    policy = Policy.load(ROOT / "sim/tabletop.npz")
    print("Running nominal transfers with substep contact checks", flush=True)
    nominal = trials(plant, policy, count)
    print(nominal, flush=True)
    print("Repeating the same scenes with calibration and measurement errors", flush=True)
    stress = trials(plant, policy, count, True)
    print(stress, flush=True)
    rig = SwitchRig()
    buttons = [press(rig, i, cmd=policy) for i in range(1, 36)]
    return dict(
        seed=42,
        noise_seed=32,
        nominal=nominal,
        perturbed=stress,
        shoulder_gravity=moment(plant),
        switches=buttons,
    )


def main():
    p = ArgumentParser(description=__doc__)
    p.add_argument("--trials", type=int, default=100)
    p.add_argument("--out", type=Path, default=ROOT / "sim/results.json")
    args = p.parse_args()
    if args.trials <= 0:
        p.error("trial count must be positive")
    report = evaluate(args.trials)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(report, indent=2) + "\n")
    if report["nominal"]["successes"] < args.trials or not all(
        s["success"] for s in report["switches"]
    ):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
