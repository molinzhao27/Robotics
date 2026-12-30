"""Reproduce one numbered scene from a comparison, including its injected errors."""

from __future__ import annotations

import json
from argparse import ArgumentParser
from itertools import islice
from pathlib import Path

import numpy as np

from deskarm.demo import transfer
from deskarm.geometry import ROOT
from deskarm.grasp import Grasp, trial_set
from deskarm.plant import Plant, playback
from deskarm.train import Policy


def replay(number, *, report, policy, profile, original=False, nominal=False, view=False):
    """Replay the 1-based scene without assuming the run is a success."""
    label = "original" if original else "learned"
    conditions = "nominal" if nominal else "perturbed"
    summary = report[label][conditions]
    if not 1 <= number <= summary["trials"]:
        raise ValueError(f"choose a trial from 1 to {summary['trials']}")
    scenes = trial_set(number, report["seed"], report["noise_seed"], not nominal)
    task, estimate, bias = next(islice(scenes, number - 1, None))
    plant = Plant(audit=True)
    plant.reset(task)
    events = []
    seen = set()
    with playback(plant, view) as draw:

        def capture():
            new = plant.incidents - seen
            if new:
                events.append(dict(time_s=round(plant.d.time, 3), incidents=sorted(new)))
                seen.update(new)
            draw()

        result = transfer(
            plant,
            task,
            lambda *goal: policy(*goal) + bias,
            hook=capture,
            estimate=estimate,
            grasp=Grasp() if original else profile,
        )
    expected = next((r for r in summary["failures"] if r["trial"] == number), None)
    return dict(
        trial=number,
        controller=label,
        conditions=conditions,
        start_mm=task.start,
        estimate_mm=estimate.start,
        goal_mm=task.goal,
        yaw_error_rad=round(estimate.yaw - task.yaw, 5),
        drive_offset_deg=np.degrees(bias).round(4).tolist(),
        first_seen_at_control_ticks=events,
        recorded_success=expected is None,
        replay=result,
    )


def main():
    p = ArgumentParser(description=__doc__)
    p.add_argument("trial", type=int)
    p.add_argument("--original", action="store_true", help="use the default grasp")
    p.add_argument("--nominal", action="store_true", help="omit injected errors")
    p.add_argument("--view", action="store_true")
    p.add_argument("--report", type=Path, default=ROOT / "sim/comparison.json")
    p.add_argument("--policy", type=Path, default=ROOT / "sim/tabletop.npz")
    p.add_argument("--grasp", type=Path, default=ROOT / "sim/grasp.json")
    args = p.parse_args()
    try:
        data = replay(
            args.trial,
            report=json.loads(args.report.read_text()),
            policy=Policy.load(args.policy),
            profile=Grasp.load(args.grasp),
            nominal=args.nominal,
            original=args.original,
            view=args.view,
        )
    except ValueError as exc:
        p.error(str(exc))
    print(json.dumps(data, indent=2))


if __name__ == "__main__":
    main()
