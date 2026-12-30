"""Top-down block transfer. The block moves only through contact in MuJoCo."""

from __future__ import annotations

import json
from argparse import ArgumentParser

import numpy as np

from .geometry import ECC, inverse
from .grasp import Grasp
from .plant import Plant, Task, playback, sample
from .settings import PERIOD


def expert(x, y, z, yaw, width):
    """Roll cancels base yaw when the approach is vertical."""
    # At vertical pitch the offset from the roll bearing to the pads
    # points along the closing direction. Find the actual base bearing.
    u, v = x - ECC * np.sin(yaw), y + ECC * np.cos(yaw)
    rho = np.hypot(u, v)
    if rho <= ECC:
        raise ValueError("outside vertical workspace")
    az = np.arctan2(v, u) - np.arcsin(ECC / rho)
    return inverse(x, y, z, roll=az - yaw, width=width)


def path(task, grasp=Grasp()):
    x, y = task.start
    u, v = task.goal
    a = task.yaw
    # Approach with clearance on both sides. The fixed jaw advances with
    # the arm during closure. Back it away again before retracting.
    held = grasp.hold_mm
    approach = grasp.approach_mm
    dx, dy = approach * np.sin(a), -approach * np.cos(a)
    current = np.array([200.0, 0.0, 70.0, 0.0, 24.0])
    for name, seconds, end in [
        ("align", 1.35, (x + dx, y + dy, 70, a, grasp.open_mm)),
        ("descend", 1.25, (x + dx, y + dy, grasp.pick_mm, a, grasp.open_mm)),
        ("grasp", 0.65, (x, y, grasp.pick_mm, a, held)),
        ("lift", 1.25, (x, y, 70, a, held)),
        ("carry", 1.9, (u, v, 70, 0, held)),
        ("lower", 1.25, (u, v, grasp.place_mm, 0, held)),
        ("release", 0.65, (u, v - approach, grasp.place_mm, 0, grasp.open_mm)),
        ("withdraw", 1.25, (u, v - approach, 70, 0, grasp.open_mm)),
    ]:
        end = np.asarray(end)
        count = round(seconds / PERIOD)
        for i in range(1, count + 1):
            t = min(1, i / (count - 7))
            smooth = t**3 * (10 + t * (-15 + 6 * t))
            yield name, current + (end - current) * smooth
        current = end


def transfer(
    plant, task=Task(), policy=expert, hook=None, verbose=False, *, estimate=None, grasp=Grasp()
):
    plant.reset(task)
    prev = None
    for name, target in path(estimate if estimate is not None else task, grasp):
        q = policy(*target)
        touch = plant.tick(q)
        if verbose and name != prev:
            print(
                f"{name:9} TCP {plant.tcp.round(2)}   gap {plant.width:.2f}   "
                f"block {plant.block.round(2)}   pads {len(touch)}"
            )
        if hook:
            hook()
        prev = name
    return plant.metrics()


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--view", action="store_true")
    parser.add_argument("--trials", type=int, default=1)
    parser.add_argument("--seed", type=int, default=17)
    parser.add_argument("--policy", help="trained .npz inverse policy")
    parser.add_argument("--verbose", action="store_true")
    parser.add_argument("--grasp", help="optional simulation-only .json grasp profile")
    args = parser.parse_args()
    grasp = Grasp.load(args.grasp) if args.grasp else Grasp()
    if args.trials < 1:
        parser.error("trials must be positive")
    policy = expert
    if args.policy:
        from .train import Policy

        policy = Policy.load(args.policy)
    plant = Plant(audit=True)
    rng = np.random.default_rng(args.seed)
    with playback(plant, args.view) as hook:
        results = []
        for _ in range(args.trials):
            task = sample(rng) if args.trials > 1 else Task()
            results.append(transfer(plant, task, policy, hook, args.verbose, grasp=grasp))
    if len(results) == 1:
        print(json.dumps(results[0], indent=2))
    else:
        print(
            json.dumps(
                {
                    "trials": len(results),
                    "successes": sum(r["success"] for r in results),
                    "worst_error_mm": max(r["error_mm"] for r in results),
                    "peak_nm": np.max([r["peak_nm"] for r in results], axis=0).tolist(),
                    "first_failures": [r for r in results if not r["success"]][:2],
                },
                indent=2,
            )
        )
    if not all(r["success"] for r in results):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
