"""Tip a free block onto its side in the air, return it upright, and turn it on the desk.

The wrist tips through a quarter-turn around its own pivot. A second, distinct
motion turns the block in the plane of the desk before setting it down. No weld,
scripted block motion or special force is used. The start and goal lie inside a small audited region.
"""

from __future__ import annotations

import json
from argparse import ArgumentParser
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from .demo import expert
from .geometry import HIGH, LOW
from .plant import Plant, Task, playback
from .settings import HOME, PERIOD

DEMO = Task(start=(185.0, 0.0), goal=(185.0, 80.0), mass_g=7.0, friction=1.15)
QUARTER_TURN = np.pi / 2


def path(task=DEMO):
    """Smooth joint-space segments with the aperture held throughout the turn."""
    x, y = task.start
    u, v = task.goal
    a = task.yaw
    hold = 21.5

    def vertical(x, y, z, a, width=hold, approach=False):
        if approach:
            x += 4.5 * np.sin(a)
            y -= 4.5 * np.cos(a)
        return expert(x, y, z, a, width)

    up = vertical(181.0, 0.0, 66.0, 0)
    tilted = up.copy()
    tilted[3] += QUARTER_TURN
    end = a + QUARTER_TURN
    current = HOME.copy()
    for phase, seconds, destination in (
        ("align", 1.35, vertical(x, y, 66, a, 37.0, True)),
        ("descend", 1.25, vertical(x, y, 15.5, a, 37.0, True)),
        ("grasp", 0.68, vertical(x, y, 15.5, a)),
        ("lift", 1.35, vertical(x, y, 66, a)),
        ("centre", 1.5, up),
        ("tip", 3.20, tilted),
        ("sideways", 0.72, tilted),
        ("untilt", 3.20, up),
        ("turn", 2.40, vertical(u, v, 66, end)),
        ("turned", 0.5, vertical(u, v, 66, end)),
        ("lower", 1.25, vertical(u, v, 15.5, end)),
        ("release", 0.68, vertical(u, v, 15.5, end, 37.0, True)),
        ("withdraw", 1.25, vertical(u, v, 66, end, 37.0, True)),
    ):
        if np.any(destination < LOW - 1e-8) or np.any(destination > HIGH + 1e-8):
            raise ValueError(f"Joint limit in {phase}")
        count = round(seconds / PERIOD)
        for i in range(1, count + 1):
            t = min(1, i / (count - 7))
            smooth = t**3 * (10 + t * (-15 + 6 * t))
            yield phase, current + (destination - current) * smooth
        current = destination


def errors(plant, expected):
    measured = plant.d.body("block").xmat.reshape(3, 3)
    return float(np.degrees(Rotation.from_matrix(measured @ expected.T).magnitude()))


def run(plant, task=DEMO, hook=None):
    plant.reset(task)
    side = []
    yaw = []
    lost = 0
    height = 1e6
    horizontal = Rotation.from_euler("y", -QUARTER_TURN).as_matrix()
    turned = Rotation.from_euler("z", task.yaw + QUARTER_TURN).as_matrix()
    for phase, target in path(task):
        touching = plant.tick(target)
        if phase in ("centre", "tip", "sideways", "untilt", "turn", "turned"):
            lost += int(len(touching) < 2)
            height = min(plant.block[2], height)
        if phase == "sideways":
            side.append(errors(plant, horizontal))
        if phase == "turned":
            yaw.append(errors(plant, turned))
        if hook:
            hook(phase)
    base = plant.metrics()
    final = errors(plant, turned)
    base.update(
        success=bool(
            base["success"]
            and max(side) < 5
            and max(yaw) < 5
            and final < 6
            and height > 42
            and not lost
        ),
        pitch_hold_error_deg=round(max(side), 3),
        turned_hold_error_deg=round(max(yaw), 3),
        final_angle_error_deg=round(final, 3),
        min_carry_z_mm=round(float(height), 2),
        missing_pad_ticks=lost,
    )
    return base


def suite(count=32, seed=902):
    rng = np.random.default_rng(seed)
    plant = Plant(audit=True)
    outcomes = []
    for i in range(count):
        task = Task(
            (rng.uniform(169, 204), rng.uniform(-30, 20)),
            (rng.uniform(165, 202), rng.uniform(78, 99)),
            yaw=rng.uniform(-0.15, 0.12),
            mass_g=rng.uniform(6, 18),
            friction=rng.uniform(0.68, 1.25),
        )
        outcomes.append(run(plant, task))
    return dict(
        seed=seed,
        trials=count,
        successes=sum(v["success"] for v in outcomes),
        incidents=sum(bool(v["incidents"]) for v in outcomes),
        max_peak_nm=np.max([v["peak_nm"] for v in outcomes], axis=0).tolist(),
        worst_pitch_deg=max(v["pitch_hold_error_deg"] for v in outcomes),
        worst_turn_deg=max(v["final_angle_error_deg"] for v in outcomes),
        failures=[dict(index=i, **v) for i, v in enumerate(outcomes) if not v["success"]][:5],
    )


if __name__ == "__main__":
    p = ArgumentParser(description=__doc__)
    p.add_argument("--view", action="store_true")
    p.add_argument("--trials", type=int, default=0)
    p.add_argument("--seed", type=int, default=902)
    p.add_argument("--out", type=Path)
    a = p.parse_args()
    plant = Plant(audit=True)
    with playback(plant, a.view) as draw:
        result = {"demo": run(plant, hook=lambda phase: draw())}
    if a.trials:
        result["randomized"] = suite(a.trials, a.seed)
    doc = json.dumps(result, indent=2) + "\n"
    if a.out:
        a.out.parent.mkdir(parents=True, exist_ok=True)
        a.out.write_text(doc)
    print(doc)
