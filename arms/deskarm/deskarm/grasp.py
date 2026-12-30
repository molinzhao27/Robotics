"""Millimetre parameters for a 24 mm practice cube. Bounded to a simulation exercise."""

from __future__ import annotations

import json
from dataclasses import dataclass, fields, replace
from pathlib import Path

import numpy as np

from .plant import sample

LIMITS = np.array([[34, 40], [19.5, 23.4], [14.0, 18.0], [14.0, 18.5], [3.75, 8.25]], dtype=float)


@dataclass(frozen=True)
class Grasp:
    open_mm: float = 37.0
    hold_mm: float = 21.5
    pick_mm: float = 15.5
    place_mm: float = 15.5
    approach_mm: float = 4.5

    def __post_init__(self):
        for field, (lo, hi) in zip(fields(self), LIMITS):
            v = getattr(self, field.name)
            if not isinstance(v, (int, float)) or not lo <= v <= hi:
                raise ValueError(f"invalid {field.name} in grasp profile")

    @classmethod
    def load(cls, file):
        raw = json.loads(Path(file).read_text())
        keys = {k.name for k in fields(cls)}
        if not isinstance(raw, dict) or not isinstance(raw.get("grasp"), dict):
            raise ValueError("invalid grasp profile")
        if raw.get("format") == "deskarm-claw-1":
            keys.remove("approach_mm")
        elif raw.get("format") != "deskarm-claw-2":
            raise ValueError("incompatible grasp version")
        if set(raw["grasp"]) != keys:
            raise ValueError("incompatible grasp profile")
        return cls(**raw["grasp"])


def trial_set(count, seed=42, noise_seed=32, noisy=True):
    """Paired evaluation scenes with independent pose and fixed per-drive offsets."""
    scenes = np.random.default_rng(seed)
    sensor = np.random.default_rng(noise_seed)
    for _ in range(count):
        task = sample(scenes)
        if not noisy:
            yield task, task, np.zeros(6)
            continue
        estimate = replace(
            task,
            start=tuple(np.array(task.start) + sensor.normal(0, 2, 2)),
            yaw=task.yaw + np.clip(sensor.normal(0, 0.035), -0.11, 0.11),
        )
        yield task, estimate, np.radians(sensor.normal(0, 0.50, 6))


def run_trial(plant, policy, trial, grasp):
    from .demo import transfer

    task, estimate, bias = trial

    def controller(*target):
        return policy(*target) + bias

    return transfer(plant, task, controller, estimate=estimate, grasp=grasp)
