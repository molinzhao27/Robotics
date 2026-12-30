"""Evaluate two cube strategies on exactly the same held-out poses and offsets."""

from __future__ import annotations

import json
from argparse import ArgumentParser
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

from deskarm.geometry import ROOT
from deskarm.grasp import Grasp
from deskarm.plant import Plant
from deskarm.train import Policy
from scripts.evaluate import trials


def evaluate_batch(spec):
    profile, noisy, count, seed, noise_seed, policy_file = spec
    sim = Plant(audit=True)
    return trials(sim, Policy.load(policy_file), count, noisy, profile, seed, noise_seed)


def main():
    p = ArgumentParser(description=__doc__)
    p.add_argument("--grasp", type=Path, default=ROOT / "sim/grasp.json")
    p.add_argument("--policy", type=Path, default=ROOT / "sim/tabletop.npz")
    p.add_argument("--trials", type=int, default=100)
    p.add_argument("--seed", type=int, default=1101)
    p.add_argument("--noise-seed", type=int, default=1102)
    p.add_argument("--out", type=Path, default=Path("runs/compare.json"))
    p.add_argument("--workers", type=int, default=1)
    a = p.parse_args()
    if a.trials < 1 or a.workers < 1:
        p.error("use positive trial and worker counts")
    options = dict(original=Grasp(), learned=Grasp.load(a.grasp))
    jobs = {
        (label, noise): (profile, noise, a.trials, a.seed, a.noise_seed, a.policy)
        for label, profile in options.items()
        for noise in [False, True]
    }
    if a.workers == 1:
        scores = list(map(evaluate_batch, jobs.values()))
    else:
        with ProcessPoolExecutor(max_workers=min(a.workers, len(jobs))) as pool:
            scores = list(pool.map(evaluate_batch, jobs.values()))
    result = dict(seed=a.seed, noise_seed=a.noise_seed, original={}, learned={})
    for (label, noise), score in zip(jobs, scores):
        result[label]["perturbed" if noise else "nominal"] = score
    a.out.parent.mkdir(exist_ok=True, parents=True)
    contents = json.dumps(result, indent=2) + "\n"
    print(contents)
    a.out.write_text(contents)


if __name__ == "__main__":
    main()
