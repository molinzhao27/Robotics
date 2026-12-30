"""Learn a five-parameter grasp by the cross-entropy method in MuJoCo.

Each round shares a fresh set of scenes across candidates. The highest scoring
quarter updates the sampling distribution. No analytic inverse, privileged
pose or known servo bias is available to the controller during a rollout.
"""

from __future__ import annotations

import json
from argparse import ArgumentParser
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict
from functools import lru_cache
from pathlib import Path

import numpy as np

from .geometry import ROOT
from .grasp import LIMITS, Grasp, run_trial, trial_set
from .plant import Plant
from .train import Policy


@lru_cache(None)
def agent(file):
    # Each process has its own MuJoCo state. Every rollout begins with a full reset.
    return Plant(audit=True), Policy.load(file)


def score(job):
    file, grasp, scenes = job
    plant, policy = agent(file)
    results = [run_trial(plant, policy, t, grasp) for t in scenes]
    reward = np.mean(
        [
            5 * r["success"]
            + 1.5 * r["held"]
            - 3 * bool(r["incidents"])
            - min(r["error_mm"] / 20, 2)
            - 0.15 * (r["peak_nm"][5] / 0.065) ** 2
            for r in results
        ]
    )
    return dict(
        grasp=asdict(grasp),
        score=round(float(reward), 7),
        successes=sum(r["success"] for r in results),
        incidental_contact=sum(bool(r["incidents"]) for r in results),
    )


def tune(file, seed, rounds, candidates, scenes, evaluate=map):
    if min(rounds, scenes) < 1 or candidates < 4 or seed < 0:
        raise ValueError("need positive rounds and scenes, 4+ candidates, nonnegative seed")
    rng = np.random.default_rng(seed)
    elite = max(2, candidates // 4)
    scale = np.ptp(LIMITS, axis=1)
    mean = LIMITS.mean(axis=1)
    deviation = scale * 0.30
    baseline = np.array(list(asdict(Grasp()).values()))
    champion = baseline
    history = []
    for i in range(rounds):
        tests = list(trial_set(scenes, *map(int, rng.integers(10000, 2**31, size=2))))
        samples = rng.normal(mean, deviation, size=(candidates, len(LIMITS)))
        samples[0] = baseline
        samples[1] = champion if i else mean
        # The hook sweeps an arc. Candidate 2 checks a wider opening
        # with enough free space on the fixed side for approach error.
        if i == 0:
            samples[2] = np.array([39.6, 21.5, 17.4, 17.1, 6.55])
        samples = np.clip(samples, *LIMITS.T).round(2)
        population = [(file, Grasp(*v.tolist()), tests) for v in samples]
        results = list(evaluate(score, population))
        winners = np.argsort([-r["score"] for r in results], kind="stable")[:elite]
        champion = samples[winners[0]]
        mean = 0.2 * mean + 0.8 * samples[winners].mean(axis=0)
        deviation = np.maximum(
            0.035 * scale, 0.25 * deviation + 0.75 * samples[winners].std(axis=0)
        )
        record = dict(
            round=i + 1, baseline=results[0], best=results[winners[0]], mean=mean.round(3).tolist()
        )
        history.append(record)
        print(json.dumps(record), flush=True)
    return dict(
        format="deskarm-claw-2",
        grasp=history[-1]["best"]["grasp"],
        seed=seed,
        scenes_per_candidate=scenes,
        rounds=rounds,
        candidates=candidates,
        rollouts=scenes * rounds * candidates,
        history=history,
    )


def main():
    p = ArgumentParser(description=__doc__)
    p.add_argument("--policy", type=Path, default=ROOT / "sim/tabletop.npz")
    p.add_argument("--out", type=Path, default=Path("runs/grasp.json"))
    p.add_argument("--rounds", type=int, default=4)
    p.add_argument("--candidates", type=int, default=12)
    p.add_argument("--scenes", type=int, default=32)
    p.add_argument("--seed", type=int, default=8175)
    p.add_argument("--workers", type=int, default=1)
    a = p.parse_args()
    if a.workers < 1 or a.out.suffix != ".json":
        p.error("use one or more workers and a .json output")
    args = (a.policy, a.seed, a.rounds, a.candidates, a.scenes)
    if a.workers > 1:
        with ProcessPoolExecutor(max_workers=min(a.workers, a.candidates)) as pool:
            report = tune(*args, evaluate=pool.map)
    else:
        report = tune(*args)
    a.out.parent.mkdir(exist_ok=True, parents=True)
    a.out.write_text(json.dumps(report, indent=2) + "\n")
    print(f"Saved {a.out} after {report['rollouts']} simulated attempts", flush=True)


if __name__ == "__main__":
    main()
