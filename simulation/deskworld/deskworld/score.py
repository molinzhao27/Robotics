"""Let a trained controller drive the simulated arm on new desks, and count what it gets done.

    uv run --group train python -m deskworld.score runs/main/last.pt
    ... --held placement look camera object    laptops, colours and views training never drew
    ... --candidates 1                         without imagining, to see what the JEPA part adds

Two controllers scored with the same --seed face the same desks.
"""

from __future__ import annotations

import argparse
import json
from collections import deque
from multiprocessing import get_context

import numpy as np
import torch

from .data import PAST
from .env import Desk
from .model import batch_of
from .randomize import HELD
from .train import load


def drive(model, env, seed, candidates, run, device):
    """One attempt. Plans 16 moves, makes the first `run`, looks again."""
    torch.manual_seed(seed)
    obs, info = env.reset(seed=seed)
    past, over = deque([np.zeros(6, np.float32)] * PAST, PAST), False
    while not over:
        b = batch_of([obs], [np.stack(past)], env.cameras, device)
        for action in model.act(b, candidates)[0].float().cpu().numpy()[:run]:
            obs, _, done, cut, info = env.step(action)
            past.append(action)
            over = done or cut
            if over:
                break
    return dict(task=env.task, seed=seed, ok=info["success"], seconds=env.steps / 10,
                bad=info["bad_contact"][:2], typed=info["typed"][:4], goal=env.goal)


def work(job):
    a, task, seeds = job
    device = ("cuda" if torch.cuda.is_available()
              else "mps" if torch.backends.mps.is_available() else "cpu")
    torch.set_num_threads(1)
    model, env, rows = load(a.checkpoint, device), Desk(task, held=a.held), []
    for seed in seeds:
        rows.append(drive(model, env, seed, a.candidates, a.run, device))
    env.close()
    return rows


def main():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("checkpoint")
    p.add_argument("--tasks", nargs="+", default=["press", "move"], choices=["press", "move"])
    p.add_argument("--n", type=int, default=100, help="attempts per task")
    p.add_argument("--held", nargs="*", default=[], choices=HELD)
    p.add_argument("--candidates", type=int, default=32)
    p.add_argument("--run", type=int, default=4, help="moves made before looking again")
    p.add_argument("--seed", type=int, default=10**6)
    p.add_argument("--workers", type=int, default=3)
    a = p.parse_args()
    seeds = np.arange(a.seed, a.seed + a.n)
    jobs = [(a, t, s.tolist()) for t in a.tasks
            for s in np.array_split(seeds, min(a.n, max(1, a.workers * 4)))]
    rows = []
    with get_context("spawn").Pool(a.workers) as pool:
        for done in pool.imap_unordered(work, jobs):
            rows += done
            for r in done:
                print(json.dumps(r), flush=True)
    for t in a.tasks:
        won = [r["ok"] for r in rows if r["task"] == t]
        print(f"{t}: {sum(won)} of {len(won)}")


if __name__ == "__main__":
    main()
