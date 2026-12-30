"""Record robot-hours in simulation: scripted experts with wobble and shoves, plus loose play.

    uv run python -m deskworld.record --hours 0.2 --out ~/deskworld-data
    uv run python -m deskworld.record --replay ~/deskworld-data

Safe to interrupt. Run the same command again and it carries on; finished shards are kept. A shard
depends only on --seed and its number, so machines can share a job by taking different numbers.
On a Slurm cluster, with no display:

    #SBATCH --array=0-19 --cpus-per-task=8 --gres=gpu:1
    MUJOCO_GL=egl uv run python -m deskworld.record --hours 1 --out $SCRATCH/desk --workers 8 \\
        --first $((SLURM_ARRAY_TASK_ID * 1000))

Each shard-NNNNN.h5 holds episodes ep000, ep001, ... with T steps each:
    action, expert, reachable        T rows. `action` is what was done, `expert` what the script
                                     wanted before noise (NaN during a shove and in play)
    obs/*, labels/*                  T+1 rows; row i is what was seen before action i
    frames/NAME, frames/NAME_end     JPEGs joined end to end, and where each one stops
    attributes                       seed, task, goal, success, skill, layout, look, keys, noise
"""

from __future__ import annotations

import argparse
import dataclasses
import json
import os
import resource
import shutil
import signal
import sys
import time
from collections import Counter
from concurrent.futures import FIRST_COMPLETED, ProcessPoolExecutor, wait
from multiprocessing import get_context
from pathlib import Path

import h5py
import mujoco as mj
import numpy as np

from . import STAMP
from .env import KEY_NAMES, LIMIT, Desk
from .randomize import GRASP_Z, HELD, collides
from .skills import move, press_key
from .world import GAP_MAX, GAP_MIN, joints, pose_of

PROJECT = Path(__file__).resolve().parents[2]
GB_PER_HOUR = 1.5  # measured 1.2
KEEP_FREE = 5.0  # GB left alone on the disk
TOO_LONG = 300  # s of real time before an episode is dropped, so one bad scene can't stall a night
WORKERS = 3 if sys.platform == "darwin" else 8  # the Mac runs out of memory before cores
# Share of episodes. By time this is about 2 parts press, 2 parts move, 1 part play.
MIX = {"press": 0.60, "move": 0.25, "play": 0.15}


def loose_play(world, rng):
    """Wander, tap keys and grab at things without a goal. Most moves avoid crashes, some don't."""
    def towards(goal, pace):
        for _ in range(40):
            step = np.asarray(goal, float) - pose_of(world.setpoint)
            share = np.abs(step / LIMIT).max()
            if share < 0.03:
                return
            pose = pose_of(world.setpoint) + step * min(1, pace / share)
            try:
                joints(pose)
            except ValueError:
                return
            yield pose
            if any("/key:" not in b and "/table" not in b for b in world.bumps):
                world.bumps.clear()
                yield pose_of(world.setpoint) + [0, 0, 20, 0, 0, 0]
                return

    def safe(pose):
        try:
            return rng.random() < 0.15 or not collides(world, joints(pose))
        except ValueError:
            return False

    while True:
        pace, lean, turn = rng.uniform(0.25, 1), rng.uniform(-10, 25), rng.uniform(-70, 70)
        what = rng.choice(["wander", "tap", "grab"], p=[0.35, 0.25, 0.4])
        if what == "wander" or (what == "grab" and not world.loose):
            r, a = rng.uniform(120, 420), rng.uniform(-1.3, 1.3)
            spot, z = [r * np.cos(a), r * np.sin(a)], rng.uniform(30, 180)
            stops = [[*spot, z, lean, turn, rng.uniform(GAP_MIN, GAP_MAX)]]
        elif what == "tap":
            x, y, z = world.key_xyz(str(rng.choice(KEY_NAMES))) + [*rng.normal(0, 6, 2), 0]
            stops = [[x, y, z + h, lean, turn, GAP_MAX - 2] for h in (30, 1, 30)]
        else:
            name = str(rng.choice(list(world.loose)))
            x, y = world.pos(name)[:2] + rng.normal(0, 6, 2)
            low = max(8, GRASP_Z.get(world.layout.obj(name).kind, 60) + rng.normal(0, 4))
            dx, dy = rng.uniform(-80, 80, 2)
            stops = [[x, y, low + 50, lean, turn, 44], [x, y, low, lean, turn, 44],
                     [x, y, low, lean, turn, 4], [x, y, low + 50, lean, turn, 4],
                     [x + dx, y + dy, low + 50, lean, turn, 4],
                     [x + dx, y + dy, low + 5, lean, turn, 4],
                     [x + dx, y + dy, low + 5, lean, turn, 44]]
        if not safe(stops[0]) or (len(stops) > 1 and not safe(stops[1])):
            continue
        for stop in stops:
            yield from towards(stop, pace)


def expert(env, rng):
    w, goal = env.world, env.goal
    if env.task == "press":
        return press_key(w, goal["key"])
    if env.task == "move":
        return move(w, goal["object"], goal["xy"])
    return loose_play(w, rng)


def run_episode(task, seed, level, held, images=True):
    """Everything about one episode as a dict, or a sentence saying why there isn't one."""
    env = Desk(task, level, held, images=False)
    obs, info = env.reset(seed=seed)
    rng = np.random.default_rng([seed, 1])
    # A third of episodes are clean. The others wobble, with each step's error half carried over.
    wobble = 0 if rng.random() < 0.33 else rng.uniform(0.01, 0.08)
    shove_at = int(rng.integers(5, 60)) if task != "play" and rng.random() < 0.25 else -1
    shove = rng.uniform(-1, 1, 6) * [1, 1, 0.8, 0.6, 0.6, 0.3]
    shove_end = shove_at + int(rng.integers(3, 8))
    skill, result, drift = expert(env, rng), None, np.zeros(6)
    rows, labels, frames = [obs], [info["labels"]], [env.frames() if images else {}]
    actions, experts, reachable = [], [], []
    for step in range(10**6):
        if shove_at <= step < shove_end:
            wanted, action = np.full(6, np.nan), shove
        else:
            try:
                wanted = env.action_for(next(skill))
            except StopIteration as end:
                result = end.value
                break
            except ValueError as e:  # noise can push a script somewhere it has no answer for
                result = dict(ok=False, why=f"gave up: {e}")
                break
            drift = 0.5 * drift + rng.normal(0, 1, 6) * wobble * [1, 1, 0.5, 0.5, 0.5, 0.3]
            action = wanted + drift
            if task == "play":
                wanted = np.full(6, np.nan)
        action = np.clip(action, -1, 1).astype(np.float32)
        obs, _, _, cut, info = env.step(action)
        rows.append(obs)
        labels.append(info["labels"])
        frames.append(env.frames() if images else {})
        actions.append(action)
        experts.append(wanted)
        reachable.append(info["reachable"])
        if cut:
            break
    if len(actions) < 15 and not info["success"]:  # the script saw no way to do it
        env.close()
        return (result or {}).get("why") or "too short"
    out = dict(
        arrays=dict(action=np.array(actions, np.float32), expert=np.array(experts, np.float32),
                    reachable=np.array(reachable)),
        obs=stack(rows), labels=stack(labels), frames=frames,
        attrs=dict(seed=seed, task=task, success=bool(info["success"]),
                   goal=json.dumps(env.goal), keys=json.dumps(env.world.log),
                   bad_contact=json.dumps(info["bad_contact"]), lifted=bool(info["lifted"]),
                   skill=json.dumps(result, default=plain), noise=round(float(wobble), 4),
                   shoved=0 <= shove_at < len(actions), **scene_json(env)))
    env.close()
    return out


def stack(rows):
    return {k: np.stack([r[k] for r in rows]) for k in rows[0]}


def plain(x):
    return x.tolist() if hasattr(x, "tolist") else str(x)


def scene_json(env):
    return dict(layout=json.dumps(dataclasses.asdict(env.world.layout), default=plain),
                look=json.dumps(env.look, default=plain))


def write_episode(group, ep):
    for name, a in ep["arrays"].items():
        group[name] = a
    for part in ("obs", "labels"):
        for name, a in ep[part].items():
            group[f"{part}/{name}"] = a
    for name in ep["frames"][0]:
        jpegs = [f[name] for f in ep["frames"]]
        group[f"frames/{name}"] = np.frombuffer(b"".join(jpegs), np.uint8)
        group[f"frames/{name}_end"] = np.cumsum([len(j) for j in jpegs])
    group.attrs.update(ep["attrs"])


def shard_path(out, number):
    return Path(out) / f"shard-{number:05d}.h5"


def pool_of(workers):
    # macOS otherwise hangs on to 300 MB of freed memory per worker. Read when a process starts.
    os.environ |= {"MallocSpaceEfficient": "1", "MallocLargeCache": "0"}
    return ProcessPoolExecutor(workers, get_context("spawn"), start_worker)


def give_up(*_):
    raise TimeoutError


def start_worker():
    signal.signal(signal.SIGALRM, give_up)
    mj.mj_setCacheCapacity(mj.mj_getCache(), 0)  # 50 MB, and builds are as fast without


def record_shard(out, number, run):
    """Write one shard. It appears under its real name only once it is whole."""
    path = shard_path(out, number)
    part = path.with_suffix(f".{os.getpid()}.part")
    skipped, steps, n, tries = Counter(), 0, 0, 0
    try:
        with h5py.File(part, "w") as f:
            while n < run["episodes"]:
                seeds = np.random.SeedSequence([run["seed"], number, tries]).generate_state(2)
                tries += 1
                task = run["task"]
                if task == "mix":
                    u = seeds[1] / 2**32
                    task = list(MIX)[int(np.searchsorted(np.cumsum(list(MIX.values())), u))]
                signal.alarm(TOO_LONG)
                try:
                    ep = run_episode(task, int(seeds[0]), run["level"], run["held"],
                                     run.get("pictures", True))
                except TimeoutError:
                    ep = "took too long"
                signal.alarm(0)
                if isinstance(ep, str):
                    skipped[f"{task}: {ep}"] += 1
                    continue
                write_episode(f.create_group(f"ep{n:03d}"), ep)
                steps += len(ep["arrays"]["action"])
                n += 1
            f.attrs.update(run=json.dumps(run), steps=steps, skipped=json.dumps(skipped))
        os.replace(part, path)
    finally:
        part.unlink(missing_ok=True)
    peak = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss
    return steps, peak / (1e6 if sys.platform == "darwin" else 1e3)


def shard_steps(path):
    with h5py.File(path) as f:
        return int(f.attrs["steps"])


def record(a):
    out = Path(a.out).expanduser().resolve()
    need = a.hours * GB_PER_HOUR
    if PROJECT in out.parents and need > 1:
        sys.exit(f"{need:.0f} GB doesn't belong inside the project. Pick another --out.")
    place = next(p for p in (out, *out.parents) if p.exists())
    room = shutil.disk_usage(place).free / 1e9 - KEEP_FREE
    done = {}
    if out.exists():
        done = {int(p.stem[6:]): shard_steps(p) for p in out.glob("shard-*.h5")}
    # An array job counts only its own thousand shards.
    done = {k: v for k, v in done.items() if a.first <= k < a.first + 1000}
    target = a.hours * 36000
    need *= max(0, 1 - sum(done.values()) / target)
    if need > room:
        sys.exit(f"needs about {need:.1f} GB and only {room:.1f} GB can be used on this disk")
    out.mkdir(parents=True, exist_ok=True)
    run = dict(arm=STAMP["arm"], variant=STAMP["variant"], task=a.task, level=a.level,
               held=a.held, seed=a.seed, episodes=a.episodes)
    note = out / "run.json"
    if note.exists() and json.loads(note.read_text()) != run:
        sys.exit(f"{out} was recorded with other settings: {note.read_text()}")
    note.write_text(json.dumps(run) + "\n")
    for part in out.glob("shard-*.part"):  # left by a run that was killed, not one still going
        if time.time() - part.stat().st_mtime > 3600:
            part.unlink()
    began, started_with, busy, number = time.time(), sum(done.values()), {}, a.first
    most = 0
    with pool_of(a.workers) as pool:
        try:
            while True:
                each = np.mean(list(done.values())) if done else a.episodes * 60
                while len(busy) < a.workers and sum(done.values()) + len(busy) * each < target:
                    while number in done:
                        number += 1
                    if number >= a.first + 1000:
                        sys.exit("used up this job's 1000 shard numbers; raise --episodes")
                    busy[pool.submit(record_shard, out, number, run)] = number
                    number += 1
                if not busy:
                    break
                for job in wait(busy, return_when=FIRST_COMPLETED).done:
                    done[busy.pop(job)], peak = job.result()
                    most = max(most, peak)
                hours = sum(done.values()) / 36000
                rate = (sum(done.values()) - started_with) / 36000 / (time.time() - began) * 3600
                print(f"{hours:.3f} of {a.hours} robot-hours, {rate:.1f} per hour, "
                      f"up to {most:.0f} MB per worker besides the GPU's share", flush=True)
        except KeyboardInterrupt:
            for p in list(pool._processes.values()):
                p.terminate()
                p.join()
                for part in out.glob(f"shard-*.{p.pid}.part"):
                    part.unlink()
            sys.exit("stopped; run the same command to carry on")
    print(f"done in {time.time() - began:.0f} s: {out}")


def replay_shard(path):
    """(episodes, identical episodes, what differed) after re-running each from seed + actions."""
    rows = []
    with h5py.File(path) as f:
        run = json.loads(f.attrs["run"])
        if run["arm"] != STAMP["arm"]:
            return [(path.name, "recorded with another arm")]
        for name, g in f.items():
            env = Desk(g.attrs["task"], run["level"], run["held"], images=False)
            _, info = env.reset(seed=int(g.attrs["seed"]))
            now = scene_json(env) | dict(goal=json.dumps(env.goal))
            if any(now[k] != g.attrs[k] for k in now):
                rows.append((f"{path.name}/{name}", "the seed now draws another scene"))
                env.close()
                continue
            labels = [info["labels"]]
            for action in g["action"][:]:
                labels.append(env.step(action)[4]["labels"])
            now = stack(labels)
            wrong = [k for k in ("joints", "objects") if not np.array_equal(
                now[k], g[f"labels/{k}"][:])]
            if json.dumps(env.world.log) != g.attrs["keys"]:
                wrong.append("key events")
            rows.append((f"{path.name}/{name}", ", ".join(wrong)))
            env.close()
    return rows


def replay(folder, workers):
    paths = sorted(Path(folder).expanduser().glob("shard-*.h5"))
    if not paths:
        sys.exit(f"no shards in {folder}")
    with pool_of(workers) as pool:
        rows = [r for rs in pool.map(replay_shard, paths) for r in rs]
    for name, wrong in rows:
        if wrong:
            print(f"{name}: {wrong}")
    same = sum(not wrong for _, wrong in rows)
    print(f"{same} of {len(rows)} episodes replay exactly ({100 * same / len(rows):.1f}%): same "
          "joints and object positions at every step, same key events")
    return same == len(rows)


def main():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--hours", type=float, default=0.2, help="robot-hours in total, resumed included")
    p.add_argument("--out", default="~/deskworld-data")
    p.add_argument("--workers", type=int, default=WORKERS)
    p.add_argument("--task", default="mix", choices=[*MIX, "mix"])
    p.add_argument("--level", type=float, default=1.0, help="0 = plain desk, 1 = fully randomized")
    p.add_argument("--held", nargs="*", default=[], choices=HELD,
                   help="draw these from the ranges kept for testing")
    p.add_argument("--seed", type=int, default=0)
    p.add_argument("--first", type=int, default=0, help="first shard number, for array jobs")
    p.add_argument("--episodes", type=int, default=8, help="per shard")
    p.add_argument("--replay", metavar="DIR")
    a = p.parse_args()
    if a.replay:
        sys.exit(0 if replay(a.replay, a.workers) else 1)
    record(a)


if __name__ == "__main__":
    main()
