"""Measure what the scripted experts can do before any learning. Simulation only.

    uv run python -m deskworld.check type 100 3   # typing on randomly placed laptops
    uv run python -m deskworld.check move 200 3   # moving objects around a laptop
    uv run python -m deskworld.check reach        # which laptop positions leave every key in reach

"worn" adds what cheap servos do: 0-60 ms delay, up to 0.4 deg of slop, 80-110% strength,
85-105% speed and 0.5 deg offsets. Motor error is one constant, normally distributed offset per joint. It is hidden from the script:
"blind" runs trust the encoders, "seen" runs look at where the claw really is while hovering.
"""

from __future__ import annotations

import json
import sys
import time
from collections import Counter
from multiprocessing import get_context
from pathlib import Path

import mujoco as mj
import numpy as np

from . import STAMP
from .env import WornWorld
from .scene import DESK_X, DESK_Y, KINDS, MAC_D, MAC_W, Cup, Layout, Obj, clears_base, on_laptop
from .skills import Ghost, key_poses, move, plan_move, play, press_key
from .world import solve

OUT = Path(__file__).resolve().parents[1] / "out"
LETTERS = [*"abcdefghijklmnopqrstuvwxyz", "space", "return"]
ERRORS = (0.0, 0.25, 0.5, 1.0, "worn")  # standard deviation per joint in deg, or all faults
FIRST = 1000  # scenes below this were looked at while tuning the scripts
MOVED = ("cube", "can", "cup", "ball", "marker")


def save(name, conditions, **data):
    """Every result carries the arm it was measured on."""
    OUT.mkdir(exist_ok=True)
    head = dict(arm=STAMP["arm"], variant=STAMP["variant"], made=time.strftime("%Y-%m-%d %H:%M"),
                conditions=conditions)
    (OUT / f"{name}.json").write_text(json.dumps(head | data) + "\n")


def on_desk(s):
    c, n = np.cos(s.mac_yaw), np.sin(s.mac_yaw)
    for u, v in ((1, 1), (1, -1), (-1, 1), (-1, -1)):
        x = s.mac_xy[0] + (c * u * MAC_W - n * v * MAC_D) / 2
        y = s.mac_xy[1] + (n * u * MAC_W + c * v * MAC_D) / 2
        if not (DESK_X[0] < x < DESK_X[1] and DESK_Y[0] < y < DESK_Y[1]):
            return False
    return True


def keys_in_reach(w, enough=0.0):
    """Letters, space and return that some collision-free pose can press.

    Gives up early once fewer than `enough` of them could still be reachable.
    """
    g, can = Ghost.now(w), []
    for i, k in enumerate(LETTERS):
        if next(key_poses(w, g, k, w.q), None):
            can.append(k)
        if len(can) + len(LETTERS) - i - 1 < enough * len(LETTERS):
            break
    return can


def random_mac(rng, **kw):
    """A laptop dropped anywhere on the desk near the arm, at any angle."""
    while True:
        s = Layout(
            mac_xy=(rng.uniform(0.12, 0.55), rng.uniform(-0.18, 0.18)),
            mac_yaw=rng.uniform(-np.pi, np.pi), lid=np.radians(rng.uniform(98, 125)),
            key_stiffness=rng.uniform(200, 400), key_preload_n=rng.uniform(0.25, 0.45), **kw)
        if clears_base(s) and on_desk(s):
            return s


_world = None


def shared(kind=None):
    """This process's one World, rebuilt only when a different kind of object is wanted."""
    global _world
    if _world is None or [o.kind for o in _world.layout.objects] != ([kind] if kind else []):
        if _world:
            _world.close()
        _world = None  # let go of the old model before building the next
        _world = WornWorld(Layout(objects=(Obj("it", kind, (0.2, 0.0)),) if kind else ()))
    return _world


def arrange(w, s):
    """Give a World another laptop position, lid angle and key feel without rebuilding it."""
    w.move_mac(s.mac_xy, s.mac_yaw)
    a = np.pi / 2 - s.lid
    w.m.body("lid").quat[:] = [np.cos(a / 2), np.sin(a / 2), 0, 0]
    for k, adr in w.key_adr.items():
        w.m.joint(f"key:{k}").stiffness[:] = s.key_stiffness
        w.m.qpos_spring[adr] = -s.key_preload_n / s.key_stiffness
    w.reset()


def parked(w):
    """Joints for a starting pose clear of the laptop, or None. The usual one can be in the screen."""
    g = Ghost.now(w)
    for spot in ((200, 0), (150, 130), (150, -130), (60, 190), (60, -190)):
        for z in (150, 200):
            try:
                q = solve(*spot, z)[0]
            except ValueError:
                continue
            if g.clear(q, room=10):
                return q
    return None


def random_layout(rng, w, enough=0.8):
    """Rearranges w until at least 80% of LETTERS are in reach.

    Returns (reachable keys, starting joints, placements thrown away).
    """
    thrown = 0
    while True:
        arrange(w, random_mac(rng, objects=()))
        start = parked(w)
        can = keys_in_reach(w, enough) if start is not None else []
        if len(can) >= enough * len(LETTERS):
            return can, start, thrown
        thrown += 1


def runs(w, rng, start):
    """Reset the scene for each motor condition in turn. Yields (error, sees the claw)."""
    unit = rng.normal(size=6)
    worn = dict(offset_deg=0.5 * unit, backlash_deg=rng.uniform(0, 0.4, 6),
                delay_ticks=int(rng.integers(0, 4)), strength=rng.uniform(0.8, 1.1, 6),
                speed=rng.uniform(0.85, 1.05, 6))
    for deg in ERRORS:
        for see in (False, True) if deg else (True,):
            w.set_motors(**(worn if deg == "worn" else dict(offset_deg=deg * unit)))
            w.reset(start)
            yield deg, see
    w.set_motors()


def type_scene(seed):
    rng = np.random.default_rng([11, seed])
    w = shared()
    can, start, thrown = random_layout(rng, w)
    keys = [str(k) for k in rng.choice(can, 5)]
    rows = []
    for deg, see in runs(w, rng, start):
        rows += [dict(seed=seed, deg=deg, see=see, **play(w, press_key(w, k, see))) for k in keys]
    return dict(seed=seed, thrown=thrown, reach=len(can), rows=rows)


def spot(rng, s, r):
    """A free place for an object of radius r (m) in front of the arm."""
    for _ in range(2000):
        d, a = rng.uniform(0.13, 0.43), rng.uniform(-1.4, 1.4)
        p = np.array([d * np.cos(a), d * np.sin(a)])
        if (DESK_X[0] + r < p[0] < DESK_X[1] - r and DESK_Y[0] + r < p[1] < DESK_Y[1] - r
                and not on_laptop(s, p, r + 0.005)):
            return p
    return None


def place(w, xy, yaw, friction, mass):
    """Where the object starts after every reset, and what it is made of."""
    a, body = w.loose["it"], w.m.body("it").id
    turn, quat = [np.cos(yaw / 2), 0, 0, np.sin(yaw / 2)], np.zeros(4)
    if w.layout.objects[0].kind == "marker":
        mj.mju_mulQuat(quat, np.array(turn), np.array([0.5**0.5, 0.5**0.5, 0, 0]))
    else:
        quat[:] = turn
    w.m.qpos0[a : a + 2], w.m.qpos0[a + 3 : a + 7] = xy, quat
    w.m.geom_friction[w.m.geom_bodyid == body, 0] = friction
    k = mass / w.m.body_mass[body]
    w.m.body_mass[body] *= k
    w.m.body_inertia[body] *= k
    mj.mj_setConst(w.m, mj.MjData(w.m))


def move_scene(job):
    kind, seed = job
    rng = np.random.default_rng([12, seed])
    shape = KINDS[kind]
    size = {"cube": 0.017, "can": 0.017, "ball": 0.016, "marker": 0.062, "cup": 0.036}[kind]
    mass = shape.mass if isinstance(shape, Cup) else shape[2]
    skipped = Counter()
    while True:
        s = random_mac(rng, objects=())
        a, b = spot(rng, s, size), spot(rng, s, size)
        if a is None or b is None or np.linalg.norm(a - b) < 0.08:
            continue
        w = shared(kind)
        arrange(w, s)
        place(w, a, rng.uniform(-np.pi, np.pi), rng.uniform(0.5, 0.9), mass * rng.uniform(0.7, 1.5))
        start = parked(w)
        if start is None:
            skipped["arm starts inside the screen"] += 1
            continue
        w.reset(start)
        plan = plan_move(w, Ghost.now(w), "it", b * 1000, w.q)
        if not isinstance(plan, str):
            break
        skipped[plan] += 1
    rows = []
    for deg, see in runs(w, rng, start):
        r = play(w, move(w, "it", b * 1000, see))
        rows.append(dict(seed=seed, kind=kind, deg=deg, see=see, start=a.round(3).tolist(),
                         goal=b.round(3).tolist(), seconds=round(w.d.time, 1), **r))
    return dict(seed=seed, kind=kind, skipped=skipped, rows=rows)


def reach_row(yaw_deg):
    w, rows = shared(), []
    for x in np.arange(0.10, 0.601, 0.02):
        for y in np.arange(-0.18, 0.181, 0.02):
            s = Layout(mac_xy=(x, y), mac_yaw=np.radians(yaw_deg), objects=())
            if clears_base(s) and on_desk(s):
                w.move_mac(s.mac_xy, s.mac_yaw)
                share = len(keys_in_reach(w)) / len(LETTERS)
                rows.append([round(float(x), 3), round(float(y), 3), round(share, 3)])
    return yaw_deg, rows


def table(rows, groups):
    """Successes at each motor error, one line per group."""
    out = {}
    for name, pick in groups.items():
        for see in (True, False):
            cells = {}
            for deg in ERRORS:
                got = [r["ok"] for r in rows if pick(r) and r["deg"] == deg
                       and (r["see"] == see or not deg)]
                cells[str(deg)] = [sum(got), len(got)]
            out[f"{name}, {'seen' if see else 'blind'}"] = cells
    print(f"{'motor error, deg':24}" + "".join(f"{d!s:>12}" for d in ERRORS))
    for name, cells in out.items():
        print(f"{name:24}" + "".join(f"{a:>7}/{b:<4}" for a, b in cells.values()))
    return out


def failures(rows):
    return dict(Counter(f"{r['why']} at {r['deg']}, {'seen' if r['see'] else 'blind'}"
                        for r in rows if not r["ok"]).most_common())


def spread(fn, jobs, workers):
    # Not ProcessPoolExecutor: with max_tasks_per_child it can hang once its workers retire.
    with get_context("spawn").Pool(workers, maxtasksperchild=25) as pool:
        return list(pool.imap(fn, jobs))


def main():
    what = sys.argv[1] if len(sys.argv) > 1 else ""
    if what not in ("type", "move", "reach"):
        sys.exit(__doc__)
    n = int(sys.argv[2]) if len(sys.argv) > 2 else 100
    workers = int(sys.argv[3]) if len(sys.argv) > 3 else 3
    if what == "move":  # one kind at a time, each in fresh processes, keeps memory flat
        scenes = [s for i, kind in enumerate(MOVED)
                  for s in spread(move_scene, [(kind, FIRST + k) for k in range(i, n, len(MOVED))], workers)]
    elif what == "type":
        scenes = spread(type_scene, range(FIRST, FIRST + n), workers)
    else:
        yaws = dict(spread(reach_row, range(-180, 180, 15), workers))
        total = sum(map(len, yaws.values()))
        full = sum(r[2] > 0.999 for rows in yaws.values() for r in rows)
        for yaw, rows in yaws.items():
            print(f"yaw {yaw:>5}: {sum(r[2] > 0.999 for r in rows):>3} of {len(rows):>3} "
                  "positions leave every letter, space and return in reach")
        print(f"all: {full} of {total}")
        save("reach", "laptop fully on the 60 cm deep desk, clear of the clamp, lid 110 deg, "
             "2 cm grid, x 10 to 60 cm, y -18 to 18 cm", total=total, full=full, yaws=yaws)
        return
    rows = [r for s in scenes for r in s["rows"]]
    if what == "type":
        thrown = sum(s["thrown"] for s in scenes)
        print(f"kept {n} of {n + thrown} random laptop placements: at least 80% of keys in reach")
        summary = table(rows, {"key": lambda r: True})
        extra = dict(placements=n + thrown, kept=n)
        said = ("laptop anywhere on the desk near the arm at any angle, kept if at least 80% of "
                "letters, space and return are in reach, then 5 random reachable keys")
    else:
        skipped = {k: sum((s["skipped"] for s in scenes if s["kind"] == k), Counter())
                   for k in MOVED}
        for k, why in skipped.items():
            kept = sum(s["kind"] == k for s in scenes)
            print(f"{k}: kept {kept} of {kept + sum(why.values())} scenes. Skipped: {dict(why)}")
        summary = table(rows, {k: lambda r, k=k: r["kind"] == k for k in MOVED})
        extra = dict(skipped=skipped, kept=n)
        said = ("laptop anywhere on the desk near the arm at any angle, object and goal at random "
                "free spots 13 to 43 cm from the arm, kept if the script finds a clear path")
    bad = failures(rows)
    print(bad)
    save(what, said, summary=summary, failures=bad, **extra, rows=rows)


if __name__ == "__main__":
    main()
