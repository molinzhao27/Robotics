"""Where should the two cameras stand? None is on the arm.

    uv run python -m deskworld.cameras 60 3      # scenes, processes. Rerun after an arm redesign.

Counts how often a camera sees the fingertip and what it is working on in the same picture: the key
while hovering over it, the object just before and during a grasp. Straight-line visibility only. It
ignores blur, glare and resolution, and nobody is sitting at the desk.
"""

from __future__ import annotations

import sys
from itertools import combinations, product

import mujoco as mj
import numpy as np

from .check import (
    MOVED,
    arrange,
    parked,
    place,
    random_layout,
    random_mac,
    save,
    shared,
    spot,
    spread,
)
from .scene import CAMERAS, DECK_TOP, KEYS
from .skills import Ghost, key_poses, plan_move
from .world import POKE, frames

SHOWN = np.array([1, 1, 1, 0, 0, 0], np.uint8)  # drawn shapes, without the contact boxes
WIDEST = 60.0  # degrees a square picture from an ordinary webcam can cover
SIZES = {"cube": 0.012, "can": 0.017, "ball": 0.016, "marker": 0.0065, "cup": 0.036}


def mounts():
    """Lens positions (m) a clamp or stand could hold, outside the arm's sweep.

    "off the front" hangs over the edge on a gooseneck: 15 cm out, or 32 cm on a longer boom.
    """
    out = {}
    xs, zs = (0.0, 0.15, 0.30, 0.45, 0.60, 0.75), (0.35, 0.50, 0.65, 0.80)
    for x, z in product(xs, zs):
        out[f"front edge x={x} z={z}"] = (x, -0.34, z)
        out[f"back edge x={x} z={z}"] = (x, 0.34, z)
    for x, y, z in product((*xs[1:], 0.90), (-0.45, -0.62), zs):
        out[f"off the front x={x} y={y} z={z}"] = (x, y, z)
    for x, y, z in product((0.75, 0.90, 1.05), (-0.25, 0.0, 0.25), zs):
        out[f"stand on the desk x={x} y={y} z={z}"] = (x, y, z)
    for y, z in product((-0.28, 0.28), zs):
        out[f"arm's edge y={y} z={z}"] = (-0.06, y, z)
    for x in (0.25, 0.45):
        out[f"overhead boom x={x}"] = (x, 0.0, 0.90)
    return {n: e for n, e in out.items() if e[2] > 0.6 or np.hypot(e[0], e[1]) > 0.50}


PLACES = mounts() | {f"now: {n}": tuple(c[0]) for n, c in CAMERAS.items()}


def sees(w, eye, point, body, slack=0.0015):
    """Nothing but the thing itself lies between the lens and the point (m)."""
    ray = np.asarray(point) - eye
    far = np.linalg.norm(ray)
    hit = np.zeros(1, np.int32)
    d = mj.mj_ray(w.m, w.d, np.array(eye, float), ray / far, SHOWN, 1, -1, hit)
    return bool(d < 0 or d > far - slack
                or body is not None and w.m.geom_bodyid[hit[0]] == body)


def look(w, q, spots, body, need):
    """For one arm pose: which mounts see the fingertip and enough of the spots on the target."""
    w.d.qpos[:6] = q
    mj.mj_forward(w.m, w.d)
    tip = (frames(q)["hand"] @ [*POKE, 1])[:3] / 1000
    seen = [sees(w, eye, tip, None, 0.012) and sum(sees(w, eye, p, body) for p in spots) >= need
            for eye in PLACES.values()]
    return dict(tip=tip.tolist(), target=np.mean(spots, 0).tolist(), seen=seen)


def scene(seed):
    rng = np.random.default_rng([31, seed])
    rows = []
    if seed % 2 == 0:
        w = shared()
        can, _, _ = random_layout(rng, w)
        g, mac = Ghost.now(w), w.d.body("mac")
        for key in map(str, rng.choice(can, 8, replace=False)):
            _, hover, _ = min(key_poses(w, g, key, w.q), key=lambda v: v[0])
            x, y, kw, kd = KEYS[key]
            grid = [mac.xpos + mac.xmat.reshape(3, 3) @ [x + i * kw, y + j * kd, DECK_TOP + 0.0003]
                    for i in (-0.4, 0, 0.4) for j in (-0.4, 0, 0.4)]
            rows.append(dict(what="key", **look(w, hover, grid, w.m.body(f"key:{key}").id, 3)))
        return rows
    kind = MOVED[seed // 2 % len(MOVED)]
    w = shared(kind)
    while len(rows) < 8:
        s = random_mac(rng, objects=())
        a, b = spot(rng, s, SIZES[kind]), spot(rng, s, SIZES[kind])
        if a is None or b is None:
            continue
        arrange(w, s)
        place(w, a, rng.uniform(-np.pi, np.pi), 0.7, w.m.body("it").mass[0])
        start = parked(w)
        if start is None:
            continue
        w.reset(start)
        plan = plan_move(w, Ghost.now(w), "it", b * 1000, w.q)
        if isinstance(plan, str):
            continue
        body, r = w.m.body("it").id, SIZES[kind] * 0.8
        tall = 0.07 if kind == "cup" else 2 * SIZES[kind]
        spots = [[a[0] + i * r, a[1] + j * r, z] for i, j in ((0, 0), (1, 0), (-1, 0), (0, 1), (0, -1))
                 for z in (0.3 * tall, 0.9 * tall)]
        rows += [dict(what=kind, **look(w, plan[k], spots, body, 3)) for k in ("into", "wide")]
    return rows


def frame(eye, points):
    """Aim and field of view (deg) for a square picture that holds the points, within reason."""
    points, target = np.asarray(points), np.mean(points, 0)
    for _ in range(20):
        back = (eye - target) / np.linalg.norm(eye - target)
        right = np.cross([0, 0, 1.0], back)
        right /= np.linalg.norm(right)
        up = np.cross(back, right)
        v = points - eye
        flat = np.stack([v @ right, v @ up], 1) / (-(v @ back))[:, None]
        low, high = np.quantile(flat, [0.02, 0.98], axis=0)
        far = np.linalg.norm(target - eye)
        ray = -back + right * (low[0] + high[0]) / 2 + up * (low[1] + high[1]) / 2
        target = eye + ray * (far / np.linalg.norm(ray))
    half = np.abs(flat - (low + high) / 2).max(1)
    fovy = min(WIDEST, 2 * np.degrees(np.arctan(np.quantile(half, 0.98) + 0.02)))
    # Report the aim as a point on the desk side of the view, 4 cm up.
    target = eye + (target - eye) * (eye[2] - 0.04) / max(eye[2] - target[2], 1e-6)
    return target.round(3).tolist(), round(float(fovy)), half < np.tan(np.radians(fovy) / 2)


def main():
    n = int(sys.argv[1]) if len(sys.argv) > 1 else 60
    workers = int(sys.argv[2]) if len(sys.argv) > 2 else 3
    rows = [r for x in spread(scene, sorted(range(n), key=lambda s: (s % 2, s // 2 % 5)), workers)
            for r in x]
    key = np.array([r["what"] == "key" for r in rows])
    seen, aims = np.array([r["seen"] for r in rows]), {}
    points = np.array([[r["tip"], r["target"]] for r in rows])
    for i, (name, eye) in enumerate(PLACES.items()):
        target, fovy, inside = frame(np.array(eye), points.reshape(-1, 3))
        seen[:, i] &= inside.reshape(-1, 2).all(1)
        aims[name] = dict(eye=eye, target=target, fovy=fovy)
    score = {}
    for k in (1, 2):
        for c in combinations(range(len(PLACES)), k):
            got = seen[:, c].any(1)
            a, b = 100 * got[key].mean(), 100 * got[~key].mean()
            score[" + ".join(list(PLACES)[i] for i in c)] = (
                round(float((a + b) / 2), 1), round(float(a), 1), round(float(b), 1))
    ranked = sorted(score.items(), key=lambda v: -v[1][0])
    ones = [r for r in ranked if " + " not in r[0]]
    twos = [r for r in ranked if " + " in r[0] and "now:" not in r[0]]
    now = [r for r in ranked if r[0].count("now:") == 1 + (" + " in r[0]) and "now:" in r[0]]
    print(f"{key.sum()} key hovers, {(~key).sum()} grasps.  mean%  keys%  objects%")
    for title, part in (("alone", ones[:6]), ("pairs", twos[:8]), ("today's cameras", now)):
        print(title)
        for name, v in part:
            print(f"  {v[0]:5} {v[1]:5} {v[2]:5}  {name}")
    best = {n: aims[n] for n in twos[0][0].split(" + ")}
    near = [r for r in twos if "y=-0.62" not in r[0]][0]  # without the long boom
    print("short mounts only:", near, {n: aims[n] for n in near[0].split(" + ")})
    print(best)
    save("cameras", "fingertip and target both visible in one picture. Random laptops, keys and "
         "objects. Fields of view up to 60 deg", hovers=int(key.sum()), grasps=int((~key).sum()),
         best=best, best_score=twos[0][1],
         short=near, short_aims={n: aims[n] for n in near[0].split(" + ")}, alone=ones, pairs=twos[:40], now=now)


if __name__ == "__main__":
    main()
