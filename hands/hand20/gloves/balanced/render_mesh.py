"""Tessellate the posed cover and optional mechanism for render.py. Run from hands/hand20.

python gloves/balanced/render_mesh.py OUT.npz POSE [--with drives,palm,...]
"""
import argparse
import importlib
import json
import sys
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path.cwd()))

p = argparse.ArgumentParser()
p.add_argument("out")
p.add_argument("pose")
p.add_argument("--package", default="handcad", choices=("handcad", "slim"))
p.add_argument("--with", dest="extra", default="")
p.add_argument("--tol", type=float, default=.03)
a = p.parse_args()


# Spread, MCP, PIP, DIP of the slim-style display poses, slim skeleton only.
DISPLAY = {"hero": ((-6, 4, 13, 9), (-2, 15, 21, 14), (1, 32, 40, 22), (4.5, 43, 48, 28)),
           "splay": ((-8, 2, 4, 3), (-2, 2, 5, 4), (2.2, 3, 6, 5), (6.9, 3, 7, 6))}
cover = importlib.import_module(f"{a.package}.balanced")
SK = cover.RIG.sk
POSE = a.pose if a.pose in cover.SUPPORTED_POSES else SK.POSES.get(a.pose)     # look at refused poses too
if a.pose in DISPLAY:
    POSE = {j: q for j, q in SK.POSES["open"].items() if j.startswith("thumb")}
    POSE |= dict(zip(SK.JOINTS, (float(q) for f in DISPLAY[a.pose] for q in f)))


def world_parts(module):
    m = importlib.import_module(f"{a.package}.{module}")
    if getattr(m, "POSED_WORLD", False) or module == "organic":
        return m.build(POSE)
    return [q.posed(POSE) for q in m.build()]


t = time.time()
parts = [q for m in ("balanced", *filter(None, a.extra.split(","))) for q in world_parts(m)]
print(len(parts), "parts built", round(time.time() - t, 1), "s", flush=True)


def mesh(q):
    v, f = q.shape.tessellate(a.tol if q.group == "balanced" else .1, .15)
    return np.array([x.toTuple() for x in v], "f4"), np.array(f, "i4")


def knit_uv(v, f):
    """Per corner wale and course coordinates in mm, and a bend zone weight."""
    F = SK.frames(POSE)
    mid = v[f].mean(1)
    best, label = np.full(len(f), 1e9), np.full(len(f), -1)
    bones = []
    for digit in SK.DIGITS:
        names = [j for j in SK.JOINTS if j.startswith(digit)][1:]
        run = 0.
        for k, (j, L) in enumerate(zip(names, SK.lengths(digit))):
            inv = np.linalg.inv(F[j])
            q = mid @ inv[:3, :3].T + inv[:3, 3]
            y = np.clip(q[:, 1], 0, L)
            r = np.linalg.norm(q - np.c_[0 * y, y, 0 * y], axis=1)
            if k == 0:
                r = r + np.where(q[:, 1] < 13., 40., 0.)
            hit = (r < best) & (r < 19.)
            best[hit], label[hit] = r[hit], len(bones)
            bones.append((inv, run, k, L))
            run += L
    uv, zone = np.zeros((len(f), 3, 2)), np.zeros((len(f), 3))
    n = np.cross(v[f[:, 1]] - v[f[:, 0]], v[f[:, 2]] - v[f[:, 0]])
    p = label < 0
    side = np.abs(n[:, 0]) > np.abs(n[:, 2])
    c = v[f]
    uv[p] = np.stack([np.where(side[:, None], c[..., 2], c[..., 0]), c[..., 1]], -1)[p]
    for i, (inv, run, k, L) in enumerate(bones):
        m = label == i
        q = c[m] @ inv[:3, :3].T + inv[:3, 3]
        o = mid[m] @ inv[:3, :3].T + inv[:3, 3]
        t0 = np.arctan2(o[:, 2], o[:, 0])[:, None]
        t = np.arctan2(q[..., 2], q[..., 0])
        t = t0 + (t - t0 + np.pi) % (2 * np.pi) - np.pi
        uv[m] = np.stack([t * 11., run + q[..., 1]], -1)
        near = np.minimum(np.abs(q[..., 1]) if k else 99., np.abs(q[..., 1] - L) if k < 2 else 99.)
        zone[m] = np.clip((7.5 - near) / 1.2, 0, 1)
    return uv.astype("f4"), zone.astype("f4")


data, meta = {}, []
with ThreadPoolExecutor(1) as pool:
    for i, (q, (v, f)) in enumerate(zip(parts, pool.map(mesh, parts))):
        data[f"v{i}"], data[f"f{i}"] = v, f
        if q.process == "textile":
            data[f"uv{i}"], data[f"z{i}"] = knit_uv(v.astype(float), f)
        meta.append(dict(name=q.name, link=q.link, color=q.color, group=q.group,
                         process=q.process, material=q.material))
np.savez(a.out, meta=json.dumps(meta), pose=a.pose, **data)
print("meshed", round(time.time() - t, 1), "s")
