"""Measure the posed knit against real mechanism solids. Run from hands/hand20.

python gloves/balanced/fit_check.py POSE,POSE [--package handcad|slim] [--with fingers,thumb,...] [--json OUT]

Surface samples, not Booleans. Positive gap means the hard part is inside the
knit's inner face. Resolution is about 0.05 mm on faces, 0.3 mm sampling.
"""
import argparse
import importlib
import json
import sys
import time
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

sys.path.insert(0, str(Path.cwd()))
from handcad.balanced import DIGITS, Skin, drape  # noqa: E402
from handcad.balanced_shape import _labels, sheets  # noqa: E402

ap = argparse.ArgumentParser(description=__doc__)
ap.add_argument("poses", help="comma separated")
ap.add_argument("--package", default="handcad", choices=("handcad", "slim"))
ap.add_argument("--with", dest="extra", default="")
ap.add_argument("--cache", type=Path, help="folder of mechanism samples, empty it when parts change")
ap.add_argument("--json", type=Path)
ap.add_argument("--contacts", action="store_true", help="write the contact points the fit runs on")
a = ap.parse_args()
BASE = "fingers,thumb,palm,drives,electronics" + (",transmission" if a.package == "handcad" else "")
cover = importlib.import_module(f"{a.package}.balanced")
rig = cover.RIG


def samples(solid):
    """Vertices, plus points inside every triangle down to about 1 mm."""
    v, f = solid.tessellate(.05, .3)
    v = np.array([q.toTuple() for q in v])
    t = v[np.array(f)]
    out = [v]
    k = np.clip(np.ceil(np.linalg.norm(t - np.roll(t, 1, 1), axis=2).max(1) / 1.), 1, 60).astype(int)
    for m in np.unique(k):
        i, j = np.mgrid[0:m, 0:m]
        keep = i + j < m
        b = np.stack([(i[keep] + 1 / 3) / m, (j[keep] + 1 / 3) / m], 1)
        q = t[k == m]
        out.append((q[:, None, 0] + b[None, :, :1] * (q[:, None, 1] - q[:, None, 0])
                    + b[None, :, 1:] * (q[:, None, 2] - q[:, None, 0])).reshape(-1, 3))
    out = np.concatenate(out)
    return out[np.unique((out / .5).round().astype(np.int32), axis=0, return_index=True)[1]]


def mechanism():
    """(name, link, neutral world samples) of rigid parts, pose-aware modules, and missing."""
    parts, posed_mods, missing = [], [], []
    for name in (a.extra or BASE).split(","):
        t = time.time()
        try:
            m = importlib.import_module(f"{a.package}.{name}")
        except ModuleNotFoundError as e:
            missing.append(str(e))
            continue
        if getattr(m, "POSED_WORLD", False):
            posed_mods.append((name, m))
            continue
        file = a.cache and a.cache / f"{a.package}_{name}.npz"
        if file and file.exists():
            d = np.load(file)
            parts += [(n, k, d[f"s{i}"]) for i, (n, k) in enumerate(json.loads(str(d["meta"])))]
            continue
        new = [(q.name, q.link, samples(q.shape).astype("f4")) for q in m.build()]
        parts += new
        if file:
            np.savez(file, meta=json.dumps([x[:2] for x in new]), **{f"s{i}": x[2] for i, x in enumerate(new)})
        print(name, len(new), f"{time.time() - t:.1f} s", flush=True)
    return parts, posed_mods, missing


def winding(q, p, a):
    """Turns of a closed surface, given as points and area vectors, around q."""
    out = np.empty(len(q))
    for i, x in enumerate(q):
        r = p - x
        out[i] = np.einsum("ij,ij->", r, a / (np.einsum("ij,ij->i", r, r)**1.5 + 1e-6)[:, None])
    return out / (4 * np.pi)


def check(pose, parts, posed_mods, missing):
    t = time.time()
    shape, _ = drape(rig, pose)
    print(pose, f"solved {time.time() - t:.1f} s", flush=True)
    lay, skin = shape.layout, Skin(shape)
    quads = np.asarray(lay.cage.quads)
    # Dense samples of the outer skin, and of the inner face along the normal.
    C = skin.net
    size = np.maximum(np.linalg.norm(C[:, 3] - C[:, 0], axis=2).max(1),
                      np.linalg.norm(C[:, :, 3] - C[:, :, 0], axis=2).max(1))
    F, U, V, cells = [], [], [], []
    for f, s in enumerate(size):
        n = max(3, int(np.ceil(s / .35)))
        g = (np.arange(n) + .5) / n
        u, v = np.meshgrid(g, g)
        F.append(np.full(n * n, f)), U.append(u.ravel()), V.append(v.ravel())
        cells.append(np.full(n * n, n * n))
    F, U, V = map(np.concatenate, (F, U, V))
    p, n, du, dv = skin.at(F, U, V)
    area = np.linalg.norm(np.cross(du, dv), axis=1) / np.concatenate(cells)
    w = np.stack([(1 - U) * (1 - V), U * (1 - V), U * V, (1 - U) * V], 1)
    inner = p - n * (shape.thickness[quads[F]] * w).sum(1)[:, None]
    D = rig.sk.delta(pose)
    some = np.random.default_rng(0).permutation(len(inner))[:60000]
    turn = inner[some], n[some] * (area[some] * area.sum() / area[some].sum())[:, None]
    own = {k: np.flatnonzero(m[F]) for k, m in sheets(lay).items()}
    tree = {k: cKDTree(inner[i]) for k, i in own.items()}
    rows, folded = [], {}
    all_parts = [(n, k, s, False) for n, k, s in parts]
    for mname, m in posed_mods:
        pfile = a.cache and a.cache / f"{a.package}_{mname}_{pose}.npz"
        if pfile and pfile.exists():
            d = np.load(pfile)
            all_parts += [(n, k, d[f"s{i}"], True) for i, (n, k) in enumerate(json.loads(str(d["meta"])))]
        else:
            t0 = time.time()
            new = [(q.name, q.link, samples(q.shape).astype("f4")) for q in m.build(pose)]
            all_parts += [(n, k, s, True) for n, k, s in new]
            if pfile:
                np.savez(pfile, meta=json.dumps([x[:2] for x in new]), **{f"s{i}": x[2] for i, x in enumerate(new)})
            print(f"{mname}({pose})", len(new), f"{time.time() - t0:.1f} s", flush=True)
    for name, link, s, already_posed in all_parts:
        s0 = s
        s = s if already_posed else (s @ D[link][:3, :3].T + D[link][:3, 3])
        live = s[:, 1] > rig.hem + .4
        s0, s = s0[live], s[live]
        if not len(s):
            continue
        who = link.split("_")[0]
        d, i = tree[who].query(s)
        i = own[who][i]
        gap = np.einsum("ij,ij->i", inner[i] - s, n[i])
        gap = np.where(np.abs(gap) < .5 * d, np.where(gap < 0, -d, d), gap)     # past an edge
        if a.contacts:
            # Posed parts go back to the neutral frame of their link, for this pose only.
            q0 = (s - D[link][:3, 3]) @ D[link][:3, :3] if already_posed else s0
            NEAR.setdefault(f"{link}@{pose}" if already_posed else link, []).append(np.c_[q0, gap][gap < 1.5])
        out = np.flatnonzero(gap < -.05)
        if len(out):
            # Where the skin folds, the nearest sheet is not the outer one. A
            # point is exposed only if it lies outside the closed inner face.
            out = out[np.argsort(gap[out])][:: max(1, len(out) // 40)]
            hidden = out[winding(s[out], *turn) > .5]
            deep = hidden[gap[hidden] < -1.]
            if len(deep):
                folded[name] = round(float(-gap[deep].min()), 1)
                near = cKDTree(s[deep]).query(s, distance_upper_bound=2.)[0]
                gap[np.isfinite(near) & (gap < -1.)] = 0.
        k = int(gap.argmin())
        rows.append((round(float(gap[k]), 3), name, s[k].round(2).tolist(), round(float((gap < -.05).mean()), 3)))
    rows.sort()
    # Neighbouring digits, past the shared web.
    lab = _labels(lay)
    own = np.array([lab[q].max() if (lab[q] == lab[q].max()).all() else -1 for q in quads])
    own[(own < 0) | sheets(lay)["palm"]] = -1
    own = own[F]
    air = {}
    for i, x in enumerate(DIGITS):
        for j in range(i + 1, 5):
            A, B = own == i, own == j
            d, k = cKDTree(p[B]).query(p[A], distance_upper_bound=4.)
            near = np.isfinite(d)
            if near.any():
                side = np.einsum("ij,ij->i", p[A][near] - p[B][k[near]], n[B][k[near]])
                gap = np.where(side < 0, side, d[near])
                air[f"{x}-{DIGITS[j]}"] = round(float(gap.min()), 2)
    through = [r for r in rows if r[0] < -.05]
    print(pose, "parts", len(rows), "past inner face", len(through), "past whole wall",
          sum(r[0] < -rig.knit for r in rows), "air", air, "folded", len(folded), flush=True)
    for r in rows[:12]:
        print("  %.2f %s %s %.3f" % r)
    return {"pose": pose, "fit": shape.report, "parts_checked": len(rows), "past_inner_face": through,
            "past_whole_wall": [r[1] for r in rows if r[0] < -rig.knit], "closest": rows[:12],
            "digit_air_mm": air, "covered_by_folded_skin": folded}


NEAR = {}
if a.contacts:
    np.savez(rig.contacts)          # first pass runs on the envelope alone
parts, posed_mods, missing = mechanism()
out = {"profile": rig.name, "missing_modules": missing, "sample_mm": .35,
       "poses": [check(q, parts, posed_mods, missing) for q in filter(None, a.poses.split(","))]}
print("missing", missing)
if a.contacts:
    def grid(q):
        q = q[np.argsort(q[:, 3], kind="stable")][:, :3]    # keep the tightest point of each cell
        return q[np.unique((q / .9).round().astype(np.int32), axis=0, return_index=True)[1]]
    near = {k: grid(np.concatenate(v)) for k, v in NEAR.items()}
    np.savez_compressed(rig.contacts, **{k: v.astype("f4") for k, v in near.items() if len(v)})
    print("contact points", sum(map(len, near.values())))
if a.json:
    a.json.write_text(json.dumps(out, indent=1) + "\n")
