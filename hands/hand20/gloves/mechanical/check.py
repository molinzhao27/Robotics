"""Measured interference of the Plate cover, with itself and the real mechanism.

  python gloves/mechanical/check.py [--out FILE] [--digits index,thumb]
Run from the HAND20 directory. Exact B-reps are tessellated at 0.02 mm and
intersected as watertight solids. Two passes:
  joint   every joint alone, 0 to each limit in 10 degree steps, its two links
  pose    all links in the five named poses, plus fingers against each other
Volumes under NOISE are contact between nominally touching faces.
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import manifold3d as m3
import numpy as np

NOISE = .3          # mm3
NEAR = .8           # report clearances below this


def solid(vertices, f):
    points = np.array(vertices, dtype=np.float64)
    # Weld to one vertex per position so the surface closes.
    keys, index = np.unique(np.round(points, 5), axis=0, return_inverse=True)
    faces = index.reshape(-1)[np.array(f)]
    faces = faces[(faces[:, 0] != faces[:, 1]) & (faces[:, 1] != faces[:, 2]) & (faces[:, 0] != faces[:, 2])]
    out = m3.Manifold(m3.Mesh64(vert_properties=keys, tri_verts=faces.astype(np.uint64)))
    if out.status() != m3.Error.NoError or out.is_empty():
        raise ValueError(str(out.status()))
    return out


def corners(box):
    lo, hi = np.array(box[:3]), np.array(box[3:])
    return np.array([[(lo, hi)[i][0], (lo, hi)[j][1], (lo, hi)[k][2], 1] for i in (0, 1) for j in (0, 1) for k in (0, 1)])


def main(argv=None):
    p = argparse.ArgumentParser()
    p.add_argument("--out", type=Path)
    p.add_argument("--digits", help="link prefixes, comma separated")
    p.add_argument("--cache", type=Path, default=Path(".work/plate-meshes"))
    a = p.parse_args(argv)
    sys.path.insert(0, str(Path.cwd()))
    from handcad.skeleton import POSES, delta, joints
    from meshes import load

    parts, bad = {}, []
    items, errors = load(a.cache)
    if errors:
        sys.exit("\n".join(errors))
    for info, vertices, faces in items:
        if info["keepout"]:
            continue
        try:
            body = solid(vertices, faces)
        except ValueError as exc:
            bad.append((info["name"], str(exc)))
            continue
        parts[info["name"]] = (info, body, corners(body.bounding_box()))
    skin = {n for n, (q, *_) in parts.items() if q["group"] == "mechanical"}
    links = {}
    for n, (q, *_) in parts.items():
        links.setdefault(q["link"], []).append(n)

    def compare(names_a, names_b, D, label, found):
        placed = {}

        def at(n):
            if n not in placed:
                q, body, box = parts[n]
                T = D[q["link"]]
                pts = box @ T[:3].T
                placed[n] = (body.transform(T[:3]), pts.min(0), pts.max(0))
            return placed[n]
        for x in names_a:
            for y in names_b:
                if x >= y and y in names_a and x in names_b:
                    continue
                if x not in skin and y not in skin:
                    continue
                A, alo, ahi = at(x)
                B, blo, bhi = at(y)
                if np.any(alo - NEAR > bhi) or np.any(blo - NEAR > ahi):
                    continue
                volume = (A ^ B).volume()
                gap = 0. if volume > 1e-6 else A.min_gap(B, NEAR)
                if volume <= NOISE and gap >= NEAR - 1e-6:
                    continue
                key = tuple(sorted((x, y)))
                old = found.get(key)
                if old is None or volume > old["volume"] or (volume <= NOISE and gap < old["gap"] and old["volume"] <= NOISE):
                    found[key] = {"volume": round(volume, 2), "gap": round(gap, 2), "at": label}

    moving, same, crowd = {}, {}, {}
    neutral = delta("neutral")
    for link, names in links.items():
        if a.digits and not link.startswith(tuple(a.digits.split(","))):
            continue
        compare(names, names, neutral, "fixed", same)
    for j in joints():
        if a.digits and not j.name.startswith(tuple(a.digits.split(","))):
            continue
        lo, hi = j.limits
        for angle in sorted({lo, *np.arange(np.ceil(lo/10)*10, hi, 10.), hi}):
            compare(links.get(j.parent, []), links.get(j.child, []), delta({j.name: float(angle)}),
                    f"{j.name} {angle:g}", moving)
    if not a.digits:
        owner = {j.name: j.parent for j in joints()}
        for pose in POSES:
            D = delta(pose)
            keys = list(links)
            for i, x in enumerate(keys):
                for y in keys[i + 1:]:
                    if owner.get(x) != y and owner.get(y) != x:
                        compare(links[x], links[y], D, pose, crowd)

    def rows(found, touching):
        pick = [(k, v) for k, v in found.items() if (v["volume"] > NOISE) == touching]
        return sorted(pick, key=lambda kv: -kv[1]["volume"] if touching else kv[1]["gap"])
    report = {"open_meshes": bad, "parts": len(parts), "cover_parts": len(skin)}
    for title, found in (("same_link", same), ("joint_sweep", moving), ("named_poses", crowd)):
        hits, near = rows(found, True), rows(found, False)
        report[title] = {"interference": [[*k, v] for k, v in hits], "near": [[*k, v] for k, v in near]}
        print(f"\n{title}: {len(hits)} interferences, {len(near)} pairs closer than {NEAR}")
        for k, v in hits[:40]:
            print(f"  {v['volume']:8.2f} mm3  {k[0]:32s} {k[1]:32s} {v['at']}")
        if title != "same_link":
            for k, v in near[:12]:
                print(f"  gap {v['gap']:4.2f}      {k[0]:32s} {k[1]:32s} {v['at']}")
    print("open meshes:", bad or "none")
    if a.out:
        a.out.write_text(json.dumps(report, indent=1))


if __name__ == "__main__":
    main()
