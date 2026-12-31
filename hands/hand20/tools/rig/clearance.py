"""Measure hard-part gaps along sampled joint angles. Runs outside Blender.

python clearance.py EXPORT SAMPLES.json --out REPORT.json [--shard K N] [--near 3]
Needs numpy, trimesh and python-fcl. SAMPLES is written by `check.py`, from the
angles Blender really plays: {"rows": [{"t": s, "deg": {joint: degrees}}, ...]}

Every pair of exported rigid parts on different links is a candidate, none is
waived. Coaxial pairs of one hinge (the motor and what is bolted to its rotor)
keep a constant designed gap, so they are measured and reported on their own.
Triangles sit within 0.018 mm of the CAD, so a gap is good to about 0.04 mm.
"""
from __future__ import annotations

import argparse
import json
import time
from pathlib import Path

import fcl
import numpy as np
import trimesh

import hand


def body(mesh):
    m = fcl.BVHModel()
    m.beginModel(len(mesh.vertices), len(mesh.faces))
    m.addSubModel(np.asarray(mesh.vertices, float), np.asarray(mesh.faces))
    m.endModel()
    return fcl.CollisionObject(m)


def main():
    p = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    p.add_argument("export", type=Path)
    p.add_argument("samples", type=Path)
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--shard", type=int, nargs=2, default=(0, 1))
    p.add_argument("--near", type=float, default=3.0, help="search distance in mm")
    a = p.parse_args()
    began = time.time()
    H = hand.load(a.export)
    rows = json.loads(a.samples.read_text())["rows"]
    names = [r["name"] for r in H.parts if r["pose_mode"] == "rigid"]
    link = {r["name"]: r["link"] for r in H.parts}
    of = {r["name"]: r["meta"].get("joint") for r in H.parts}
    parent = {j.name: j.parent for j in H.joints}
    corners, bodies = {}, {}
    for n in names:
        v, f = H.meshes[n]
        v = v * 1e3
        lo, hi = v.min(0), v.max(0)
        corners[n] = np.array([[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])])
        bodies[n] = body(trimesh.Trimesh(v, f, process=False))

    def coaxial(x, y):
        for m, c in ((x, y), (y, x)):
            j = of[m]
            if j and parent.get(j) == link[m] and link[c] == j and of[c] == j:
                return True
        return False

    links = list(H.neutral)
    kinds = ("moving", "coaxial")
    seen, best, per_row, tests = {}, {k: {} for k in kinds}, [], 0
    for i in range(a.shard[0], len(rows), a.shard[1]):
        F = {k: T.copy() for k, T in H.frames(rows[i]["deg"]).items()}
        for T in F.values():
            T[:3, 3] *= 1e3
        box = np.array([[(c := corners[n] @ F[link[n]][:3, :3].T + F[link[n]][:3, 3]).min(0), c.max(0)] for n in names])
        for n in names:
            T = F[link[n]]
            bodies[n].setTransform(fcl.Transform(T[:3, :3], T[:3, 3]))
        L = np.array([links.index(link[n]) for n in names])
        near = ((box[:, None, 0] <= box[None, :, 1] + a.near) & (box[None, :, 0] <= box[:, None, 1] + a.near)).all(2)
        near &= L[:, None] < L[None, :]
        low = (np.inf, None)
        for x, y in zip(*np.nonzero(near)):
            m, c = names[x], names[y]
            rel = np.linalg.inv(F[link[m]]) @ F[link[c]]
            key = (m, c, rel.round(7).tobytes())
            if key not in seen:
                tests += 1
                if fcl.collide(bodies[m], bodies[c], fcl.CollisionRequest(), fcl.CollisionResult()):
                    seen[key] = -1.0
                else:
                    seen[key] = fcl.distance(bodies[m], bodies[c], fcl.DistanceRequest(), fcl.DistanceResult())
            d, kind = seen[key], kinds[coaxial(m, c)]
            if d < best[kind].get((m, c), (np.inf,))[0]:
                best[kind][m, c] = (d, rows[i]["t"])
            if kind == "moving" and d < low[0]:
                low = (d, [m, c])
        per_row.append([rows[i]["t"], round(float(low[0]), 4) if low[1] else None, low[1]])
    out = {
        "schema": "hand20.rig.clearance.v1",
        "glb_sha256": H.glb_sha256,
        "samples_sha256": hand.sha256(a.samples),
        "shard": list(a.shard),
        "samples": len(per_row),
        "parts": len(names),
        "distance_queries": tests,
        "search_mm": a.near,
        "contacts": sorted([k, *pair, t] for k in kinds for pair, (d, t) in best[k].items() if d <= 0),
        **{
            k: [
                dict(gap_mm=round(float(d), 4), t=t, a=x, b=y)
                for (x, y), (d, t) in sorted(best[k].items(), key=lambda v: v[1][0])[:40]
            ]
            for k in kinds
        },
        "per_sample": per_row,
        "seconds": round(time.time() - began, 1),
    }
    a.out.write_text(json.dumps(out, indent=1) + "\n")
    print(
        f"{len(per_row)} samples, {tests} distance queries, contacts {len(out['contacts'])}, "
        f"{out['seconds']} s, closest",
        out["moving"][:3],
    )
    raise SystemExit(bool(out["contacts"]))


if __name__ == "__main__":
    main()
