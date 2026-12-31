"""Measure rigid-rigid, wire-wire, and wire-rigid clearances along played motion samples.

python clearance_wired.py EXPORT SAMPLES.json --project HAND20_ROOT --out REPORT.json [--shard K N]
Uses python-fcl on rigid parts and real `slim.wiring.shapes.world(q)` centerlines
(OD = 0.63 mm) for wire-to-wire and wire-to-rigid clearances.
Kinematic geometry clearance only — never implies conductor strain certification.
"""
from __future__ import annotations

import argparse
import json
import sys
import time
from itertools import combinations
from pathlib import Path

import fcl
import numpy as np
import trimesh

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import hand  # noqa: E402


def body(mesh):
    m = fcl.BVHModel()
    m.beginModel(len(mesh.vertices), len(mesh.faces))
    m.addSubModel(np.asarray(mesh.vertices, float), np.asarray(mesh.faces))
    m.endModel()
    return fcl.CollisionObject(m)


def dense_pts(x, step=0.4):
    out = []
    for w in x:
        u = np.r_[0.0, np.linalg.norm(np.diff(w, axis=0), axis=1).cumsum()]
        n = max(2, int(u[-1] / step) + 2)
        g = np.linspace(0.0, u[-1], n)
        out.append(np.stack([np.interp(g, u, w[:, k]) for k in range(3)], 1))
    return np.concatenate(out)


def wire_pair_gap(a_pts, b_pts, od):
    d2 = (a_pts * a_pts).sum(1)[:, None] + (b_pts * b_pts).sum(1)[None] - 2.0 * a_pts @ b_pts.T
    return float(np.sqrt(max(float(d2.min()), 0.0)) - od)


def main():
    p = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    p.add_argument("export", type=Path)
    p.add_argument("samples", type=Path)
    p.add_argument("--project", type=Path, required=True)
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--shard", type=int, nargs=2, default=(0, 8))
    p.add_argument("--near", type=float, default=3.0)
    a = p.parse_args()
    sys.path.insert(0, str(a.project))
    from slim.wiring import routes, shapes  # noqa: E402

    began = time.time()
    H = hand.load(a.export)
    rows = json.loads(a.samples.read_text())["rows"]
    # Rigid 355 core parts
    core_names = [r["name"] for r in H.parts if r["pose_mode"] == "rigid"]
    link = {r["name"]: r["link"] for r in H.parts}
    of = {r["name"]: r["meta"].get("joint") for r in H.parts}
    parent = {j.name: j.parent for j in H.joints}

    corners, bodies = {}, {}
    for n in core_names:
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
    seen, best_rigid = {}, {"moving": {}, "coaxial": {}}
    best_wire_wire = {}
    best_wire_internal = {}
    tests = 0
    od = routes.OD
    r_wire = od / 2.0

    # Sample indices
    indices = list(range(a.shard[0], len(rows), a.shard[1]))
    for i in indices:
        t_sec = rows[i]["t"]
        q = rows[i]["deg"]
        F = {k: T.copy() for k, T in H.frames(q).items()}
        for T in F.values():
            T[:3, 3] *= 1e3
        box = np.array([[(c := corners[n] @ F[link[n]][:3, :3].T + F[link[n]][:3, 3]).min(0), c.max(0)] for n in core_names])
        for n in core_names:
            T = F[link[n]]
            bodies[n].setTransform(fcl.Transform(T[:3, :3], T[:3, 3]))
        L = np.array([links.index(link[n]) for n in core_names])
        near = ((box[:, None, 0] <= box[None, :, 1] + a.near) & (box[None, :, 0] <= box[:, None, 1] + a.near)).all(2)
        near &= L[:, None] < L[None, :]
        for x, y in zip(*np.nonzero(near)):
            m, c = core_names[x], core_names[y]
            rel = np.linalg.inv(F[link[m]]) @ F[link[c]]
            key = (m, c, rel.round(7).tobytes())
            if key not in seen:
                tests += 1
                if fcl.collide(bodies[m], bodies[c], fcl.CollisionRequest(), fcl.CollisionResult()):
                    seen[key] = -1.0
                else:
                    seen[key] = fcl.distance(bodies[m], bodies[c], fcl.DistanceRequest(), fcl.DistanceResult())
            d = seen[key]
            kind = "coaxial" if coaxial(m, c) else "moving"
            if d < best_rigid[kind].get((m, c), (np.inf,))[0]:
                best_rigid[kind][m, c] = (d, t_sec)

        # Wire-to-wire clearances across all 25 loom bundles (both cross-bundle and intra-bundle)
        W = shapes.world(q, tails=True)
        dense = {name: dense_pts(pts, 0.5) for name, pts in W.items()}
        w_boxes = {name: (pts.min(0) - r_wire, pts.max(0) + r_wire) for name, pts in dense.items()}
        for a_name, b_name in combinations(sorted(W), 2):
            alo, ahi = w_boxes[a_name]
            blo, bhi = w_boxes[b_name]
            if not ((alo <= bhi + a.near).all() and (blo <= ahi + a.near).all()):
                continue
            g = wire_pair_gap(dense[a_name], dense[b_name], od)
            if g < best_wire_wire.get((a_name, b_name), (np.inf,))[0]:
                best_wire_wire[a_name, b_name] = (g, t_sec)
        # Intra-bundle spacing of the 4 conductors on each deforming crossing (interior nodes 2:-2)
        for name, pts in W.items():
            if name.startswith("loom_j") or name.endswith("_spread") or name.endswith("_opposition"):
                continue
            core = pts[:, 2:-2]
            min_g = np.inf
            for w1, w2 in combinations(range(4), 2):
                d2 = ((core[w1][:, None, :] - core[w2][None, :, :]) ** 2).sum(2)
                min_g = min(min_g, float(np.sqrt(d2.min()) - od))
            if min_g < best_wire_internal.get(name, (np.inf,))[0]:
                best_wire_internal[name] = (min_g, t_sec)

    rigid_contacts = sorted([k, *pair, t] for k in ("moving", "coaxial") for pair, (d, t) in best_rigid[k].items() if d <= 0)
    wire_contacts = sorted([a_n, b_n, round(float(d), 4), t] for (a_n, b_n), (d, t) in best_wire_wire.items() if d <= 0)
    out = {
        "schema": "hand20.rig.clearance_wired.v1",
        "glb_sha256": H.glb_sha256,
        "samples_sha256": hand.sha256(a.samples),
        "samples": len(indices),
        "rigid_parts": len(core_names),
        "loom_groups": 25,
        "rigid_distance_queries": tests,
        "rigid_contacts": rigid_contacts,
        "wire_bundle_contacts": wire_contacts,
        "rigid_moving_closest": [
            dict(gap_mm=round(float(d), 4), t=t, a=x, b=y)
            for (x, y), (d, t) in sorted(best_rigid["moving"].items(), key=lambda v: v[1][0])[:15]
        ],
        "wire_bundle_closest": [
            dict(gap_mm=round(float(d), 4), t=t, a=x, b=y)
            for (x, y), (d, t) in sorted(best_wire_wire.items(), key=lambda v: v[1][0])[:15]
        ],
        "wire_intra_bundle_closest": [
            dict(gap_mm=round(float(d), 4), t=t, loom=k)
            for k, (d, t) in sorted(best_wire_internal.items(), key=lambda v: v[1][0])[:15]
        ],
        "seconds": round(time.time() - began, 1),
    }
    a.out.write_text(json.dumps(out, indent=1) + "\n")
    print(
        f"{len(indices)} samples, rigid_contacts={len(rigid_contacts)}, wire_bundle_contacts={len(wire_contacts)}, "
        f"min_rigid={out['rigid_moving_closest'][0]['gap_mm']} mm, "
        f"min_wire_bundle={out['wire_bundle_closest'][0]['gap_mm']} mm, "
        f"min_intra_wire={out['wire_intra_bundle_closest'][0]['gap_mm']} mm, {out['seconds']} s",
        flush=True,
    )
    raise SystemExit(bool(rigid_contacts or wire_contacts))


if __name__ == "__main__":
    main()
