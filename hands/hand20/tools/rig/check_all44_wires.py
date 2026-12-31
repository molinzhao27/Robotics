"""Validate ALL 44 verified slim.reach staged paths against real 412-part wires + rigid parts.

Evaluates every path in `results/waypoints.json` (23 slim + 21 personal) plus the
straight-interpolation negative control (`open -> fist` direct). Never mixes
staged and straight results. Kinematic geometry clearance only — no strain claims.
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
import wires as wire_mod  # noqa: E402


def body(mesh):
    m = fcl.BVHModel()
    m.beginModel(len(mesh.vertices), len(mesh.faces))
    m.addSubModel(np.asarray(mesh.vertices, float), np.asarray(mesh.faces))
    m.endModel()
    return fcl.CollisionObject(m)


def dense_pts(x, step=0.6):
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
    p.add_argument("--project", type=Path, required=True)
    p.add_argument("--export", type=Path, required=True)
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--steps", type=int, default=11)
    a = p.parse_args()

    sys.path.insert(0, str(a.project))
    from slim import profile, reach  # noqa: E402
    from slim.wiring import routes, shapes  # noqa: E402

    began = time.time()
    H = hand.load(a.export)
    core_names = [r["name"] for r in H.parts if r["pose_mode"] == "rigid"]
    link = {r["name"]: r["link"] for r in H.parts}
    of = {r["name"]: r["meta"].get("joint") for r in H.parts}
    parent = {j.name: j.parent for j in H.joints}
    links = list(H.neutral)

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

    od = routes.OD
    r_wire = od / 2.0
    seen_rigid = {}
    table = reach.load_table()
    s_grid = np.linspace(0.0, 1.0, a.steps)

    def eval_samples(samples_q, *, check_warnings=True):
        warns = 0
        rigid_c, rigid_min, rigid_pair = 0, np.inf, None
        wire_c, wire_min, wire_pair = 0, np.inf, None
        for _, q in samples_q:
            profile.pose(q, check_limits=True)
            if check_warnings and profile.motion_warnings(q, margin_mm=0.4):
                warns += 1
            F = {k: T.copy() for k, T in H.frames(q).items()}
            for T in F.values():
                T[:3, 3] *= 1e3
            box = np.array([[(c := corners[n] @ F[link[n]][:3, :3].T + F[link[n]][:3, 3]).min(0), c.max(0)] for n in core_names])
            for n in core_names:
                T = F[link[n]]
                bodies[n].setTransform(fcl.Transform(T[:3, :3], T[:3, 3]))
            L = np.array([links.index(link[n]) for n in core_names])
            near = ((box[:, None, 0] <= box[None, :, 1] + 2.5) & (box[None, :, 0] <= box[:, None, 1] + 2.5)).all(2)
            near &= L[:, None] < L[None, :]
            for x, y in zip(*np.nonzero(near)):
                m, c = core_names[x], core_names[y]
                if coaxial(m, c):
                    continue
                rel = np.linalg.inv(F[link[m]]) @ F[link[c]]
                key = (m, c, rel.round(6).tobytes())
                if key not in seen_rigid:
                    if fcl.collide(bodies[m], bodies[c], fcl.CollisionRequest(), fcl.CollisionResult()):
                        seen_rigid[key] = -1.0
                    else:
                        seen_rigid[key] = fcl.distance(bodies[m], bodies[c], fcl.DistanceRequest(), fcl.DistanceResult())
                d = seen_rigid[key]
                if d < rigid_min:
                    rigid_min, rigid_pair = float(d), [m, c]
                if d <= 0:
                    rigid_c += 1

            W = shapes.world(q, tails=True)
            dense = {name: dense_pts(pts, 0.6) for name, pts in W.items()}
            w_boxes = {name: (pts.min(0) - r_wire, pts.max(0) + r_wire) for name, pts in dense.items()}
            for a_n, b_n in combinations(sorted(W), 2):
                alo, ahi = w_boxes[a_n]
                blo, bhi = w_boxes[b_n]
                if not ((alo <= bhi + 2.5).all() and (blo <= ahi + 2.5).all()):
                    continue
                g = wire_pair_gap(dense[a_n], dense[b_n], od)
                if g < wire_min:
                    wire_min, wire_pair = g, [a_n, b_n]
                if g <= 0:
                    wire_c += 1
        return {
            "warnings": warns,
            "rigid_contacts": rigid_c,
            "rigid_min_mm": round(rigid_min, 4) if rigid_pair else None,
            "rigid_min_pair": rigid_pair,
            "wire_bundle_contacts": wire_c,
            "wire_bundle_min_mm": round(wire_min, 4) if wire_pair else None,
            "wire_bundle_min_pair": wire_pair,
        }

    rows = []
    for row in table["paths"]:
        if "waypoints" not in row:
            continue
        samples = [(float(s), reach.sample(row, float(s))) for s in s_grid]
        res = eval_samples(samples, check_warnings=(row.get("fan") == "slim"))
        res["id"] = row["id"]
        res["fan"] = row.get("fan")
        res["waypoints"] = len(row["waypoints"])
        rows.append(res)

    # Straight negative control: open -> fist direct interpolation
    q0, q1 = profile.pose("open"), profile.pose("fist")
    straight_samples = [(float(s), {j: q0[j] + float(s) * (q1[j] - q0[j]) for j in profile.JOINTS}) for s in s_grid]
    neg_ctrl = eval_samples(straight_samples, check_warnings=True)
    neg_ctrl["id"] = "straight_control:open>fist"

    rigid_fail = [r["id"] for r in rows if r["rigid_contacts"] > 0]
    wire_fail = [r["id"] for r in rows if r["wire_bundle_contacts"] > 0]
    warn_fail = [r["id"] for r in rows if r["warnings"] > 0]

    summary = {
        "schema": "hand20.rig.all44_wires.v1",
        "skeleton_sha256": H.manifest["skeleton_sha256"],
        "paths_checked": len(rows),
        "steps_per_path": a.steps,
        "rigid_contact_paths": rigid_fail,
        "wire_bundle_contact_paths": wire_fail,
        "slim_warning_paths": warn_fail,
        "min_rigid_gap_mm": min(r["rigid_min_mm"] for r in rows),
        "min_wire_bundle_gap_mm": min(r["wire_bundle_min_mm"] for r in rows),
        "straight_negative_control": neg_ctrl,
        "paths": rows,
        "seconds": round(time.time() - began, 1),
    }
    a.out.parent.mkdir(parents=True, exist_ok=True)
    a.out.write_text(json.dumps(summary, indent=1) + "\n")
    print(
        f"ALL44 checked={len(rows)} paths ({a.steps} steps/path): "
        f"rigid_fail={len(rigid_fail)} (min {summary['min_rigid_gap_mm']} mm), "
        f"wire_fail={len(wire_fail)} (min {summary['min_wire_bundle_gap_mm']} mm), "
        f"slim_warns={len(warn_fail)}, "
        f"straight_ctrl_contacts={neg_ctrl['rigid_contacts']} ({summary['seconds']} s)",
        flush=True,
    )
    raise SystemExit(bool(rigid_fail or wire_fail or warn_fail or neg_ctrl["rigid_contacts"] == 0))


if __name__ == "__main__":
    main()
