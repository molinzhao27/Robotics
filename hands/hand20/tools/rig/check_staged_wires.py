"""Test actual slim.reach staged paths against real 412-part wires (priority thumb crossing e.g. fist).

Keeps staged transitions strictly separate from straight-interpolation negative controls.
Measures:
  - slim.profile.motion_warnings(q, margin_mm=0.4)
  - 355 rigid-rigid FCL clearances (non-coaxial)
  - 25 wire-bundle-to-wire-bundle clearances (OD = 0.63 mm)
  - Thumb crossing wire-to-rigid clearances (loom_thumb_cmc, loom_thumb_mcp, loom_thumb_ip
    swept tubes vs non-parent rigid mechanism parts via FCL)
Kinematic geometry clearance only — never implies conductor strain certification or motor commands.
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


def dense_pts(x, step=0.5):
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


def evaluate_path(label, samples_q, H, core_names, corners, bodies, link, coaxial_fn, shapes, routes, profile):
    links = list(H.neutral)
    od = routes.OD
    r_wire = od / 2.0
    thumb_looms = ("loom_thumb_cmc", "loom_thumb_mcp", "loom_thumb_ip")
    # For each thumb crossing loom, exclude parts on the two motors/links it terminates on (its own clamps/taps/stators)
    thumb_own_links = {
        "loom_thumb_cmc": {"palm", "thumb_opposition", "thumb_cmc"},
        "loom_thumb_mcp": {"thumb_opposition", "thumb_cmc", "thumb_mcp"},
        "loom_thumb_ip": {"thumb_cmc", "thumb_mcp", "thumb_ip"},
    }
    tube_faces = wire_mod.tube_topology(4, 46, sides=8)

    warnings = []
    rigid_min = (np.inf, None, None)
    rigid_contacts = []
    wire_min = (np.inf, None, None)
    wire_contacts = []
    thumb_wire_rigid_min = (np.inf, None, None)
    thumb_wire_rigid_contacts = []
    seen = {}

    for s_val, q in samples_q:
        w_list = profile.motion_warnings(q, margin_mm=0.4)
        if w_list:
            warnings.append({"s": round(s_val, 3), "warnings": list(w_list)})

        # 1. Rigid-rigid FCL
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
            if coaxial_fn(m, c):
                continue
            rel = np.linalg.inv(F[link[m]]) @ F[link[c]]
            key = (m, c, rel.round(6).tobytes())
            if key not in seen:
                if fcl.collide(bodies[m], bodies[c], fcl.CollisionRequest(), fcl.CollisionResult()):
                    seen[key] = -1.0
                else:
                    seen[key] = fcl.distance(bodies[m], bodies[c], fcl.DistanceRequest(), fcl.DistanceResult())
            d = seen[key]
            if d < rigid_min[0]:
                rigid_min = (float(d), [m, c], round(s_val, 3))
            if d <= 0:
                rigid_contacts.append({"s": round(s_val, 3), "pair": [m, c]})

        # 2. Wire-bundle to wire-bundle (all 25 looms)
        W = shapes.world(q, tails=True)
        dense = {name: dense_pts(pts, 0.5) for name, pts in W.items()}
        w_boxes = {name: (pts.min(0) - r_wire, pts.max(0) + r_wire) for name, pts in dense.items()}
        for a_name, b_name in combinations(sorted(W), 2):
            alo, ahi = w_boxes[a_name]
            blo, bhi = w_boxes[b_name]
            if not ((alo <= bhi + 2.5).all() and (blo <= ahi + 2.5).all()):
                continue
            g = wire_pair_gap(dense[a_name], dense[b_name], od)
            if g < wire_min[0]:
                wire_min = (g, [a_name, b_name], round(s_val, 3))
            if g <= 0:
                wire_contacts.append({"s": round(s_val, 3), "pair": [a_name, b_name], "gap_mm": round(g, 4)})

        # 3. Priority thumb crossing looms vs non-owner rigid parts (FCL)
        for tl in thumb_looms:
            pts_mm = W[tl]
            t_lo, t_hi = pts_mm.min((0, 1)) - r_wire, pts_mm.max((0, 1)) + r_wire
            verts_mm = wire_mod.sweep_tubes(pts_mm, r_wire, np.array([1.0, 0.0, 0.0]), sides=8)
            wire_body = body(trimesh.Trimesh(verts_mm, tube_faces, process=False))
            for idx_r, r_name in enumerate(core_names):
                if link[r_name] in thumb_own_links[tl]:
                    continue
                if not ((t_lo <= box[idx_r, 1] + 2.5).all() and (box[idx_r, 0] <= t_hi + 2.5).all()):
                    continue
                if fcl.collide(wire_body, bodies[r_name], fcl.CollisionRequest(), fcl.CollisionResult()):
                    d = -1.0
                else:
                    d = fcl.distance(wire_body, bodies[r_name], fcl.DistanceRequest(), fcl.DistanceResult())
                if d < thumb_wire_rigid_min[0]:
                    thumb_wire_rigid_min = (float(d), [tl, r_name], round(s_val, 3))
                if d <= 0:
                    thumb_wire_rigid_contacts.append({"s": round(s_val, 3), "pair": [tl, r_name]})

    return {
        "label": label,
        "samples": len(samples_q),
        "profile_warnings_count": len(warnings),
        "rigid_contacts_count": len(rigid_contacts),
        "rigid_min_gap_mm": round(rigid_min[0], 4) if rigid_min[1] else None,
        "rigid_min_pair": rigid_min[1],
        "rigid_min_s": rigid_min[2],
        "wire_bundle_contacts_count": len(wire_contacts),
        "wire_bundle_min_gap_mm": round(wire_min[0], 4) if wire_min[1] else None,
        "wire_bundle_min_pair": wire_min[1],
        "wire_bundle_min_s": wire_min[2],
        "thumb_wire_vs_foreign_rigid_contacts_count": len(thumb_wire_rigid_contacts),
        "thumb_wire_vs_foreign_rigid_min_gap_mm": round(thumb_wire_rigid_min[0], 4) if thumb_wire_rigid_min[1] else None,
        "thumb_wire_vs_foreign_rigid_min_pair": thumb_wire_rigid_min[1],
        "thumb_wire_vs_foreign_rigid_min_s": thumb_wire_rigid_min[2],
    }


def main():
    p = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    p.add_argument("--project", type=Path, required=True)
    p.add_argument("--export", type=Path, required=True)
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--steps", type=int, default=25)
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

    table = reach.load_table()
    s_grid = np.linspace(0.0, 1.0, a.steps)

    # 1. Staged transitions (verified slim.reach.get_path)
    staged_results = []
    for src, dst in (("open", "fist"), ("open", "pinch_index"), ("pinch_index", "fist"), ("fist", "open")):
        row = reach.get_path(src, dst, fan="slim", table=table)
        samples = [(float(s), reach.sample(row, float(s))) for s in s_grid]
        res = evaluate_path(f"staged:{src}>{dst}", samples, H, core_names, corners, bodies, link, coaxial, shapes, routes, profile)
        staged_results.append(res)
        print(
            f"STAGED   {src}>{dst:12s} warn={res['profile_warnings_count']:2d} "
            f"rigid_c={res['rigid_contacts_count']:2d} (min {res['rigid_min_gap_mm']} mm) "
            f"wire_c={res['wire_bundle_contacts_count']:2d} (min {res['wire_bundle_min_gap_mm']} mm) "
            f"thumb_wr_c={res['thumb_wire_vs_foreign_rigid_contacts_count']:2d} (min {res['thumb_wire_vs_foreign_rigid_min_gap_mm']} mm)",
            flush=True,
        )

    # 2. Straight negative control (open -> fist direct interpolation — NEVER mixed with staged)
    q0, q1 = profile.pose("open"), profile.pose("fist")
    straight_samples = [(float(s), {j: q0[j] + float(s) * (q1[j] - q0[j]) for j in profile.JOINTS}) for s in s_grid]
    straight_res = evaluate_path("straight_control:open>fist", straight_samples, H, core_names, corners, bodies, link, coaxial, shapes, routes, profile)
    print(
        f"CONTROL  straight open>fist warn={straight_res['profile_warnings_count']:2d} "
        f"rigid_c={straight_res['rigid_contacts_count']:2d} (min {straight_res['rigid_min_gap_mm']} mm) "
        f"wire_c={straight_res['wire_bundle_contacts_count']:2d} (min {straight_res['wire_bundle_min_gap_mm']} mm) "
        f"thumb_wr_c={straight_res['thumb_wire_vs_foreign_rigid_contacts_count']:2d} (min {straight_res['thumb_wire_vs_foreign_rigid_min_gap_mm']} mm)",
        flush=True,
    )

    out = {
        "schema": "hand20.rig.staged_wire_check.v1",
        "skeleton_sha256": H.manifest["skeleton_sha256"],
        "steps_per_path": a.steps,
        "staged": staged_results,
        "straight_negative_control": straight_res,
        "seconds": round(time.time() - began, 1),
    }
    a.out.parent.mkdir(parents=True, exist_ok=True)
    a.out.write_text(json.dumps(out, indent=1) + "\n")


if __name__ == "__main__":
    main()
