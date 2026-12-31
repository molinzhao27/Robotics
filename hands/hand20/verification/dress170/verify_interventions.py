"""Stage 2: Verify minimal foil-margin interventions across all 4 failing route templates.

Targets >= +0.15..+0.20 mm inside TAP_R=7.80 mm (max_r <= 7.65 mm) and 0.0% OCCT BRep
PASS_R=7.95 mm clamp clipping with zero hardware changes and zero phantom OUTER_X walls:
  - spread    : y=-4.20, z=-5.50 (from -4.50, -5.78)
  - mcp       : exit=-14.0, back=4.00, y=-3.90, z=-4.75 (from -14.0, 4.40, -4.26, -6.00)
  - pip       : back=4.10, z=-3.95 (from 4.40, -6.00)
  - thumb_mcp : y=-4.60, z=-4.10 (from -6.10, -4.99)
  (thumb_opposition and thumb_cmc already pass >= +0.198 mm foil margin, 0.0% clip.)

Evaluates:
  1. Complete 20-motor-back termination & OCCT BRep clipping audit (before vs after).
  2. Free-space elastic-rod equilibrium (no phantom OUTER_X, tol=1e-6) across 0..80 deg,
     named poses (neutral, hero, rest, fist), and full joint limits, including 0 deg
     -0.20 mm kick stability and worst-case corner errors (+-0.15 mm pos, +-2 deg angle,
     +-0.10 mm cut error).
  3. Real 3D FCL clearances against frozen mechanism (412 parts minus looms), provisional
     Plate covers, and adjacent wire looms.

No host paths are written into output JSON.
"""
from __future__ import annotations

import argparse
from dataclasses import replace
import json
import os
from pathlib import Path
import time

for _v in (
    "OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS",
    "BLIS_NUM_THREADS", "VECLIB_MAXIMUM_THREADS", "NUMEXPR_NUM_THREADS",
):
    os.environ[_v] = "1"

import fcl
import numpy as np
import trimesh

from slim import electronics, profile as P
from slim.wiring import check as wcheck, rod, routes, shapes as wshapes

from . import audit_all_taps as aat

WIRE_R = routes.OD / 2.0
FIST_Q = {
    "index_mcp": 59.0, "middle_mcp": 72.0, "ring_mcp": 76.0, "little_mcp": 72.0,
    "thumb_mcp": 58.68,
    "index_pip": 94.0, "middle_pip": 96.0, "ring_pip": 90.0, "little_pip": 85.0,
}


def build_proposed_layout(route168_layout: dict[str, routes.Route]) -> dict[str, routes.Route]:
    out = dict(route168_layout)
    out["spread"] = replace(out["spread"], y=-4.20, z=-5.50)
    out["mcp"] = replace(out["mcp"], exit=-14.0, back=4.00, y=-3.90, z=-4.75)
    out["pip"] = replace(out["pip"], back=4.10, z=-3.95)
    out["thumb_mcp"] = replace(out["thumb_mcp"], y=-4.60, z=-4.10)
    return out


def real_obstacles(name: str, q: float):
    obs = routes.obstacles(name, float(q))
    # routes.obstacles on base158 always includes outer_x at indices 4,5
    return list(obs[:4]) + list(obs[6:]), list(obs[4:6])


def _min_r(x: np.ndarray) -> float:
    return float(1.0 / np.linalg.norm(rod.curvature(x), axis=2).max())


def _strain(x: np.ndarray, L: np.ndarray) -> float:
    return float(np.abs(np.linalg.norm(np.diff(x, axis=1), axis=2).sum(axis=1) / L - 1.0).max())


def _protr(x: np.ndarray, outer_x) -> float:
    pts = x[:, 2:-2].reshape(-1, 3)
    return float(max(0.0, max(-(w.gap(pts)[0].min() - WIRE_R) for w in outer_x)))


def _solve_angles(name: str, r: routes.Route, angles_seq: list[float], L_override: np.ndarray | None = None,
                  nodes: int = 36, iters: int = 2500, tol: float = 1e-6, kick_0_mm: float = -0.20):
    L = L_override if L_override is not None else np.array([routes.wire_length(name, r, o) for o in routes.OFFSETS], float)
    h = L / (nodes - 1)
    s = routes.start_strip(r)
    bump = np.sin(np.linspace(0.0, np.pi, nodes))

    lo, hi = routes.following(name)[0].limits
    q_mid = float((lo + hi) / 2.0)
    L0 = float(np.mean(L))
    s0 = routes.start_strip(r, [0.0])
    e0 = routes.ends(name, q_mid, r, [0.0])
    h0 = np.array([L0 / (nodes - 1)])
    rw_m, _ = real_obstacles(name, q_mid)
    xs = rod.pin(rod.seed(s0[0], e0[0], L0, nodes)[None], s0, e0, h0)
    xs, _ = rod.relax(xs, h0, routes.OD, rw_m, iters=120, tol=1e-4)
    xn, _ = routes.nest(xs[0], s, routes.ends(name, q_mid, r))
    for w in range(routes.WIRES):
        u = np.r_[0, np.linalg.norm(np.diff(xn[w], axis=0), axis=1).cumsum()]
        g = np.linspace(0, u[-1], nodes)
        xn[w] = np.stack([np.interp(g, u, xn[w][:, k]) for k in range(3)], 1)
    xm, _ = rod.relax(rod.pin(xn, s, routes.ends(name, q_mid, r), h), h, routes.OD, rw_m, iters=800, tol=1e-5)

    # Walk down and up from q_mid
    below = sorted([q for q in angles_seq if q <= q_mid], reverse=True)
    above = sorted([q for q in angles_seq if q > q_mid])
    sols = {}
    for branch in (below, above):
        x, last = xm.copy(), q_mid
        for q in branch:
            rw, _ = real_obstacles(name, q)
            x = rod.pin(routes.carry(x, name, last, q), s, routes.ends(name, q, r), h)
            x, inf = rod.relax(x, h, routes.OD, rw, iters=iters, tol=tol)
            sols[q] = (x.copy(), inf)
            last = q

    # Apply -0.20 mm X kick at 0.0 if 0.0 in angles_seq
    kick0 = None
    if 0.0 in sols and kick_0_mm != 0.0:
        rw0, ox0 = real_obstacles(name, 0.0)
        xk = sols[0.0][0].copy()
        xk[:, 2:-2, 0] += kick_0_mm * bump[None, 2:-2]
        xk = rod.pin(xk, s, routes.ends(name, 0.0, r), h)
        xk, ik = rod.relax(xk, h, routes.OD, rw0, iters=iters, tol=tol)
        kick0 = {
            "protr_mm": round(_protr(xk, ox0), 4),
            "min_R_mm": round(_min_r(xk), 2),
            "res": float(f"{ik['residual']:.2e}"),
        }

    out = {}
    for q in sorted(sols):
        xq, inf = sols[q]
        _, ox = real_obstacles(name, q)
        out[str(round(q, 2))] = {
            "protr_mm": round(_protr(xq, ox), 4),
            "min_R_mm": round(_min_r(xq), 2),
            "w2w_gap_mm": round(float(rod.spacing(xq) - routes.OD), 4),
            "strain": float(f"{_strain(xq, L):.2e}"),
            "res": float(f"{inf['residual']:.2e}"),
        }
    return L, out, kick0, {q: xq for q, (xq, _) in sols.items()}


def _mesh_to_bvh(V, F):
    m = fcl.BVHModel()
    m.beginModel(len(F), len(V))
    m.addSubModel(np.ascontiguousarray(V, np.float64), np.ascontiguousarray(F, np.int32))
    m.endModel()
    return m


def _wire_bvh(x_world: np.ndarray, eps: float = 1e-4):
    verts, faces, idx = [], [], 0
    for w in range(x_world.shape[0]):
        pts = x_world[w]
        for i in range(len(pts) - 1):
            p0, p1 = pts[i], pts[i + 1]
            d = p1 - p0
            u = np.cross(d, (1.0, 0.0, 0.0)) if abs(d[0]) < 0.9 * np.linalg.norm(d) else np.cross(d, (0.0, 1.0, 0.0))
            nu = np.linalg.norm(u)
            u = (u / nu * eps) if nu > 1e-12 else np.array([eps, 0.0, 0.0])
            verts.extend([p0, p1, p0 + u])
            faces.append([idx, idx + 1, idx + 2])
            idx += 3
    return _mesh_to_bvh(np.asarray(verts, np.float64), np.asarray(faces, np.int32))


def _aabb_xform(lo, hi, T):
    c = np.array([[lo[0] if i & 1 else hi[0], lo[1] if i & 2 else hi[1], lo[2] if i & 4 else hi[2]] for i in range(8)])
    w = c @ T[:3, :3].T + T[:3, 3]
    return w.min(0), w.max(0)


def _aabb_dist(a0, a1, b0, b1):
    return float(np.linalg.norm(np.maximum(0.0, np.maximum(a0 - b1, b0 - a1))))


class Catalog:
    def __init__(self, root: Path, include_prefix: str | None = None, exclude_prefix: str | None = None):
        self.root = root
        m = json.loads((root / "manifest.json").read_text())
        self.parts = [
            p for p in m["parts"]
            if (include_prefix is None or p["name"].startswith(include_prefix))
            and (exclude_prefix is None or not p["name"].startswith(exclude_prefix))
        ]
        self._cache = {}

    def bvh(self, row):
        n = row["name"]
        if n not in self._cache:
            mesh = trimesh.load(str(self.root / row["stl"]), force="mesh")
            self._cache[n] = _mesh_to_bvh(np.asarray(mesh.vertices, np.float64), np.asarray(mesh.faces, np.int32))
        return self._cache[n]


def query_3d(x_drive: np.ndarray, name: str, q_deg: float, mech: Catalog, plate: Catalog) -> dict:
    pose_dict = P.pose({name: float(q_deg)})
    F = P.drive_frame(name, pose_dict)
    x_free_w = x_drive[:, 2:-2] @ F[:3, :3].T + F[:3, 3]
    x_full_w = wshapes._tails(x_drive) @ F[:3, :3].T + F[:3, 3]
    D = P.delta(pose_dict)
    w_lo, w_hi = x_free_w.reshape(-1, 3).min(0), x_free_w.reshape(-1, 3).max(0)
    wobj = fcl.CollisionObject(_wire_bvh(x_free_w), fcl.Transform())
    req = fcl.DistanceRequest(enable_nearest_points=False)

    digit = name.split("_")[0]
    a_j, b_j = routes.following(name)
    own_m, nbr_m, plt_m = [], [], []
    for row in mech.parts:
        pn = row["name"]
        if pn.startswith(f"drive_{a_j.name}_") or pn.startswith(f"drive_{b_j.name}_") or pn.startswith("tap_"):
            continue
        T_stl = np.asarray(row["world_from_stl"], np.float64)
        T = D[row["link"]] @ T_stl if row["pose_mode"] == "rigid" else T_stl
        b0, b1 = np.asarray(row["bounds_mm"][0], float), np.asarray(row["bounds_mm"][1], float)
        p0, p1 = _aabb_xform(b0, b1, D[row["link"]]) if row["pose_mode"] == "rigid" else (b0, b1)
        if _aabb_dist(w_lo, w_hi, p0, p1) > 5.0 + WIRE_R:
            continue
        res = fcl.DistanceResult()
        g = float(fcl.distance(wobj, fcl.CollisionObject(mech.bvh(row), fcl.Transform(T[:3, :3], T[:3, 3])), req, res)) - WIRE_R
        if pn.startswith(f"{digit}_") or pn.startswith(f"drive_{digit}_"):
            own_m.append((g, pn))
        elif row["group"] not in ("palm", "electronics"):
            nbr_m.append((g, pn))

    for row in plate.parts:
        T_stl = np.asarray(row["world_from_stl"], np.float64)
        T = D[row["link"]] @ T_stl if row["pose_mode"] == "rigid" else T_stl
        b0, b1 = np.asarray(row["bounds_mm"][0], float), np.asarray(row["bounds_mm"][1], float)
        p0, p1 = _aabb_xform(b0, b1, D[row["link"]]) if row["pose_mode"] == "rigid" else (b0, b1)
        if _aabb_dist(w_lo, w_hi, p0, p1) > 6.0 + WIRE_R:
            continue
        res = fcl.DistanceResult()
        g = float(fcl.distance(wobj, fcl.CollisionObject(plate.bvh(row), fcl.Transform(T[:3, :3], T[:3, 3])), req, res)) - WIRE_R
        plt_m.append((g, row["name"]))

    own_loom = f"loom_{b_j.name}"
    all_w = wshapes.world(pose_dict, tails=True)
    w_min = min((wcheck.lines_gap(x_full_w, ov), ln) for ln, ov in all_w.items() if ln != own_loom)

    own_m.sort(key=lambda t: t[0])
    nbr_m.sort(key=lambda t: t[0])
    plt_m.sort(key=lambda t: t[0])
    return {
        "own_metal_mm": round(own_m[0][0], 4) if own_m else None,
        "own_part": own_m[0][1] if own_m else None,
        "neighbor_metal_mm": round(nbr_m[0][0], 4) if nbr_m else None,
        "plate_mm": round(plt_m[0][0], 4) if plt_m else None,
        "plate_part": plt_m[0][1] if plt_m else None,
        "other_wire_mm": round(float(w_min[0]), 4),
    }


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--routes-py", type=Path, required=True)
    ap.add_argument("--core-dir", type=Path, required=True)
    ap.add_argument("--plate-dir", type=Path, required=True)
    ap.add_argument("--out", type=Path, required=True)
    args = ap.parse_args(argv)

    t0 = time.monotonic()
    # Warm base158 shapes.npz cache before overlaying LAYOUT in memory
    wshapes._data()
    r168_layout = aat.load_overlay_layout(args.routes_py)
    prop_layout = build_proposed_layout(r168_layout)

    # 1. Audit BEFORE (route168)
    routes.LAYOUT.clear()
    routes.LAYOUT.update(r168_layout)
    before_routes = {k: aat.audit_route(k, v) for k, v in routes.LAYOUT.items()}
    before_motors = aat.audit_all_20_motors()

    # 2. Audit AFTER (proposed)
    routes.LAYOUT.clear()
    routes.LAYOUT.update(prop_layout)
    after_routes = {k: aat.audit_route(k, v) for k, v in routes.LAYOUT.items()}
    after_motors = aat.audit_all_20_motors()

    print("=== BEFORE vs AFTER TERMINATION MARGIN (TAP_R=7.80, PASS_R=7.95, STATOR_R=8.00) ===", flush=True)
    for k in routes.LAYOUT:
        bo, bi = before_routes[k]["out_strip"], before_routes[k]["in_strip"]
        ao, ai = after_routes[k]["out_strip"], after_routes[k]["in_strip"]
        print(
            f"  {k:17s} | OUT {bo['max_r_mm']:.3f}->{ao['max_r_mm']:.3f}(m={ao['margin_to_foil_mm']:+.3f},clip={ao['brep_clip']['clipped_by_pass_7p95_pct']:.1f}%) | "
            f"IN {bi['max_r_mm']:.3f}->{ai['max_r_mm']:.3f}(m={ai['margin_to_foil_mm']:+.3f},clip={ai['brep_clip']['clipped_by_pass_7p95_pct']:.1f}%)",
            flush=True,
        )

    # 3. Verify motion, 0..80 deg + named + full limits + corner errors + 3D clearances on proposed routes
    mech = Catalog(args.core_dir, exclude_prefix="loom_")
    plate = Catalog(args.plate_dir, include_prefix="plate_")

    test_plan = [
        ("index_spread", [-15.0, -8.0, 0.0, 8.0, 15.0], [-15.0, 0.0]),
        ("middle_spread", [-7.0, 0.0, 7.0], [-7.0, 0.0]),
        ("little_spread", [-16.0, 0.0, 16.0], [0.0, 16.0]),
        ("middle_mcp", [0.0, 45.0, 72.0, 80.0, 95.0], [0.0, 72.0, 80.0, 95.0]),
        ("index_mcp", [0.0, 45.0, 59.0, 80.0, 95.0], [0.0, 59.0, 80.0, 95.0]),
        ("ring_mcp", [0.0, 45.0, 76.0, 80.0, 95.0], [0.0, 76.0, 80.0, 95.0]),
        ("little_mcp", [0.0, 45.0, 72.0, 80.0, 95.0], [0.0, 72.0, 80.0, 95.0]),
        ("middle_pip", [0.0, 45.0, 80.0, 96.0, 110.0], [0.0, 80.0, 96.0, 110.0]),
        ("little_pip", [0.0, 45.0, 80.0, 85.0, 110.0], [0.0, 80.0, 85.0, 110.0]),
        ("thumb_mcp", [0.0, 29.22, 58.68, 67.5, 75.0], [0.0, 58.68, 75.0]),
    ]

    motion_checks = {}
    print("\n=== MOTION, CORNER-ERROR & 3D CLEARANCE VERIFICATION (NO PHANTOM WALLS) ===", flush=True)
    for cname, seq, q3d_list in test_plan:
        r_p = routes.route(cname)
        L_p, ang_nom, kick0_nom, curves_nom = _solve_angles(cname, r_p, seq)

        # Corner error check: +-0.15 mm outward position + -2 deg exit + +2 deg enter + +0.10 mm cut
        r_corner = replace(r_p, exit=r_p.exit - 2.0, enter=r_p.enter + 2.0, back=r_p.back + 0.15, y=r_p.y - 0.15, z=r_p.z - 0.15)
        corner_audit = aat.audit_route(f"{cname}_corner", r_corner)
        _, ang_c, kick0_c, _ = _solve_angles(cname, r_corner, seq, L_override=L_p + 0.10)

        c3d = {str(round(q, 2)): query_3d(curves_nom[q], cname, q, mech, plate) for q in q3d_list}
        motion_checks[cname] = {
            "lengths_mm": [round(float(v), 3) for v in L_p],
            "nominal": ang_nom,
            "kick0_nom": kick0_nom,
            "corner_err_out_max_r_mm": corner_audit["out_strip"]["max_r_mm"],
            "corner_err_in_max_r_mm": corner_audit["in_strip"]["max_r_mm"],
            "corner_err_motion": ang_c,
            "corner_err_kick0": kick0_c,
            "clearance_3d": c3d,
        }
        max_p = max(v["protr_mm"] for v in ang_nom.values())
        min_r = min(v["min_R_mm"] for v in ang_nom.values())
        k0 = kick0_nom["protr_mm"] if kick0_nom else 0.0
        k0c = kick0_c["protr_mm"] if kick0_c else 0.0
        w_plt = min((v["plate_mm"] for v in c3d.values() if v["plate_mm"] is not None), default=99.0)
        w_own = min((v["own_metal_mm"] for v in c3d.values() if v["own_metal_mm"] is not None), default=99.0)
        w_wir = min((v["other_wire_mm"] for v in c3d.values() if v["other_wire_mm"] is not None), default=99.0)
        print(
            f"  {cname:14s} | nom: max_protr={max_p:.3f} min_R={min_r:5.2f} k0={k0:.3f} | "
            f"corner(r_o={corner_audit['out_strip']['max_r_mm']:.2f},r_i={corner_audit['in_strip']['max_r_mm']:.2f},k0={k0c:.3f}) | "
            f"3D(own={w_own:.3f},plt={w_plt:.3f},wire={w_wir:.3f})",
            flush=True,
        )

    payload = {
        "schema": "hand20.dress170.audit.v1",
        "elapsed_s": round(time.monotonic() - t0, 2),
        "targets_mm": {"tap_foil_r": aat.TAP_R, "pass_bore_r": aat.PASS_R, "stator_r": aat.STATOR_R, "target_foil_margin": [0.15, 0.20]},
        "before_route168": {"routes": before_routes, "motors": before_motors},
        "after_proposed": {"routes": after_routes, "motors": after_motors},
        "motion_and_3d_verification": motion_checks,
    }
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(payload, indent=2) + "\n")
    print(f"Wrote {args.out.name} in {payload['elapsed_s']}s")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
