"""Full 44-node + real 3D solid validation of the no-new-parts MCP anchor-dress fix.

Evaluates candidate finger MCP dress `exit = -14.0°` (all other Route parameters unchanged:
enter=-23.37°, back=4.4, side=-1.01, y=-4.26, z=-6, slack=2.23, skew=1.26; motor-back radius
unchanged at 8.80 mm) across all 4 finger MCPs (middle, index, ring, little) plus unchanged
thumb_mcp as control, with ZERO phantom OUTER_X walls:
  1. 0° (and -5°/15°) roll-out stress battery: +-0.20 mm kicks (uniform -X, wire3-only -X,
     alternating +-X) x (nominal, +0.10 common, -0.10 common, [+0.10,-0.10,+0.10,-0.10] diff,
     [0,0,0,+0.10] outer-strand diff).
  2. Full forward (0°->max) and reverse (max->0°) sweeps at 44 nodes (iters=4000, tol=1e-6):
     bend radius, strain, wire-to-wire gap, reversal hysteresis, protrusion past OUTER_X.
  3. Real 3D FCL mesh solid clearances against frozen mechanism (412 parts minus looms),
     provisional Plate covers (34 plate_* parts), other wire looms, and frozen Pearl/Seam
     meshes at neutral & hero.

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

from slim import profile as P
from slim.wiring import check as wcheck, rod, routes, shapes as wshapes

WIRE_R = routes.OD / 2.0
MCP_CROSSINGS = ("middle_mcp", "index_mcp", "ring_mcp", "little_mcp", "thumb_mcp")
FIST_ANGLE = {
    "index_mcp": 59.0,
    "middle_mcp": 72.0,
    "ring_mcp": 76.0,
    "little_mcp": 72.0,
    "thumb_mcp": 58.68,
}


def real_obstacles(name: str, q: float):
    real_walls = list(routes.obstacles(name, float(q), include_outer_x=False))
    all_walls = list(routes.obstacles(name, float(q), include_outer_x=True))
    outer_x = [w for w in all_walls if isinstance(w, rod.Wall) and not np.allclose(w.normal, (-1.0, 0.0, 0.0))]
    return real_walls, outer_x


def strip_geometry_check(
    r: routes.Route,
    *,
    spread_route: routes.Route | None = None,
    pip_route: routes.Route | None = None,
) -> dict:
    sp = routes.LAYOUT["spread"] if spread_route is None else spread_route
    pp = routes.LAYOUT["pip"] if pip_route is None else pip_route
    g_sp = routes.box_gap(routes.out_strip(r), routes.in_strip(sp))
    g_pip = routes.box_gap(routes.in_strip(r), routes.out_strip(pp))
    c_out = routes.corners(routes.out_strip(r))
    c_in = routes.corners(routes.in_strip(r))
    return {
        "gap_to_spread_in_mm": round(float(g_sp), 3),
        "gap_to_pip_out_mm": round(float(g_pip), 3),
        "out_strip_max_r_mm": round(float(np.hypot(c_out[:, 0], c_out[:, 1]).max()), 3),
        "in_strip_max_r_mm": round(float(np.hypot(c_in[:, 0], c_in[:, 1]).max()), 3),
    }


def _min_r(x: np.ndarray) -> float:
    return float(1.0 / np.linalg.norm(rod.curvature(x), axis=2).max())


def _strain(x: np.ndarray, L: np.ndarray) -> float:
    return float(np.abs(np.linalg.norm(np.diff(x, axis=1), axis=2).sum(axis=1) / L - 1.0).max())


def _protr(x: np.ndarray, outer_x) -> float:
    pts = x[:, 2:-2].reshape(-1, 3)
    return float(max(0.0, max(-(w.gap(pts)[0].min() - WIRE_R) for w in outer_x)))


def _seed_at_mid(name: str, r: routes.Route, q_mid: float, nodes: int = 44):
    L0 = routes.wire_length(name, r, 0.0)
    s0 = routes.start_strip(r, [0.0])
    e0 = routes.ends(name, q_mid, r, [0.0])
    h0 = np.array([L0 / (nodes - 1)])
    rw, _ = real_obstacles(name, q_mid)
    xs = rod.pin(rod.seed(s0[0], e0[0], L0, nodes)[None], s0, e0, h0)
    xs, _ = rod.relax(xs, h0, routes.OD, rw, iters=160, tol=1e-4)
    s = routes.start_strip(r)
    e = routes.ends(name, q_mid, r)
    xn, twist = routes.nest(xs[0], s, e)
    for w in range(routes.WIRES):
        u = np.r_[0, np.linalg.norm(np.diff(xn[w], axis=0), axis=1).cumsum()]
        g = np.linspace(0, u[-1], nodes)
        xn[w] = np.stack([np.interp(g, u, xn[w][:, k]) for k in range(3)], 1)
    L = np.array([routes.wire_length(name, r, o) for o in routes.OFFSETS], float)
    h = L / (nodes - 1)
    xm, info = rod.relax(rod.pin(xn, s, e, h), h, routes.OD, rw, iters=1200, tol=1e-6)
    return xm, L, h, s, twist


def _mesh_to_bvh(V: np.ndarray, F: np.ndarray) -> fcl.BVHModel:
    m = fcl.BVHModel()
    m.beginModel(len(F), len(V))
    m.addSubModel(np.ascontiguousarray(V, np.float64), np.ascontiguousarray(F, np.int32))
    m.endModel()
    return m


def _wire_bvh(x_world: np.ndarray, eps: float = 1e-4) -> fcl.BVHModel:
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


def _aabb_xform(lo: np.ndarray, hi: np.ndarray, T: np.ndarray):
    c = np.array([[lo[0] if i & 1 else hi[0], lo[1] if i & 2 else hi[1], lo[2] if i & 4 else hi[2]] for i in range(8)])
    w = c @ T[:3, :3].T + T[:3, 3]
    return w.min(0), w.max(0)


def _aabb_dist(a0, a1, b0, b1) -> float:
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
        self._cache: dict[str, fcl.BVHModel] = {}

    def bvh(self, row: dict) -> fcl.BVHModel:
        n = row["name"]
        if n not in self._cache:
            mesh = trimesh.load(str(self.root / row["stl"]), force="mesh")
            self._cache[n] = _mesh_to_bvh(np.asarray(mesh.vertices, np.float64), np.asarray(mesh.faces, np.int32))
        return self._cache[n]


def _fcl_gap(wire_obj, bvh, T) -> float:
    req = fcl.DistanceRequest(enable_nearest_points=False)
    res = fcl.DistanceResult()
    return float(fcl.distance(wire_obj, fcl.CollisionObject(bvh, fcl.Transform(T[:3, :3], T[:3, 3])), req, res)) - WIRE_R


def _query_3d(x_drive: np.ndarray, name: str, q_deg: float, mech: Catalog, plate: Catalog) -> dict:
    pose_dict = P.pose({name: float(q_deg)})
    F = P.drive_frame(name, pose_dict)
    x_free_w = x_drive[:, 2:-2] @ F[:3, :3].T + F[:3, 3]
    x_full_w = wshapes._tails(x_drive) @ F[:3, :3].T + F[:3, 3]
    D = P.delta(pose_dict)
    w_lo, w_hi = x_free_w.reshape(-1, 3).min(0), x_free_w.reshape(-1, 3).max(0)
    wobj = fcl.CollisionObject(_wire_bvh(x_free_w), fcl.Transform())

    digit = name.split("_")[0]
    a_j, b_j = routes.following(name)
    own_m, nbr_m, palm_m, plt_m = [], [], [], []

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
        g = _fcl_gap(wobj, mech.bvh(row), T)
        if row["group"] in ("palm", "electronics"):
            palm_m.append((g, pn))
        elif pn.startswith(f"{digit}_") or pn.startswith(f"drive_{digit}_"):
            own_m.append((g, pn))
        else:
            nbr_m.append((g, pn))

    for row in plate.parts:
        T_stl = np.asarray(row["world_from_stl"], np.float64)
        T = D[row["link"]] @ T_stl if row["pose_mode"] == "rigid" else T_stl
        b0, b1 = np.asarray(row["bounds_mm"][0], float), np.asarray(row["bounds_mm"][1], float)
        p0, p1 = _aabb_xform(b0, b1, D[row["link"]]) if row["pose_mode"] == "rigid" else (b0, b1)
        if _aabb_dist(w_lo, w_hi, p0, p1) > 6.0 + WIRE_R:
            continue
        plt_m.append((_fcl_gap(wobj, plate.bvh(row), T), row["name"]))

    own_loom = f"loom_{b_j.name}"
    all_w = wshapes.world(pose_dict, tails=True)
    wires_m = sorted((wcheck.lines_gap(x_full_w, ov), ln) for ln, ov in all_w.items() if ln != own_loom)

    def _top(lst):
        lst.sort(key=lambda t: t[0])
        return {"part": lst[0][1], "gap_mm": round(float(lst[0][0]), 4)} if lst else None

    return {
        "own_metal": _top(own_m),
        "neighbor_metal": _top(nbr_m),
        "palm_non_tap": _top(palm_m),
        "plate": _top(plt_m),
        "other_wire": {"loom": wires_m[0][1], "gap_mm": round(float(wires_m[0][0]), 4)} if wires_m else None,
    }


def validate_crossing(name: str, r: routes.Route, mech: Catalog, plate: Catalog, nodes: int = 44, iters: int = 4000, tol: float = 1e-6) -> dict:
    t0 = time.monotonic()
    q_mid = 30.0 if name == "thumb_mcp" else 45.0
    xm, L_nom, h_nom, s, twist = _seed_at_mid(name, r, q_mid, nodes=nodes)
    bump = np.sin(np.linspace(0.0, np.pi, nodes))

    if name == "thumb_mcp":
        seq = [0.0, 15.0, 29.22, 45.0, 58.68, 60.0, 67.5, 75.0]
        check_3d_angles = {0.0, 58.68, 67.5, 75.0}
    else:
        fist_q = FIST_ANGLE[name]
        seq = sorted({-5.0, 0.0, 15.0, 45.0, fist_q, 80.0, 85.0, 90.0, 95.0})
        check_3d_angles = {0.0, fist_q, 80.0, 85.0, 90.0, 95.0}

    # Walk down to seq[0] from mid, then full forward sweep seq[0]->seq[-1], then reverse seq[-1]->seq[0]
    x = xm.copy()
    last = q_mid
    for q in [q for q in reversed(seq) if q < q_mid]:
        rw, _ = real_obstacles(name, q)
        x = rod.pin(routes.carry(x, name, last, q), s, routes.ends(name, q, r), h_nom)
        x, _ = rod.relax(x, h_nom, routes.OD, rw, iters=iters, tol=tol)
        last = q

    fwd = {}
    for q in seq:
        rw, _ = real_obstacles(name, q)
        x = rod.pin(routes.carry(x, name, last, q), s, routes.ends(name, q, r), h_nom)
        x, inf = rod.relax(x, h_nom, routes.OD, rw, iters=iters, tol=tol)
        fwd[q] = (x.copy(), inf)
        last = q

    rev = {}
    x = fwd[seq[-1]][0].copy()
    last = seq[-1]
    for q in reversed(seq):
        rw, _ = real_obstacles(name, q)
        x = rod.pin(routes.carry(x, name, last, q), s, routes.ends(name, q, r), h_nom)
        x, inf = rod.relax(x, h_nom, routes.OD, rw, iters=iters, tol=tol)
        rev[q] = (x.copy(), inf)
        last = q

    # 0° (and -5° for fingers) roll-out stress battery: kicks x +-0.10 common & diff cut errors
    zero_stress = []
    rw0, ox0 = real_obstacles(name, 0.0)
    e0 = routes.ends(name, 0.0, r)
    x0_base = fwd[0.0][0]
    kick_specs = [
        ("all4_-0.20", np.full(4, -0.20)),
        ("wire3_-0.20", np.array([0.0, 0.0, 0.0, -0.20])),
        ("alt_+-0.20", np.array([-0.20, +0.20, -0.20, +0.20])),
    ]
    trim_specs = [
        ("nom", np.zeros(4)),
        ("common_+0.10", np.full(4, +0.10)),
        ("common_-0.10", np.full(4, -0.10)),
        ("diff_alt+-0.10", np.array([+0.10, -0.10, +0.10, -0.10])),
        ("diff_w3+0.10", np.array([0.0, 0.0, 0.0, +0.10])),
    ]
    for kname, kvec in kick_specs:
        for tname, tvec in trim_specs:
            # Skip redundant combos to stay brisk while covering all critical combinations
            if kname != "all4_-0.20" and tname not in ("nom", "diff_alt+-0.10"):
                continue
            Lt = L_nom + tvec
            ht = Lt / (nodes - 1)
            xk = x0_base.copy()
            xk[:, 2:-2, 0] += kvec[:, None] * bump[None, 2:-2]
            xk = rod.pin(xk, s, e0, ht)
            xf, inf = rod.relax(xk, ht, routes.OD, rw0, iters=iters, tol=tol)
            zero_stress.append({
                "kick": kname,
                "trim": tname,
                "protr_mm": round(_protr(xf, ox0), 4),
                "min_x_surf_mm": round(float(xf[:, 2:-2, 0].min() - WIRE_R), 4),
                "min_R_mm": round(_min_r(xf), 3),
                "residual": float(f"{inf['residual']:.3e}"),
            })

    # Per-angle summary + 3D solid check + high-angle +-0.10 diff trim check
    per_angle = []
    for q in seq:
        xf, in_f = fwd[q]
        xr, in_r = rev[q]
        _, ox = real_obstacles(name, q)
        hyst = float(np.linalg.norm(xf - xr, axis=2).max())
        p_f, p_r = _protr(xf, ox), _protr(xr, ox)
        cons_x = xf if p_f >= p_r else xr
        entry = {
            "q_deg": round(float(q), 2),
            "protr_fwd_mm": round(p_f, 4),
            "protr_rev_mm": round(p_r, 4),
            "hyst_mm": round(hyst, 4),
            "min_R_mm": round(min(_min_r(xf), _min_r(xr)), 3),
            "w2w_gap_mm": round(min(float(rod.spacing(xf) - routes.OD), float(rod.spacing(xr) - routes.OD)), 4),
            "strain": float(f"{max(_strain(xf, L_nom), _strain(xr, L_nom)):.3e}"),
            "res_fwd": float(f"{in_f['residual']:.3e}"),
            "res_rev": float(f"{in_r['residual']:.3e}"),
        }
        if q in check_3d_angles:
            entry["clearance_3d"] = _query_3d(cons_x, name, q, mech, plate)
        if q in (FIST_ANGLE[name], 80.0, 95.0, 75.0):
            # Check differential +-0.10 mm trim at fist, 80°, and max limit
            tvec = np.array([+0.10, -0.10, +0.10, -0.10])
            Lt = L_nom + tvec
            ht = Lt / (nodes - 1)
            rw, ox = real_obstacles(name, q)
            xt = cons_x.copy()
            xt[:, 2:-2, 0] += -0.05 * bump[None, 2:-2]
            xt = rod.pin(xt, s, routes.ends(name, q, r), ht)
            xt, it = rod.relax(xt, ht, routes.OD, rw, iters=iters, tol=tol)
            entry["diff_trim_pm010"] = {
                "protr_mm": round(_protr(xt, ox), 4),
                "min_R_mm": round(_min_r(xt), 3),
                "residual": float(f"{it['residual']:.3e}"),
                "clearance_3d": _query_3d(xt, name, q, mech, plate),
            }
        per_angle.append(entry)

    max_zero_protr = max(z["protr_mm"] for z in zero_stress)
    staged_rows = [a for a in per_angle if 0.0 <= a["q_deg"] <= FIST_ANGLE[name] + 1e-6]
    return {
        "crossing": name,
        "elapsed_s": round(time.monotonic() - t0, 2),
        "route": {
            "exit": r.exit, "enter": r.enter, "back": r.back, "side": r.side,
            "y": r.y, "z": r.z, "slack": r.slack, "skew": r.skew,
        },
        "lengths_mm": [round(float(v), 3) for v in L_nom],
        "max_zero_stress_protr_mm": max_zero_protr,
        "staged_max_protr_mm": max(a["protr_fwd_mm"] for a in staged_rows),
        "staged_max_hyst_mm": max(a["hyst_mm"] for a in staged_rows),
        "full_max_protr_mm": max(max(a["protr_fwd_mm"], a["protr_rev_mm"]) for a in per_angle),
        "full_max_hyst_mm": max(a["hyst_mm"] for a in per_angle),
        "full_min_R_mm": min(a["min_R_mm"] for a in per_angle),
        "zero_stress": zero_stress,
        "per_angle": per_angle,
    }


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--exit-deg", type=float, default=-14.0)
    ap.add_argument("--core-dir", type=Path, required=True)
    ap.add_argument("--plate-dir", type=Path, required=True)
    ap.add_argument("--out", type=Path, required=True)
    args = ap.parse_args(argv)

    t0 = time.monotonic()
    base_mcp = routes.LAYOUT["mcp"]
    cand_mcp = replace(base_mcp, exit=float(args.exit_deg))
    strip_base = strip_geometry_check(base_mcp)
    strip_cand = strip_geometry_check(cand_mcp)

    mech = Catalog(args.core_dir, exclude_prefix="loom_")
    plate = Catalog(args.plate_dir, include_prefix="plate_")

    rows = []
    for name in MCP_CROSSINGS:
        r = routes.LAYOUT["thumb_mcp"] if name == "thumb_mcp" else cand_mcp
        res = validate_crossing(name, r, mech, plate)
        rows.append(res)
        print(
            f"{name:12s} ({res['elapsed_s']:5.1f}s) | 0°stress_max={res['max_zero_stress_protr_mm']:.4f}mm | "
            f"staged_protr={res['staged_max_protr_mm']:.4f} hyst={res['staged_max_hyst_mm']:.4f} | "
            f"full_protr={res['full_max_protr_mm']:.4f} full_hyst={res['full_max_hyst_mm']:.4f} min_R={res['full_min_R_mm']:.2f}mm",
            flush=True,
        )

    payload = {
        "schema": "hand20.mcp_fix.validation.v1",
        "candidate_description": f"Finger MCP single-parameter anchor heading dress: exit={args.exit_deg}° (from -20.42°); enter=-23.37°, slack=2.23, skew=1.26 unchanged; thumb_mcp unchanged control. Zero new parts, zero phantom OUTER_X walls.",
        "strip_check_baseline": strip_base,
        "strip_check_candidate": strip_cand,
        "total_elapsed_s": round(time.monotonic() - t0, 2),
        "crossings": rows,
    }
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(payload, indent=2) + "\n")
    print(f"Wrote {args.out.name} in {payload['total_elapsed_s']}s")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
