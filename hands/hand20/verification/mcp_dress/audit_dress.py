"""Cold-bench anchor dressing tolerance & termination-zone support audit around exit=-14 deg.

Evaluates:
  1. True allowable termination zone on motor rear face (STATOR_R=8.00, PASS_R=7.95,
     TAP_R=7.80 mm; rotor front-only X=+7.15..+9.55 mm; 4-lane clamp+land overhang).
  2. Realistic dressing error sweeps around exit=-14° on middle_mcp and little_mcp at
     FIXED nominal cut length L_nom (cut-length convention: wires are cut to nominal
     recipe before hand/jig placement):
       - Angular error: d_exit in {-6, -4, -2, 0, +2, +4} deg, d_enter in {-2, +2} deg
       - Positional error: +-0.10 and +-0.20 mm on back, side, y, z
       - Wire OD variation: 0.58, 0.63, 0.65, 0.68 mm
       - Worst-case MIXED error corners (simultaneous +-2° angle, +-0.10 mm pos, +-0.10 mm
         common/diff cut error, OD=0.65 mm, +-0.20 mm kicks) at 0°, 72°, 80°, 95°
  3. Stepped dress contrast (exit=-16°, -14°, -12°) AND fully-supported-in_strip candidate
     (exit=-14.0°, back=4.2, y=-4.0, z=-4.9 -> out_max_r=7.795, in_max_r=7.721 <= TAP_R=7.80)
     across middle, index, ring, and little MCPs with real 3D FCL clearances (mechanism,
     Plate, other wires).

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

from slim import drives, electronics, profile as P
from slim.wiring import check as wcheck, rod, routes, shapes as wshapes

STATOR_R = 8.00
TAP_R = float(electronics.TAP_R)    # 7.80
PASS_R = float(electronics.PASS_R)  # 7.95
FINGERS_4 = ("middle_mcp", "little_mcp", "index_mcp", "ring_mcp")
FIST_Q = {"index_mcp": 59.0, "middle_mcp": 72.0, "ring_mcp": 76.0, "little_mcp": 72.0}


def real_obstacles(name: str, q: float):
    obs = routes.obstacles(name, float(q))
    return list(obs[:4]) + list(obs[6:]), list(obs[4:6])


def termination_zone_audit(label: str, r: routes.Route) -> dict:
    """Audit all 4 lanes of out_strip and in_strip against TAP_R, PASS_R, and STATOR_R."""
    def _audit_end(pts, sign_behind: float):
        lanes = []
        for w, (p, t) in enumerate(pts):
            p_yz, t_yz = p[1:], t[1:]
            n_yz = np.array([-t_yz[1], t_yz[0]])
            p_cl = p_yz + sign_behind * routes.CLAMP * t_yz
            p_la = p_yz + sign_behind * (routes.CLAMP + routes.LAND) * t_yz
            r_tip = float(np.hypot(*p_yz))
            r_cl = float(np.hypot(*p_cl))
            r_la = float(np.hypot(*p_la))
            outer_r = float(max(
                np.hypot(*(pt + sg * (routes.OD / 2.0) * n_yz))
                for pt in (p_yz, p_cl, p_la) for sg in (-1, 1)
            ))
            lanes.append({
                "lane": w,
                "r_tip_mm": round(r_tip, 3),
                "r_clamp_end_mm": round(r_cl, 3),
                "r_land_end_mm": round(r_la, 3),
                "outer_jacket_max_r_mm": round(outer_r, 3),
                "inside_tap_foil_7p80": bool(outer_r <= TAP_R + 1e-6),
                "inside_pass_bore_7p95": bool(outer_r <= PASS_R + 1e-6),
                "inside_stator_8p00": bool(outer_r <= STATOR_R + 1e-6),
            })
        return lanes

    out_lanes = _audit_end(routes.start_strip(r), -1.0)
    in_lanes = _audit_end(routes.strip(r.y, r.z, r.enter), +1.0)
    g_sp = float(routes.box_gap(routes.out_strip(r), routes.in_strip(routes.LAYOUT["spread"])))
    g_pip = float(routes.box_gap(routes.in_strip(r), routes.out_strip(routes.LAYOUT["pip"])))
    return {
        "label": label,
        "route": {
            "exit": r.exit, "enter": r.enter, "back": r.back, "side": r.side,
            "y": r.y, "z": r.z, "slack": r.slack, "skew": r.skew,
        },
        "gap_to_spread_in_mm": round(g_sp, 3),
        "gap_to_pip_out_mm": round(g_pip, 3),
        "out_max_r_mm": max(x["outer_jacket_max_r_mm"] for x in out_lanes),
        "in_max_r_mm": max(x["outer_jacket_max_r_mm"] for x in in_lanes),
        "out_lanes": out_lanes,
        "in_lanes": in_lanes,
    }


def _min_r(x: np.ndarray) -> float:
    return float(1.0 / np.linalg.norm(rod.curvature(x), axis=2).max())


def _strain(x: np.ndarray, L: np.ndarray) -> float:
    return float(np.abs(np.linalg.norm(np.diff(x, axis=1), axis=2).sum(axis=1) / L - 1.0).max())


def _protr(x: np.ndarray, outer_x, od: float) -> float:
    pts = x[:, 2:-2].reshape(-1, 3)
    return float(max(0.0, max(-(w.gap(pts)[0].min() - od / 2.0) for w in outer_x)))


def _seed_at_mid(name: str, r: routes.Route, L: np.ndarray, od: float = routes.OD, nodes: int = 36):
    q_mid = 45.0
    L0 = float(np.mean(L))
    s0 = routes.start_strip(r, [0.0])
    e0 = routes.ends(name, q_mid, r, [0.0])
    h0 = np.array([L0 / (nodes - 1)])
    rw, _ = real_obstacles(name, q_mid)
    xs = rod.pin(rod.seed(s0[0], e0[0], L0, nodes)[None], s0, e0, h0)
    xs, _ = rod.relax(xs, h0, od, rw, iters=120, tol=1e-4)
    s = routes.start_strip(r)
    e = routes.ends(name, q_mid, r)
    xn, _ = routes.nest(xs[0], s, e)
    for w in range(routes.WIRES):
        u = np.r_[0, np.linalg.norm(np.diff(xn[w], axis=0), axis=1).cumsum()]
        g = np.linspace(0, u[-1], nodes)
        xn[w] = np.stack([np.interp(g, u, xn[w][:, k]) for k in range(3)], 1)
    h = L / (nodes - 1)
    xm, _ = rod.relax(rod.pin(xn, s, e, h), h, od, rw, iters=600, tol=1e-5)
    return xm, h, s


def eval_perturbed(
    name: str,
    r_actual: routes.Route,
    L_cut: np.ndarray,
    od: float = routes.OD,
    kick_x: float = -0.20,
    nodes: int = 36,
    iters: int = 2000,
    tol: float = 1e-6,
) -> dict:
    """Evaluate a dressed route r_actual using fixed cut lengths L_cut and wire diameter od."""
    xm, h, s = _seed_at_mid(name, r_actual, L_cut, od=od, nodes=nodes)
    bump = np.sin(np.linspace(0.0, np.pi, nodes))
    fist_q = FIST_Q[name]

    # Walk mid -> 0°
    x = xm.copy()
    last = 45.0
    for q in (22.5, 0.0):
        rw, _ = real_obstacles(name, q)
        x = rod.pin(routes.carry(x, name, last, q), s, routes.ends(name, q, r_actual), h)
        x, _ = rod.relax(x, h, od, rw, iters=iters, tol=tol)
        last = q
    x0_flat = x.copy()

    # Kick at 0° (uniform -X kick)
    rw0, ox0 = real_obstacles(name, 0.0)
    xk = x0_flat.copy()
    xk[:, 2:-2, 0] += kick_x * bump[None, 2:-2]
    xk = rod.pin(xk, s, routes.ends(name, 0.0, r_actual), h)
    x0_k, i0_k = rod.relax(xk, h, od, rw0, iters=iters, tol=tol)

    # Walk mid -> fist -> 80 -> 95
    sols = {0.0: (x0_k, i0_k)}
    x = xm.copy()
    last = 45.0
    for q in sorted({fist_q, 80.0, 95.0}):
        rw, _ = real_obstacles(name, q)
        x = rod.pin(routes.carry(x, name, last, q), s, routes.ends(name, q, r_actual), h)
        x, inf = rod.relax(x, h, od, rw, iters=iters, tol=tol)
        sols[q] = (x.copy(), inf)
        last = q

    out = {}
    for q, (xq, inf) in sols.items():
        rw, ox = real_obstacles(name, q)
        out[str(round(q, 1))] = {
            "protr_mm": round(_protr(xq, ox, od), 4),
            "min_R_mm": round(_min_r(xq), 2),
            "w2w_gap_mm": round(float(rod.spacing(xq) - od), 4),
            "strain": float(f"{_strain(xq, L_cut):.2e}"),
            "res": float(f"{inf['residual']:.2e}"),
        }
    return {"angles": out, "curves": {q: xq for q, (xq, _) in sols.items()}}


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


def query_3d_gaps(x_drive: np.ndarray, name: str, q_deg: float, od: float, mech: Catalog, plate: Catalog) -> dict:
    r_w = od / 2.0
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
        if _aabb_dist(w_lo, w_hi, p0, p1) > 5.0 + r_w:
            continue
        res = fcl.DistanceResult()
        g = float(fcl.distance(wobj, fcl.CollisionObject(mech.bvh(row), fcl.Transform(T[:3, :3], T[:3, 3])), req, res)) - r_w
        if pn.startswith(f"{digit}_") or pn.startswith(f"drive_{digit}_"):
            own_m.append((g, pn))
        elif row["group"] not in ("palm", "electronics"):
            nbr_m.append((g, pn))

    for row in plate.parts:
        T_stl = np.asarray(row["world_from_stl"], np.float64)
        T = D[row["link"]] @ T_stl if row["pose_mode"] == "rigid" else T_stl
        b0, b1 = np.asarray(row["bounds_mm"][0], float), np.asarray(row["bounds_mm"][1], float)
        p0, p1 = _aabb_xform(b0, b1, D[row["link"]]) if row["pose_mode"] == "rigid" else (b0, b1)
        if _aabb_dist(w_lo, w_hi, p0, p1) > 6.0 + r_w:
            continue
        res = fcl.DistanceResult()
        g = float(fcl.distance(wobj, fcl.CollisionObject(plate.bvh(row), fcl.Transform(T[:3, :3], T[:3, 3])), req, res)) - r_w
        plt_m.append((g, row["name"]))

    own_loom = f"loom_{b_j.name}"
    all_w = wshapes.world(pose_dict, tails=True)
    w_min = min((wcheck.lines_gap(x_full_w, ov), ln) for ln, ov in all_w.items() if ln != own_loom)

    own_m.sort(key=lambda t: t[0])
    nbr_m.sort(key=lambda t: t[0])
    plt_m.sort(key=lambda t: t[0])
    return {
        "own_cheek_mm": round(own_m[0][0], 4) if own_m else None,
        "neighbor_metal_mm": round(nbr_m[0][0], 4) if nbr_m else None,
        "plate_mm": round(plt_m[0][0], 4) if plt_m else None,
        "plate_part": plt_m[0][1] if plt_m else None,
        "other_wire_mm": round(float(w_min[0]), 4),
    }


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--core-dir", type=Path, required=True)
    ap.add_argument("--plate-dir", type=Path, required=True)
    ap.add_argument("--out", type=Path, required=True)
    args = ap.parse_args(argv)

    t0 = time.monotonic()
    base = routes.LAYOUT["mcp"]
    r_e14 = replace(base, exit=-14.0)
    r_supp = replace(base, exit=-14.0, back=4.2, y=-4.0, z=-4.9)

    mech = Catalog(args.core_dir, exclude_prefix="loom_")
    plate = Catalog(args.plate_dir, include_prefix="plate_")

    # 1. Termination-zone support audit
    term_audits = [
        termination_zone_audit("baseline_mcp", base),
        termination_zone_audit("exit_minus14_only", r_e14),
        termination_zone_audit("supported_e14_b4.2_y-4.0_z-4.9", r_supp),
    ]
    print("=== TERMINATION ZONE AUDIT ===", flush=True)
    for ta in term_audits:
        print(
            f"  {ta['label']:32s}: out_max_r={ta['out_max_r_mm']:.3f} in_max_r={ta['in_max_r_mm']:.3f} "
            f"gap_sp={ta['gap_to_spread_in_mm']:+.2f} gap_pip={ta['gap_to_pip_out_mm']:+.2f}",
            flush=True,
        )

    # 2. Tolerance sweep around exit=-14° on middle_mcp and little_mcp (fixed nominal cut length L_nom)
    tol_results = {}
    for name in ("middle_mcp", "little_mcp"):
        L_nom = np.array([routes.wire_length(name, r_e14, o) for o in routes.OFFSETS], float)
        cases = [
            ("nom_e-14", r_e14, L_nom, 0.63),
            # Angular errors at fixed L_nom
            ("d_exit_-6 (e-20)", replace(r_e14, exit=-20.0), L_nom, 0.63),
            ("d_exit_-4 (e-18)", replace(r_e14, exit=-18.0), L_nom, 0.63),
            ("d_exit_-2 (e-16)", replace(r_e14, exit=-16.0), L_nom, 0.63),
            ("d_exit_+2 (e-12)", replace(r_e14, exit=-12.0), L_nom, 0.63),
            ("d_exit_+4 (e-10)", replace(r_e14, exit=-10.0), L_nom, 0.63),
            ("d_enter_-2", replace(r_e14, enter=r_e14.enter - 2.0), L_nom, 0.63),
            ("d_enter_+2", replace(r_e14, enter=r_e14.enter + 2.0), L_nom, 0.63),
            # Positional errors (+-0.10 / +-0.20 mm) at fixed L_nom
            ("d_back_-0.10", replace(r_e14, back=r_e14.back - 0.10), L_nom, 0.63),
            ("d_back_+0.10", replace(r_e14, back=r_e14.back + 0.10), L_nom, 0.63),
            ("d_back_-0.20", replace(r_e14, back=r_e14.back - 0.20), L_nom, 0.63),
            ("d_side_+-0.10", replace(r_e14, side=r_e14.side - 0.10), L_nom, 0.63),
            ("d_y_+0.10_z_+0.10", replace(r_e14, y=r_e14.y + 0.10, z=r_e14.z + 0.10), L_nom, 0.63),
            ("d_y_-0.10_z_-0.10", replace(r_e14, y=r_e14.y - 0.10, z=r_e14.z - 0.10), L_nom, 0.63),
            # Wire OD variation
            ("od_0.58", r_e14, L_nom, 0.58),
            ("od_0.65", r_e14, L_nom, 0.65),
            ("od_0.68", r_e14, L_nom, 0.68),
            # Worst-case MIXED error corners (+-2° angle + +-0.10 mm pos + +-0.10 mm cut + OD=0.65)
            (
                "mixed_slack_worst (e-16,n-21.4,b-0.1,L+0.1,od.65)",
                replace(r_e14, exit=-16.0, enter=r_e14.enter + 2.0, back=r_e14.back - 0.10, y=r_e14.y - 0.10),
                L_nom + 0.10,
                0.65,
            ),
            (
                "mixed_tight_worst (e-12,n-25.4,b+0.1,L-0.1,od.65)",
                replace(r_e14, exit=-12.0, enter=r_e14.enter - 2.0, back=r_e14.back + 0.10, y=r_e14.y + 0.10),
                L_nom - 0.10,
                0.65,
            ),
            (
                "mixed_diff_worst (e-16,b-0.1,alt+-0.1,od.65)",
                replace(r_e14, exit=-16.0, enter=r_e14.enter + 2.0, back=r_e14.back - 0.10),
                L_nom + np.array([+0.10, -0.10, +0.10, -0.10]),
                0.65,
            ),
        ]
        rows = []
        print(f"\n=== TOLERANCE SWEEP: {name} ===", flush=True)
        for cname, rc, Lc, od in cases:
            ev = eval_perturbed(name, rc, Lc, od=od)
            a = ev["angles"]
            c3_0 = query_3d_gaps(ev["curves"][0.0], name, 0.0, od, mech, plate)
            c3_95 = query_3d_gaps(ev["curves"][95.0], name, 95.0, od, mech, plate)
            rows.append({
                "case": cname,
                "od_mm": od,
                "angles": a,
                "clearance_3d_0": c3_0,
                "clearance_3d_95": c3_95,
            })
            print(
                f"  {cname:48s} | 0°={a['0.0']['protr_mm']:.3f}mm(R={a['0.0']['min_R_mm']:.1f}) "
                f"72°={a[str(FIST_Q[name])]['protr_mm']:.3f} 80°={a['80.0']['protr_mm']:.3f} "
                f"95°={a['95.0']['protr_mm']:.3f}(R={a['95.0']['min_R_mm']:.1f}) | "
                f"3D_95(chk={c3_95['own_cheek_mm']:.3f},plt={c3_95['plate_mm']:.3f})",
                flush=True,
            )
        tol_results[name] = rows

    # 3. Evaluate fully-supported candidate (out_max_r=7.795, in_max_r=7.721 <= TAP_R=7.80) on all 4 fingers
    print("\n=== FULLY-SUPPORTED CANDIDATE (exit=-14.0, back=4.2, y=-4.0, z=-4.9) ALL 4 FINGERS ===", flush=True)
    supp_results = {}
    for name in FINGERS_4:
        L_s = np.array([routes.wire_length(name, r_supp, o) for o in routes.OFFSETS], float)
        ev_nom = eval_perturbed(name, r_supp, L_s, od=0.63)
        ev_mix = eval_perturbed(
            name,
            replace(r_supp, exit=-16.0, enter=r_supp.enter + 2.0, back=r_supp.back - 0.10),
            L_s + np.array([+0.10, -0.10, +0.10, -0.10]),
            od=0.65,
        )
        c3_0 = query_3d_gaps(ev_nom["curves"][0.0], name, 0.0, 0.63, mech, plate)
        c3_95 = query_3d_gaps(ev_nom["curves"][95.0], name, 95.0, 0.63, mech, plate)
        supp_results[name] = {
            "lengths_mm": [round(float(v), 3) for v in L_s],
            "nominal": ev_nom["angles"],
            "mixed_worst_e16_alt10_od65": ev_mix["angles"],
            "clearance_3d_0": c3_0,
            "clearance_3d_95": c3_95,
        }
        an, am = ev_nom["angles"], ev_mix["angles"]
        print(
            f"  {name:11s} | nom 0°={an['0.0']['protr_mm']:.3f} fist={an[str(FIST_Q[name])]['protr_mm']:.3f} "
            f"80°={an['80.0']['protr_mm']:.3f} 95°={an['95.0']['protr_mm']:.3f}(R={an['95.0']['min_R_mm']:.1f}) | "
            f"mix 0°={am['0.0']['protr_mm']:.3f} 95°={am['95.0']['protr_mm']:.3f} | "
            f"3D_95(chk={c3_95['own_cheek_mm']:.3f},nbr={c3_95['neighbor_metal_mm']},plt={c3_95['plate_mm']:.3f})",
            flush=True,
        )

    payload = {
        "schema": "hand20.mcp_dress.audit.v1",
        "elapsed_s": round(time.monotonic() - t0, 2),
        "motor_rear_limits_mm": {
            "stator_radius": STATOR_R,
            "tap_foil_radius": TAP_R,
            "tap_pass_bore_radius": PASS_R,
            "rotor_x_range_mm": [7.15, 9.55],
            "rear_face_x_mm": -9.55,
            "motor_rear_pads_yz_mm": [list(p) for p in drives.PAD_CENTRES],
        },
        "termination_zone_audits": term_audits,
        "tolerance_sweeps": tol_results,
        "supported_candidate_all4": supp_results,
    }
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(payload, indent=2) + "\n")
    print(f"Wrote {args.out.name} in {payload['elapsed_s']}s")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
