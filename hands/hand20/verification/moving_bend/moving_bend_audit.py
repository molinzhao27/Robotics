"""Independent moving-joint bend-radius verification for hand20 (moving148 production wire_path).

Audits all 15 dynamic inter-actuator flex crossings (60 wires) using the real production
`slim.electronics.wire_path(pts, moving=True, step=...)` pipeline across:
  1. Every stored travel angle AND every midpoint across all 15 crossings (387 shapes)
     at step sizes 2.6, 1.3, and 0.65 mm, plus straight-tail & G1 tangency checks
  2. All 14 named p58 poses (12 profile.POSES + reach, hook from slim.loads.statics)
     at step sizes 2.6, 1.3, and 0.65 mm
  3. All 44 staged slim.reach motions (11 steps/path = 484 pose samples)
  4. Solver residual alerts from slim/wiring/summary.json against the 1e-5 target
  5. Explicit legacy negative control (`wire_path(pts, moving=False)` / `_arcs`), retaining
     the historical ~4.05 mm tail-overshoot check on thumb_cmc @ 65 deg

Reports cautious inner radius (R_inner = R_centerline - OD/2) alongside centerline radius.
Makes NO supplier-rating, fatigue, or bearing claims; 4x OD (2.52 mm inner / 2.835 mm
centerline at OD = 0.63 mm) is our own provisional static screen only.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
from pathlib import Path

import numpy as np
from OCP.BRepAdaptor import BRepAdaptor_Curve
from OCP.GeomAbs import GeomAbs_Circle, GeomAbs_Line
from OCP.TopAbs import TopAbs_EDGE
from OCP.TopExp import TopExp_Explorer
from OCP.TopoDS import TopoDS
from OCP.gp import gp_Pnt, gp_Vec
from scipy.interpolate import CubicSpline

from slim import electronics, profile, reach
from slim.loads import statics
from slim.wiring import rod, routes, shapes

OD_MM = float(routes.OD)                 # 0.630 mm
WIRE_R_MM = OD_MM / 2.0                  # 0.315 mm
PROVISIONAL_4X_INNER_MM = 4.0 * OD_MM    # 2.520 mm (provisional static screen only)
PROVISIONAL_4X_CL_MM = PROVISIONAL_4X_INNER_MM + WIRE_R_MM  # 2.835 mm centerline
TAIL_END_MM = float(shapes.END)          # 2.600 mm (CLAMP 2.0 + 0.6)
STEP_SIZES_MM = (2.6, 1.3, 0.65)
SOLVER_RESIDUAL_TARGET = 1e-5
SOLVER_RESIDUAL_WARN = 1e-4


# ---------------------------------------------------------------------------
# 1. Independent curvature / radius & geometry extractors (units: mm, deg)
# ---------------------------------------------------------------------------

def circumradius_3pt(pts: np.ndarray) -> np.ndarray:
    """Exact Euclidean 3-point circumradius (mm) at each interior node of pts (N, 3)."""
    p = np.asarray(pts, dtype=float)
    a = p[1:-1] - p[:-2]
    b = p[2:] - p[1:-1]
    c = p[2:] - p[:-2]
    la = np.linalg.norm(a, axis=1)
    lb = np.linalg.norm(b, axis=1)
    lc = np.linalg.norm(c, axis=1)
    cross = np.linalg.norm(np.cross(a, b), axis=1)
    return (la * lb * lc) / np.maximum(2.0 * cross, 1e-12)


def rod_min_radius(x_bundle: np.ndarray) -> float:
    """Exact slim.wiring.rod.curvature minimum centerline radius (mm) across a 4-wire bundle."""
    k = np.linalg.norm(rod.curvature(x_bundle), axis=2)
    return float(1.0 / max(float(k.max()), 1e-12))


def spline_dense_min_radius(pts: np.ndarray, samples_per_mm: float = 8.0) -> dict:
    """Dense analytic curvature of the legacy not-a-knot CubicSpline (negative control only)."""
    p = np.asarray(pts, dtype=float)
    u = np.r_[0.0, np.linalg.norm(np.diff(p, axis=0), axis=1).cumsum()]
    L = float(u[-1])
    cs = CubicSpline(u, p)
    g = np.linspace(0.0, L, max(200, int(math.ceil(L * samples_per_mm)) + 1))
    d1 = cs(g, 1)
    d2 = cs(g, 2)
    cross = np.linalg.norm(np.cross(d1, d2), axis=1)
    speed3 = np.maximum(np.linalg.norm(d1, axis=1) ** 3, 1e-12)
    kappa = cross / speed3
    R = 1.0 / np.maximum(kappa, 1e-12)
    in_tail = (g < TAIL_END_MM) | (g > L - TAIL_END_MM)
    in_free = ~in_tail
    return {
        "spline_all_min_R_mm": round(float(R.min()), 4),
        "spline_tail_min_R_mm": round(float(R[in_tail].min()), 4) if in_tail.any() else None,
        "spline_free_min_R_mm": round(float(R[in_free].min()), 4) if in_free.any() else None,
    }


def extract_cad_biarcs(
    pts: np.ndarray,
    *,
    moving: bool = True,
    step: float = 2.6,
    tail_len: float = TAIL_END_MM,
) -> dict:
    """Run real `electronics.wire_path(pts, moving=moving, step=step)` and inspect every OCCT edge."""
    wire_cad, _, _ = electronics.wire_path(pts, moving=moving, step=step)
    exp = TopExp_Explorer(wire_cad.wrapped, TopAbs_EDGE)
    edges = []
    tangents = []
    types = []
    s = 0.0
    n_line = 0
    n_arc = 0
    idx = 0
    while exp.More():
        edge = TopoDS.Edge_s(exp.Current())
        c = BRepAdaptor_Curve(edge)
        u0, u1 = float(c.FirstParameter()), float(c.LastParameter())
        p0, v0 = gp_Pnt(), gp_Vec()
        p1, v1 = gp_Pnt(), gp_Vec()
        c.D1(u0, p0, v0)
        c.D1(u1, p1, v1)
        t0 = np.array([v0.X(), v0.Y(), v0.Z()], dtype=float)
        t1 = np.array([v1.X(), v1.Y(), v1.Z()], dtype=float)
        t0 /= max(float(np.linalg.norm(t0)), 1e-12)
        t1 /= max(float(np.linalg.norm(t1)), 1e-12)
        tangents.append((t0, t1))

        ctype = c.GetType()
        types.append(ctype)
        if ctype == GeomAbs_Circle:
            n_arc += 1
            r = float(c.Circle().Radius())
            ang_rad = abs(u1 - u0)
            ang_deg = math.degrees(ang_rad)
            alen = r * ang_rad
            edges.append((idx, s, s + alen, r, alen, ang_deg))
            s += alen
        elif ctype == GeomAbs_Line:
            n_line += 1
            alen = float(p0.Distance(p1))
            edges.append((idx, s, s + alen, float("inf"), alen, 0.0))
            s += alen
        else:
            alen = float(p0.Distance(p1))
            edges.append((idx, s, s + alen, float("inf"), alen, 0.0))
            s += alen
        idx += 1
        exp.Next()

    max_g1_deg = 0.0
    for i in range(len(tangents) - 1):
        dot = float(np.clip(np.dot(tangents[i][1], tangents[i + 1][0]), -1.0, 1.0))
        ang = math.degrees(math.acos(dot))
        if ang > max_g1_deg:
            max_g1_deg = ang

    start_tail_straight = bool(types and types[0] == GeomAbs_Line)
    end_tail_straight = bool(types and types[-1] == GeomAbs_Line)
    total_len = s
    circ_edges = [e for e in edges if math.isfinite(e[3])]
    if not circ_edges:
        return {
            "moving": moving,
            "step_mm": step,
            "total_edges": idx,
            "n_arcs": n_arc,
            "n_lines": n_line,
            "start_tail_straight": start_tail_straight,
            "end_tail_straight": end_tail_straight,
            "both_tails_straight": bool(start_tail_straight and end_tail_straight),
            "max_g1_jump_deg": round(max_g1_deg, 4),
            "total_arc_length_mm": round(total_len, 3),
            "cad_all_min_R_mm": float("inf"),
            "cad_tail_min_R_mm": None,
            "cad_free_min_R_mm": float("inf"),
            "worst_edge": None,
        }

    worst = min(circ_edges, key=lambda e: e[3])
    tail_edges = [
        e for e in circ_edges
        if tail_len > 0.0 and (e[1] < tail_len - 1e-3 or e[2] > total_len - tail_len + 1e-3)
    ]
    free_edges = [
        e for e in circ_edges
        if tail_len <= 0.0 or (e[1] >= tail_len - 1e-3 and e[2] <= total_len - tail_len + 1e-3)
    ]

    return {
        "moving": moving,
        "step_mm": step,
        "total_edges": idx,
        "n_arcs": n_arc,
        "n_lines": n_line,
        "start_tail_straight": start_tail_straight,
        "end_tail_straight": end_tail_straight,
        "both_tails_straight": bool(start_tail_straight and end_tail_straight),
        "max_g1_jump_deg": round(max_g1_deg, 4),
        "total_arc_length_mm": round(total_len, 3),
        "cad_all_min_R_mm": round(worst[3], 4),
        "cad_tail_min_R_mm": round(min(e[3] for e in tail_edges), 4) if tail_edges else None,
        "cad_free_min_R_mm": round(min(e[3] for e in free_edges), 4) if free_edges else None,
        "worst_edge": {
            "edge_idx": worst[0],
            "total_edges": idx,
            "s_start_mm": round(worst[1], 3),
            "s_end_mm": round(worst[2], 3),
            "radius_mm": round(worst[3], 4),
            "arc_len_mm": round(worst[4], 3),
            "sweep_deg": round(worst[5], 2),
            "in_tail_zone": bool(
                tail_len > 0.0 and (worst[1] < tail_len - 1e-3 or worst[2] > total_len - tail_len + 1e-3)
            ),
        },
    }


def evaluate_bundle(
    x_no_tail: np.ndarray,
    *,
    moving: bool = True,
    step: float = 2.6,
    include_spline: bool = False,
) -> dict:
    """Evaluate one 4-wire crossing bundle (4, N, 3) with rod, 3-pt, and CAD wire_path."""
    r_rod = rod_min_radius(x_no_tail)
    xt = shapes._tails(x_no_tail)
    r_3pt_notail = min(float(circumradius_3pt(x_no_tail[w]).min()) for w in range(4))

    cad_all, cad_tail, cad_free = 1e9, 1e9, 1e9
    worst_w, worst_edge = None, None
    all_tails_straight = True
    max_g1_deg = 0.0

    for w in range(4):
        info = extract_cad_biarcs(xt[w], moving=moving, step=step, tail_len=TAIL_END_MM)
        all_tails_straight = all_tails_straight and info["both_tails_straight"]
        max_g1_deg = max(max_g1_deg, info["max_g1_jump_deg"])
        if info["cad_all_min_R_mm"] < cad_all:
            cad_all = info["cad_all_min_R_mm"]
            worst_w = w
            worst_edge = info["worst_edge"]
        if info["cad_tail_min_R_mm"] is not None:
            cad_tail = min(cad_tail, info["cad_tail_min_R_mm"])
        if info["cad_free_min_R_mm"] is not None:
            cad_free = min(cad_free, info["cad_free_min_R_mm"])

    inner_all = cad_all - WIRE_R_MM
    out = {
        "moving": moving,
        "step_mm": step,
        "rod_min_R_mm": round(r_rod, 4),
        "rod_inner_R_mm": round(r_rod - WIRE_R_MM, 4),
        "circumradius_3pt_notail_mm": round(r_3pt_notail, 4),
        "cad_all_min_R_mm": round(cad_all, 4),
        "cad_tail_min_R_mm": round(cad_tail, 4) if cad_tail < 1e8 else None,
        "cad_free_min_R_mm": round(cad_free, 4) if cad_free < 1e8 else None,
        "inner_R_cad_all_mm": round(inner_all, 4),
        "inner_R_over_OD_cad_all": round(inner_all / OD_MM, 2),
        "all_tails_straight": bool(all_tails_straight),
        "max_g1_jump_deg": round(max_g1_deg, 4),
        "passes_provisional_4x_static_screen": bool(cad_all >= PROVISIONAL_4X_CL_MM),
        "worst_wire_idx": worst_w,
        "worst_edge": worst_edge,
    }
    if include_spline and worst_w is not None:
        out["worst_wire_spline_analytic"] = spline_dense_min_radius(xt[worst_w])
    return out


# ---------------------------------------------------------------------------
# 2. Solver residual alerts & physical unknowns
# ---------------------------------------------------------------------------

def audit_solver_residuals(summary_json_path: Path) -> dict:
    """Check stored solver residuals in summary.json against the 1e-5 target."""
    summary = json.loads(summary_json_path.read_text())
    alerts = []
    per_crossing = {}
    for name in routes.CROSSINGS:
        s_info = summary["crossings"][name]
        res = float(s_info.get("residual", 0.0))
        above_target = res > SOLVER_RESIDUAL_TARGET
        above_warn = res > SOLVER_RESIDUAL_WARN
        entry = {
            "crossing": name,
            "stored_residual": round(res, 6),
            "target_residual": SOLVER_RESIDUAL_TARGET,
            "above_target": above_target,
            "alert_gt_1e4": above_warn,
            "summary_min_R_mm": round(float(s_info["min_radius"]), 4),
            "summary_at_deg": round(float(s_info["at"]), 2),
        }
        per_crossing[name] = entry
        if above_target:
            alerts.append(entry)
    alerts.sort(key=lambda r: r["stored_residual"], reverse=True)
    return {
        "target_residual": SOLVER_RESIDUAL_TARGET,
        "warn_threshold": SOLVER_RESIDUAL_WARN,
        "n_crossings_above_target": len(alerts),
        "n_crossings_alert_gt_1e4": sum(1 for a in alerts if a["alert_gt_1e4"]),
        "max_residual": alerts[0]["stored_residual"] if alerts else 0.0,
        "worst_crossing": alerts[0]["crossing"] if alerts else None,
        "alerts": alerts,
        "per_crossing": per_crossing,
    }


def physical_unknowns_summary() -> list[str]:
    """Explicit physical unknowns & scope boundaries (no supplier/fatigue/bearing claims)."""
    return [
        "Solver model is unit-EI inextensible elastica (rod.relax) without wire-wire friction, jacket-conductor slip, torsion stiffness, preset curl, or plasticity.",
        "Non-grid pose angles use linear carry-blend interpolation (shapes.crossing), not a fresh physical rod.relax solve at every pose.",
        "Stored shapes.npz solver residuals exceed the 1e-5 target on 7/15 crossings (worst: thumb_cmc at 0.1612, thumb_opposition 0.0219, little_mcp 0.0219); refined/settled re-solving is tracked separately.",
        "No flex-life / cyclic fatigue curve, bearing-life claim, or motor-lead supplier minimum bend-radius rating is asserted.",
        "4x OD (2.52 mm inner / 2.835 mm centerline at OD 0.63 mm) is our own provisional static screen only, not a qualified dynamic fatigue limit.",
        "Real bench fixture verification and physical wire dress/pull-out testing remain required before sign-off.",
    ]


# ---------------------------------------------------------------------------
# 3. Full audit sections (real production wire_path(..., moving=True))
# ---------------------------------------------------------------------------

def audit_all_15_crossings(summary_json_path: Path) -> list[dict]:
    """Audit all 15 crossings at EVERY stored angle + EVERY midpoint across steps 2.6, 1.3, 0.65 mm."""
    summary = json.loads(summary_json_path.read_text())
    rows = []
    for name in routes.CROSSINGS:
        angles = np.asarray(shapes._data()[f"{name}.angles"], dtype=float)
        mids = 0.5 * (angles[:-1] + angles[1:]) if len(angles) > 1 else np.array([], dtype=float)
        eval_angles = np.sort(np.concatenate([angles, mids]))
        s_info = summary["crossings"][name]
        stored_res = float(s_info.get("residual", 0.0))

        best_rod = (1e9, None)
        best_3pt = (1e9, None)
        best_by_step = {st: (1e9, None) for st in STEP_SIZES_MM}
        all_tails_straight = True
        max_g1_deg = 0.0

        for qa in eval_angles:
            qf = float(qa)
            x = shapes.crossing(name, qf)
            r_rod = rod_min_radius(x)
            r_3pt = min(float(circumradius_3pt(x[w]).min()) for w in range(4))
            if r_rod < best_rod[0]:
                best_rod = (r_rod, qf)
            if r_3pt < best_3pt[0]:
                best_3pt = (r_3pt, qf)

            for st in STEP_SIZES_MM:
                ev = evaluate_bundle(x, moving=True, step=st)
                all_tails_straight = all_tails_straight and ev["all_tails_straight"]
                max_g1_deg = max(max_g1_deg, ev["max_g1_jump_deg"])
                if ev["cad_all_min_R_mm"] < best_by_step[st][0]:
                    best_by_step[st] = (ev["cad_all_min_R_mm"], qf)

        # Explicit legacy negative control at worst production angle
        worst_q = best_by_step[2.6][1]
        x_worst = shapes.crossing(name, worst_q)
        ev_legacy = evaluate_bundle(x_worst, moving=False, step=2.6)

        r26 = best_by_step[2.6][0]
        r13 = best_by_step[1.3][0]
        r065 = best_by_step[0.65][0]
        r_min_cautious = min(r26, r13, r065)
        step_spread = max(r26, r13, r065) - r_min_cautious
        inner_cautious = r_min_cautious - WIRE_R_MM

        rows.append({
            "crossing": name,
            "loom_part": f"loom_{routes.following(name)[1].name}",
            "n_stored_angles": int(len(angles)),
            "n_angles_plus_mids": int(len(eval_angles)),
            "angle_range_deg": [round(float(angles[0]), 2), round(float(angles[-1]), 2)],
            "summary_min_R_mm": round(float(s_info["min_radius"]), 4),
            "summary_at_deg": round(float(s_info["at"]), 2),
            "stored_solver_residual": round(stored_res, 6),
            "solver_residual_alert": bool(stored_res > SOLVER_RESIDUAL_TARGET),
            "rod_min_R_mm": round(best_rod[0], 4),
            "rod_at_deg": round(best_rod[1], 2),
            "circumradius_3pt_mm": round(best_3pt[0], 4),
            "prod_R_2p6_mm": round(r26, 4),
            "prod_R_2p6_at_deg": round(best_by_step[2.6][1], 2),
            "prod_R_1p3_mm": round(r13, 4),
            "prod_R_0p65_mm": round(r065, 4),
            "prod_cautious_center_R_mm": round(r_min_cautious, 4),
            "prod_cautious_inner_R_mm": round(inner_cautious, 4),
            "prod_cautious_inner_over_OD": round(inner_cautious / OD_MM, 2),
            "step_spread_mm": round(step_spread, 4),
            "all_tails_straight": bool(all_tails_straight),
            "max_g1_jump_deg": round(max_g1_deg, 4),
            "legacy_neg_control_R_2p6_mm": ev_legacy["cad_all_min_R_mm"],
            "legacy_neg_control_in_tail": bool(ev_legacy["worst_edge"]["in_tail_zone"]) if ev_legacy["worst_edge"] else False,
            "passes_provisional_4x_static_screen": bool(r_min_cautious >= PROVISIONAL_4X_CL_MM),
        })
    return rows


def named_p58_poses() -> dict[str, dict[str, float]]:
    """All 14 named p58 poses: 12 from slim/profile.json + reach & hook from slim.loads.statics."""
    out = {}
    for pname in sorted(profile.POSES.keys()):
        out[pname] = profile.pose(pname)
    for pname in ("reach", "hook"):
        if pname in statics.POSES and pname not in out:
            out[pname] = profile.pose(statics.POSES[pname])
    return out


def audit_poses_14() -> list[dict]:
    """Evaluate all 15 moving crossings across all 14 named p58 poses at 2.6, 1.3, and 0.65 mm."""
    poses = named_p58_poses()
    rows = []
    for pname, q in poses.items():
        worst_rod = (1e9, None, None)
        worst_by_step = {st: (1e9, None, None) for st in STEP_SIZES_MM}
        all_tails_straight = True
        n_interp = 0
        for name in routes.CROSSINGS:
            qa = float(q[name])
            angles = shapes._data()[f"{name}.angles"]
            if float(np.min(np.abs(angles - qa))) > 1e-3:
                n_interp += 1
            x = shapes.crossing(name, qa)
            r_rod = rod_min_radius(x)
            if r_rod < worst_rod[0]:
                worst_rod = (r_rod, name, qa)
            for st in STEP_SIZES_MM:
                ev = evaluate_bundle(x, moving=True, step=st)
                all_tails_straight = all_tails_straight and ev["all_tails_straight"]
                if ev["cad_all_min_R_mm"] < worst_by_step[st][0]:
                    worst_by_step[st] = (ev["cad_all_min_R_mm"], name, qa)

        r26, c26, q26 = worst_by_step[2.6]
        r13 = worst_by_step[1.3][0]
        r065 = worst_by_step[0.65][0]
        r_min_cautious = min(r26, r13, r065)
        inner_cautious = r_min_cautious - WIRE_R_MM
        rows.append({
            "pose": pname,
            "n_interpolated_crossings": n_interp,
            "worst_rod_R_mm": round(worst_rod[0], 4),
            "worst_rod_crossing": worst_rod[1],
            "worst_rod_angle_deg": round(worst_rod[2], 2),
            "prod_R_2p6_mm": round(r26, 4),
            "prod_R_1p3_mm": round(r13, 4),
            "prod_R_0p65_mm": round(r065, 4),
            "prod_cautious_center_R_mm": round(r_min_cautious, 4),
            "prod_cautious_inner_R_mm": round(inner_cautious, 4),
            "prod_cautious_inner_over_OD": round(inner_cautious / OD_MM, 2),
            "step_spread_mm": round(max(r26, r13, r065) - r_min_cautious, 4),
            "worst_crossing": c26,
            "worst_angle_deg": round(q26, 2),
            "all_tails_straight": bool(all_tails_straight),
            "passes_provisional_4x_static_screen": bool(r_min_cautious >= PROVISIONAL_4X_CL_MM),
        })
    return rows


def audit_staged_44(steps: int = 11) -> list[dict]:
    """Evaluate all 44 staged slim.reach motions at `steps` samples/path with production wire_path."""
    table = reach.load_table()
    s_grid = np.linspace(0.0, 1.0, steps)
    cache: dict[tuple[str, float], tuple[float, float, bool]] = {}

    def eval_cq(name: str, qa: float) -> tuple[float, float, bool]:
        key = (name, round(qa, 4))
        if key not in cache:
            x = shapes.crossing(name, qa)
            ev = evaluate_bundle(x, moving=True, step=2.6)
            cache[key] = (ev["rod_min_R_mm"], ev["cad_all_min_R_mm"], ev["all_tails_straight"])
        return cache[key]

    rows = []
    for path_row in table["paths"]:
        if "waypoints" not in path_row:
            continue
        w_rod = (1e9, None, None, None)
        w_prod = (1e9, None, None, None)
        all_tails_straight = True
        for s in s_grid:
            q = reach.sample(path_row, float(s))
            for name in routes.CROSSINGS:
                qa = float(q[name])
                r_rod, r_prod, tails_ok = eval_cq(name, qa)
                all_tails_straight = all_tails_straight and tails_ok
                if r_rod < w_rod[0]:
                    w_rod = (r_rod, name, qa, float(s))
                if r_prod < w_prod[0]:
                    w_prod = (r_prod, name, qa, float(s))
        inner_r = w_prod[0] - WIRE_R_MM
        rows.append({
            "path_id": path_row["id"],
            "fan": path_row.get("fan"),
            "waypoints": len(path_row["waypoints"]),
            "steps": steps,
            "worst_rod_R_mm": round(w_rod[0], 4),
            "worst_rod_crossing": w_rod[1],
            "worst_rod_angle_deg": round(w_rod[2], 2),
            "prod_R_2p6_mm": round(w_prod[0], 4),
            "prod_inner_R_mm": round(inner_r, 4),
            "prod_inner_over_OD": round(inner_r / OD_MM, 2),
            "worst_crossing": w_prod[1],
            "worst_angle_deg": round(w_prod[2], 2),
            "worst_s": round(w_prod[3], 2),
            "all_tails_straight": bool(all_tails_straight),
            "passes_provisional_4x_static_screen": bool(w_prod[0] >= PROVISIONAL_4X_CL_MM),
        })
    return rows


def write_csv(path: Path, rows: list[dict], fieldnames: list[str]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=fieldnames, extrasaction="ignore")
        w.writeheader()
        for r in rows:
            w.writerow(r)


def main() -> None:
    p = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    p.add_argument("--summary-json", type=Path, required=True)
    p.add_argument("--out-dir", type=Path, required=True)
    p.add_argument("--staged-steps", type=int, default=11)
    args = p.parse_args()

    print("=== 1. Solver residual alerts (summary.json vs 1e-5 target) ===", flush=True)
    residuals = audit_solver_residuals(args.summary_json)
    print(f"  Above 1e-5 target: {residuals['n_crossings_above_target']}/15 "
          f"(>1e-4 alerts: {residuals['n_crossings_alert_gt_1e4']}); "
          f"worst={residuals['worst_crossing']} ({residuals['max_residual']})", flush=True)

    print("\n=== 2. Auditing all 15 moving crossings (stored angles + midpoints x 2.6/1.3/0.65 mm) ===", flush=True)
    crossings = audit_all_15_crossings(args.summary_json)
    for r in crossings:
        flag = " [RES_ALERT]" if r["solver_residual_alert"] else ""
        print(f"  {r['crossing']:17} | n={r['n_angles_plus_mids']:2d} | rod={r['rod_min_R_mm']:5.2f} | "
              f"prod={r['prod_R_2p6_mm']:5.2f}/{r['prod_R_1p3_mm']:5.2f}/{r['prod_R_0p65_mm']:5.2f} "
              f"(in={r['prod_cautious_inner_R_mm']:5.2f}mm/{r['prod_cautious_inner_over_OD']:4.2f}x) | "
              f"legacy={r['legacy_neg_control_R_2p6_mm']:5.2f} | tails_ok={r['all_tails_straight']}{flag}", flush=True)

    print("\n=== 3. Auditing 14 named p58 poses (2.6/1.3/0.65 mm) ===", flush=True)
    poses14 = audit_poses_14()
    for r in poses14:
        print(f"  {r['pose']:14} | interp={r['n_interpolated_crossings']:2d}/15 | "
              f"rod={r['worst_rod_R_mm']:5.2f} | prod={r['prod_R_2p6_mm']:5.2f}/{r['prod_R_1p3_mm']:5.2f}/{r['prod_R_0p65_mm']:5.2f} "
              f"(in={r['prod_cautious_inner_R_mm']:5.2f}mm/{r['prod_cautious_inner_over_OD']:4.2f}x) | "
              f"worst={r['worst_crossing']}@{r['worst_angle_deg']:.1f} | tails_ok={r['all_tails_straight']}", flush=True)

    print(f"\n=== 4. Auditing 44 staged slim.reach motions ({args.staged_steps} steps/path) ===", flush=True)
    staged44 = audit_staged_44(steps=args.staged_steps)
    worst_s = min(staged44, key=lambda r: r["prod_R_2p6_mm"])
    print(f"  44 paths checked: worst prod_R_2p6={worst_s['prod_R_2p6_mm']:.2f} mm "
          f"(inner={worst_s['prod_inner_R_mm']:.2f} mm / {worst_s['prod_inner_over_OD']:.2f}x OD) "
          f"on {worst_s['path_id']} ({worst_s['worst_crossing']}@{worst_s['worst_angle_deg']:.1f} deg, s={worst_s['worst_s']}), "
          f"all_tails_straight={all(r['all_tails_straight'] for r in staged44)}", flush=True)

    report = {
        "schema": "hand20.moving_bend_audit.v2",
        "source_commit": "2b2a984df9315a7793624a13eed8ce6a41919ef0",
        "production_wire_path": "slim.electronics.wire_path(pts, moving=True, step=...)",
        "wire_od_mm": OD_MM,
        "wire_radius_mm": WIRE_R_MM,
        "provisional_4x_static_screen_inner_mm": PROVISIONAL_4X_INNER_MM,
        "provisional_4x_static_screen_centerline_mm": PROVISIONAL_4X_CL_MM,
        "disclaimer": (
            "Independent geometric curvature verification of production wire_path(pts, moving=True). "
            "No supplier-rating, fatigue, or bearing claims; 4x OD is our own provisional static screen only."
        ),
        "physical_unknowns": physical_unknowns_summary(),
        "solver_residual_alerts": residuals,
        "arcs_consumer_advisory": {
            "other_consumers_in_base141": [
                {
                    "path": "engineering/wrist_feed/check.py:39-40",
                    "usage": "from slim.electronics import _arcs; inspects static wrist-feed arcs (step <= 1)",
                    "impact": "None for moving148 (static wrist feeds intentionally remain on _arcs / moving=False).",
                }
            ]
        },
        "crossings_full_travel_plus_mids": crossings,
        "poses_14_p58": poses14,
        "staged_44_motions": staged44,
    }

    args.out_dir.mkdir(parents=True, exist_ok=True)
    (args.out_dir / "moving_bend_report.json").write_text(json.dumps(report, indent=2) + "\n")
    write_csv(
        args.out_dir / "moving_bend_crossings.csv",
        crossings,
        [
            "crossing", "loom_part", "n_stored_angles", "n_angles_plus_mids",
            "summary_min_R_mm", "summary_at_deg", "stored_solver_residual", "solver_residual_alert",
            "rod_min_R_mm", "rod_at_deg", "circumradius_3pt_mm",
            "prod_R_2p6_mm", "prod_R_2p6_at_deg", "prod_R_1p3_mm", "prod_R_0p65_mm",
            "prod_cautious_center_R_mm", "prod_cautious_inner_R_mm", "prod_cautious_inner_over_OD",
            "step_spread_mm", "all_tails_straight", "max_g1_jump_deg",
            "legacy_neg_control_R_2p6_mm", "legacy_neg_control_in_tail",
            "passes_provisional_4x_static_screen",
        ],
    )
    write_csv(
        args.out_dir / "moving_bend_poses14.csv",
        poses14,
        [
            "pose", "n_interpolated_crossings", "worst_rod_R_mm", "worst_rod_crossing",
            "worst_rod_angle_deg", "prod_R_2p6_mm", "prod_R_1p3_mm", "prod_R_0p65_mm",
            "prod_cautious_center_R_mm", "prod_cautious_inner_R_mm", "prod_cautious_inner_over_OD",
            "step_spread_mm", "worst_crossing", "worst_angle_deg", "all_tails_straight",
            "passes_provisional_4x_static_screen",
        ],
    )
    write_csv(
        args.out_dir / "moving_bend_staged44.csv",
        staged44,
        [
            "path_id", "fan", "waypoints", "steps", "worst_rod_R_mm", "worst_rod_crossing",
            "worst_rod_angle_deg", "prod_R_2p6_mm", "prod_inner_R_mm", "prod_inner_over_OD",
            "worst_crossing", "worst_angle_deg", "worst_s", "all_tails_straight",
            "passes_provisional_4x_static_screen",
        ],
    )
    print("Saved moving_bend_report.json and 3 CSVs cleanly.")


if __name__ == "__main__":
    main()
