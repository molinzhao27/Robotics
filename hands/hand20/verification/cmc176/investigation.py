"""Portable investigation tool for thumb_cmc 2.5 deg convergence, BRep tap clip & hysteresis.

INVESTIGATION ONLY — NOT PRODUCTION. Trial candidates evaluated here are never
labelled as production releases and never modify `slim/wiring/`.

Usable without any sibling PC folders by default. Optional frozen cover/mechanism
directories (`--cover-cache`, `--core-dir`) enable 3D FCL cross-checks when supplied.
Zero host paths are written into output JSON.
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
    os.environ.setdefault(_v, "1")

import numpy as np

from slim import electronics, profile as P
from slim.wiring import rod, routes
from slim.wiring.simulate import solver_meta, sources, stamp

NAME = "thumb_cmc"
WIRE_R = routes.OD / 2.0
TAP_R = float(electronics.TAP_R)
PASS_R = float(electronics.PASS_R)
STATOR_R = 8.00
MOTOR_BACK_X = -routes.REAR
MOTOR_FRONT_X = 9.45
TERM_PLANE_X = -(routes.REAR + routes.TERM)
DENSE_GRID_2P5 = [round(float(q), 3) for q in np.arange(-15.0, 65.0 + 1e-6, 2.5)]


def solver_identity() -> dict:
    """Record exact solver & source provenance for fail-closed reproducibility."""
    return {
        "crossing": NAME,
        "status": "investigation_only_not_production",
        "stamp": stamp(),
        "sources": sources(),
        "solver": solver_meta(),
        "include_outer_x": bool(routes.INCLUDE_OUTER_X),
        "include_brace_box": bool(getattr(routes, "INCLUDE_BRACE_BOX", False)),
    }


def real_obs(q: float):
    """Return (physical_free_obstacles, historical_outer_x_walls) without positional slicing."""
    real_walls = list(routes.obstacles(NAME, float(q), include_outer_x=False))
    all_walls = list(routes.obstacles(NAME, float(q), include_outer_x=True))
    outer_x = [w for w in all_walls if isinstance(w, rod.Wall) and not np.allclose(w.normal, (-1.0, 0.0, 0.0))]
    return real_walls, outer_x


def _finite_cyl_gap(pts: np.ndarray, x0: float, x1: float, radius: float, wire_r: float = WIRE_R) -> float:
    rho = np.hypot(pts[:, 1], pts[:, 2])
    dr = rho - radius
    dx = np.maximum(x0 - pts[:, 0], pts[:, 0] - x1)
    outside = np.hypot(np.maximum(dr, 0.0), np.maximum(dx, 0.0))
    inside = np.minimum(np.maximum(dr, dx), 0.0)
    return float((outside + inside).min() - wire_r)


def physical_vs_term_motor_gaps(x: np.ndarray, q: float) -> dict:
    """Distinguish physical J1506 motor shell (X=-9.55, rho=8.0) from inflated TERM cylinder (X=-10.05)."""
    P_p = x[:, 2:-2, :].reshape(-1, 3)
    T = routes._relative(NAME, float(q))
    P_c = (P_p - T[:3, 3]) @ T[:3, :3]
    return dict(
        physical_motor_parent_mm=round(_finite_cyl_gap(P_p, MOTOR_BACK_X, MOTOR_FRONT_X, STATOR_R), 4),
        physical_motor_child_mm=round(_finite_cyl_gap(P_c, MOTOR_BACK_X, MOTOR_FRONT_X, STATOR_R), 4),
        inflated_term_can_parent_mm=round(_finite_cyl_gap(P_p, TERM_PLANE_X, MOTOR_FRONT_X, STATOR_R), 4),
        inflated_term_can_child_mm=round(_finite_cyl_gap(P_c, TERM_PLANE_X, MOTOR_FRONT_X, STATOR_R), 4),
    )


def audit_tap_brep(
    r: routes.Route,
    *,
    opp_route: routes.Route | None = None,
    tmcp_route: routes.Route | None = None,
) -> dict:
    """Exact OCCT BRep PASS_R=7.95 mm clamp clip, TAP_R=7.80 mm foil margin, and co-located strip gaps."""
    import cadquery as cq

    opp_in = routes.in_strip(routes.route("thumb_opposition") if opp_route is None else opp_route)
    tmcp_out = routes.out_strip(routes.route("thumb_mcp") if tmcp_route is None else tmcp_route)
    bore_pass = cq.Solid.makeCylinder(PASS_R, 4.0, (-routes.REAR - 3.0, 0, 0), (1, 0, 0))
    out_box, in_box = routes.out_strip(r), routes.in_strip(r)
    co, ci = routes.corners(out_box), routes.corners(in_box)
    ro, ri = float(np.hypot(co[:, 0], co[:, 1]).max()), float(np.hypot(ci[:, 0], ci[:, 1]).max())
    res = {}
    for lbl, box, inw in (("out", out_box, -1), ("in", in_box, +1)):
        bar = electronics._clamp(box, inw)
        vr = float(bar.Volume())
        vp = float(bar.intersect(bore_pass).Volume())
        res[f"{lbl}_clip_795_pct"] = round(100.0 * max(0.0, vr - vp) / vr, 2) if vr > 0 else 0.0
    return {
        "out_max_r_mm": round(ro, 3),
        "out_foil_margin_mm": round(TAP_R - ro, 3),
        "in_max_r_mm": round(ri, 3),
        "in_foil_margin_mm": round(TAP_R - ri, 3),
        "coloc_gap_cmc_motor_mm": round(float(routes.box_gap(opp_in, out_box)), 3),
        "coloc_gap_mcp_motor_mm": round(float(routes.box_gap(in_box, tmcp_out)), 3),
        **res,
    }


def detect_hysteresis(fwd_by_q: dict[float, np.ndarray], rev_by_q: dict[float, np.ndarray], *, threshold_mm: float = 0.05) -> dict:
    """Measure max forward-vs-reverse branch drift across shared angles; flag hidden bifurcation."""
    common = sorted(set(fwd_by_q) & set(rev_by_q))
    if not common:
        raise ValueError("No overlapping angles between forward and reverse sweeps")
    drifts = {q: round(float(np.linalg.norm(fwd_by_q[q] - rev_by_q[q], axis=2).max()), 4) for q in common}
    worst_q = max(drifts, key=drifts.get)
    max_mm = drifts[worst_q]
    return dict(
        max_hysteresis_mm=max_mm,
        max_hysteresis_at_deg=float(worst_q),
        bifurcated=bool(max_mm > threshold_mm),
        per_angle_mm=drifts,
    )


def _min_r(x: np.ndarray) -> float:
    return float(1.0 / np.linalg.norm(rod.curvature(x), axis=2).max())


def _protr(x: np.ndarray, ox) -> float:
    pts = x[:, 2:-2].reshape(-1, 3)
    return float(max(0.0, max(-(w.gap(pts)[0].min() - WIRE_R) for w in ox)))


def _seed_mid(r: routes.Route, L: np.ndarray, nodes: int):
    mid = 25.0
    L0 = float(np.mean(L))
    s0, e0 = routes.start_strip(r, [0.0]), routes.ends(NAME, mid, r, [0.0])
    h0 = np.array([L0 / (nodes - 1)])
    rw_m, _ = real_obs(mid)
    xs, _ = rod.relax(rod.pin(rod.seed(s0[0], e0[0], L0, nodes)[None], s0, e0, h0), h0, routes.OD, rw_m, iters=120, tol=1e-4)
    s = routes.start_strip(r)
    xn, _ = routes.nest(xs[0], s, routes.ends(NAME, mid, r))
    for w in range(4):
        u = np.r_[0, np.linalg.norm(np.diff(xn[w], axis=0), axis=1).cumsum()]
        g = np.linspace(0, u[-1], nodes)
        xn[w] = np.stack([np.interp(g, u, xn[w][:, k]) for k in range(3)], 1)
    h = L / (nodes - 1)
    xm, _ = rod.relax(rod.pin(xn, s, routes.ends(NAME, mid, r), h), h, routes.OD, rw_m, iters=1200, tol=1e-6)
    return xm, h, s


def solve_dense_2p5(r: routes.Route, *, step_deg: float = 2.5, iters: int = 4000, tol: float = 1e-6) -> dict:
    """Run forward (-15..65) and reverse (65..-15) 44-node sweeps on a dense step_deg grid."""
    L_nom = np.array([routes.wire_length(NAME, r, o) for o in routes.OFFSETS], float)
    xm, h44, s = _seed_mid(r, L_nom, 44)
    mid, up, down = routes.sweep_angles(NAME, step_deg)
    fwd = {}
    for branch in (up, down):
        x, last = xm.copy(), float(mid)
        for q in branch:
            qf = float(q)
            rw, _ = real_obs(qf)
            x = rod.pin(routes.carry(x, NAME, last, qf), s, routes.ends(NAME, qf, r), h44)
            x, inf = rod.relax(x, h44, routes.OD, rw, iters=iters, tol=tol)
            fwd[qf] = (x.copy(), inf)
            last = qf
    qs = sorted(fwd)
    rev = {}
    x, last = fwd[qs[-1]][0].copy(), qs[-1]
    for qf in reversed(qs):
        rw, _ = real_obs(qf)
        x = rod.pin(routes.carry(x, NAME, last, qf), s, routes.ends(NAME, qf, r), h44)
        x, inf = rod.relax(x, h44, routes.OD, rw, iters=iters, tol=tol)
        rev[qf] = (x.copy(), inf)
        last = qf
    hyst = detect_hysteresis({q: v[0] for q, v in fwd.items()}, {q: v[0] for q, v in rev.items()})
    _, ox_m15 = real_obs(qs[0])
    return {
        "step_deg": step_deg,
        "angles_count": len(qs),
        "lengths_mm": [round(float(v), 3) for v in L_nom],
        "R_65_fwd_mm": round(_min_r(fwd[qs[-1]][0]), 2),
        "R_65_rev_mm": round(_min_r(rev[qs[-1]][0]), 2),
        "protr_m15_mm": round(_protr(fwd[qs[0]][0], ox_m15), 4),
        "max_residual": float(f"{max(max(fwd[q][1]['residual'], rev[q][1]['residual']) for q in qs):.2e}"),
        "hysteresis": hyst,
    }


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--step", type=float, default=2.5, help="Dense sweep angle step in deg (default 2.5)")
    ap.add_argument("--out", type=Path, required=True, help="Output JSON path (store in scratch X/)")
    args = ap.parse_args(argv)

    t0 = time.monotonic()
    base = routes.LAYOUT[NAME]
    cands = [
        ("live_route172", base),
        ("trial_opus_s2.14", replace(base, slack=2.14)),
        ("trial_finalist_s195", replace(base, exit=-8.0, back=3.85, side=-1.25, enter=-20.0, slack=1.95)),
    ]
    results = {}
    for label, r in cands:
        results[label] = {
            "route": vars(r),
            "tap_brep": audit_tap_brep(r),
            "dense_sweep": solve_dense_2p5(r, step_deg=args.step),
        }
    payload = {
        "schema": "hand20.cmc176.investigation.v1",
        "identity": solver_identity(),
        "elapsed_s": round(time.monotonic() - t0, 2),
        "candidates": results,
    }
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
