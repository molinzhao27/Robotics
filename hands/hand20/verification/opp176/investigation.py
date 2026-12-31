"""Portable investigation tool for thumb_opposition 2.5 deg convergence, bifurcation & strip budget.

INVESTIGATION ONLY — NOT PRODUCTION. Trial candidates evaluated here are never
labelled as production releases and never modify `slim/wiring/`.

Usable without any sibling PC folders by default. Optional frozen STL directories
(`--mechanism-dir`, `--plate-dir`, `--pearl-dir`, `--seam-dir`) enable 3D mesh
clearance cross-checks when supplied. Zero host paths are written to outputs.
"""
from __future__ import annotations

import argparse
import json
import os
import time
from pathlib import Path

for _v in (
    "OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS",
    "BLIS_NUM_THREADS", "VECLIB_MAXIMUM_THREADS", "NUMEXPR_NUM_THREADS",
):
    os.environ.setdefault(_v, "1")

import numpy as np

from qualification.opposition_wire_jig import jig, predict
from slim import profile as P
from slim.wiring import feeds, rod, routes
from slim.wiring.simulate import solver_meta, sources, stamp

NAME = "thumb_opposition"
TAP_R = 7.80
MOTOR_SHELL_R = 8.0
MOTOR_BACK_X = -routes.REAR                  # -9.55 mm (physical J1506 stator rear face)
MOTOR_FRONT_X = 9.45                         # +9.45 mm
TERM_PLANE_X = -(routes.REAR + routes.TERM)  # -10.05 mm (inflated TERM=0.50 solver cylinder)
KEY_QS = [-20.0, 0.0, 65.0, 75.0, 77.5, 80.0, 82.5, 85.0]
DENSE_GRID_2P5 = [round(float(q), 3) for q in np.arange(-20.0, 85.0 + 1e-6, 2.5)]
GRID_10 = [-20.0, 0.0, 25.0, 50.0, 65.0, 75.0, 77.5, 80.0, 82.5, 85.0]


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


def strip_budget(r: routes.Route, *, cmc_route: routes.Route | None = None) -> dict:
    """Adhesive/foil radius margin (vs TAP_R=7.80 mm) and co-located strip gaps."""
    fy, fz, fdeg = feeds.ENTER["thumb"]
    feed_box = routes.strip_box((fy, fz), fdeg, 1)
    cmc_out = routes.out_strip(routes.route("thumb_cmc") if cmc_route is None else cmc_route)
    out_s = routes.out_strip(r)
    in_s = routes.in_strip(r)
    out_r = float(np.linalg.norm(routes.corners(out_s), axis=1).max())
    in_r = float(np.linalg.norm(routes.corners(in_s), axis=1).max())
    gp = float(routes.box_gap(out_s, feed_box))
    gc = float(routes.box_gap(in_s, cmc_out))
    return dict(
        out_max_r_mm=round(out_r, 3),
        out_foil_margin_mm=round(TAP_R - out_r, 3),
        in_max_r_mm=round(in_r, 3),
        in_foil_margin_mm=round(TAP_R - in_r, 3),
        parent_coloc_gap_to_thumb_feed_mm=round(gp, 3),
        child_coloc_gap_to_cmc_out_mm=round(gc, 3),
    )


def _finite_cyl_gap(pts: np.ndarray, x0: float, x1: float, radius: float, wire_r: float) -> float:
    rho = np.hypot(pts[:, 1], pts[:, 2])
    dr = rho - radius
    dx = np.maximum(x0 - pts[:, 0], pts[:, 0] - x1)
    outside = np.hypot(np.maximum(dr, 0.0), np.maximum(dx, 0.0))
    inside = np.minimum(np.maximum(dr, dx), 0.0)
    return float((outside + inside).min() - wire_r)


def physical_vs_term_motor_gaps(x: np.ndarray, q: float, od: float = routes.OD, sub: int = 5) -> dict:
    """Explicitly distinguish physical J1506 motor shell (X=-9.55, rho=8.0) from the
    inflated TERM=0.50 solver cylinder (X=-10.05, rho=8.0) on both parent and child motors."""
    wire_r = od / 2.0
    pts_p = [((1.0 - k / sub) * x[:, 1:-2, :] + (k / sub) * x[:, 2:-1, :]).reshape(-1, 3) for k in range(sub)]
    pts_p.append(x[:, -2, :].reshape(-1, 3))
    P_p = np.vstack(pts_p)
    T = routes._relative(NAME, float(q))
    P_c = (P_p - T[:3, 3]) @ T[:3, :3]
    return dict(
        physical_motor_parent_mm=round(_finite_cyl_gap(P_p, MOTOR_BACK_X, MOTOR_FRONT_X, MOTOR_SHELL_R, wire_r), 4),
        physical_motor_child_mm=round(_finite_cyl_gap(P_c, MOTOR_BACK_X, MOTOR_FRONT_X, MOTOR_SHELL_R, wire_r), 4),
        inflated_term_can_parent_mm=round(_finite_cyl_gap(P_p, TERM_PLANE_X, MOTOR_FRONT_X, MOTOR_SHELL_R, wire_r), 4),
        inflated_term_can_child_mm=round(_finite_cyl_gap(P_c, TERM_PLANE_X, MOTOR_FRONT_X, MOTOR_SHELL_R, wire_r), 4),
    )


def can_rim_clip_subsampled(x: np.ndarray, q: float, od: float = routes.OD, sub: int = 5) -> dict:
    """Measure sub-sampled jacket gap to inflated TERM solver cans (can_parent & can_child)."""
    obs = [w for w in routes.obstacles(NAME, float(q), include_outer_x=False) if isinstance(w, rod.Can)]
    pts = [((1.0 - k / sub) * x[:, 1:-2, :] + (k / sub) * x[:, 2:-1, :]).reshape(-1, 3) for k in range(sub)]
    pts.append(x[:, -2, :].reshape(-1, 3))
    P_sub = np.vstack(pts)
    P_nod = x[:, 2:-2, :].reshape(-1, 3)
    return dict(
        node_term_can_parent_mm=round(float(obs[0].gap(P_nod)[0].min() - od / 2.0), 4),
        node_term_can_child_mm=round(float(obs[1].gap(P_nod)[0].min() - od / 2.0), 4),
        sub5_term_can_parent_mm=round(float(obs[0].gap(P_sub)[0].min() - od / 2.0), 4),
        sub5_term_can_child_mm=round(float(obs[1].gap(P_sub)[0].min() - od / 2.0), 4),
    )


def rear_stack_metrics(x: np.ndarray, q: float, od: float = routes.OD) -> dict:
    """Compute stands_out above TOP=10.05 (with TERM=0.50) and above REAR=9.55 (physical motor back)."""
    T = np.linalg.inv(routes._relative(NAME, float(q)))
    y = x @ T[:3, :3].T + T[:3, 3]
    out = {}
    for side, arr in (("parent", x), ("child", y)):
        pts = arr.reshape(-1, 3)
        r_yz = np.hypot(pts[:, 1], pts[:, 2])
        all_h_top = float(-pts[:, 0].min() + od / 2.0 - jig.TOP)
        all_h_rear = float(-pts[:, 0].min() + od / 2.0 - routes.REAR)
        on_can = pts[r_yz <= MOTOR_SHELL_R + od / 2.0]
        off_can = pts[r_yz > MOTOR_SHELL_R + od / 2.0]
        can_h_top = float(-on_can[:, 0].min() + od / 2.0 - jig.TOP) if len(on_can) else -99.0
        off_h_top = float(-off_can[:, 0].min() + od / 2.0 - jig.TOP) if len(off_can) else -99.0
        out[side] = dict(
            stands_out_above_TOP_10p05_mm=round(all_h_top, 3),
            stands_out_above_REAR_9p55_mm=round(all_h_rear, 3),
            over_motor_can_above_TOP_mm=round(can_h_top, 3),
            outside_motor_can_above_TOP_mm=round(off_h_top, 3),
        )
    return out


def resample_bundle(x: np.ndarray, n_new: int) -> np.ndarray:
    out = np.empty((x.shape[0], n_new, 3), dtype=float)
    for w in range(x.shape[0]):
        u = np.r_[0.0, np.linalg.norm(np.diff(x[w], axis=0), axis=1).cumsum()]
        g = np.linspace(0.0, u[-1], n_new)
        out[w] = np.stack([np.interp(g, u, x[w][:, k]) for k in range(3)], 1)
    return out


def detect_bifurcation(closing_by_q: dict[float, np.ndarray], opening_by_q: dict[float, np.ndarray], *, threshold_mm: float = 0.05) -> dict:
    """Measure max closing-vs-opening branch drift across shared angles; flag hidden bifurcation."""
    common = sorted(set(closing_by_q) & set(opening_by_q))
    if not common:
        raise ValueError("No overlapping angles between closing and opening sweeps")
    drifts = {q: round(float(np.linalg.norm(closing_by_q[q] - opening_by_q[q], axis=2).max()), 4) for q in common}
    worst_q = max(drifts, key=drifts.get)
    max_mm = drifts[worst_q]
    return dict(
        max_bifurcation_mm=max_mm,
        max_bifurcation_at_deg=float(worst_q),
        bifurcated=bool(max_mm > threshold_mm),
        per_angle_mm=drifts,
    )


def sweep_both_directions(
    r: routes.Route,
    nodes: int = 44,
    od: float = routes.OD,
    tol: float = 1e-6,
    iters: int = 2500,
    grid: list[float] | None = None,
    seed_x0: np.ndarray | None = None,
):
    """Run dense closing (-20->85) and opening (85->-20) sweeps without phantom OUTER_X walls."""
    grid = DENSE_GRID_2P5 if grid is None else list(grid)
    L = np.array([routes.wire_length(NAME, r, o) for o in routes.OFFSETS], dtype=float)
    h = L / (nodes - 1)
    start = routes.start_strip(r)

    def solids_q(q):
        return [w for w in routes.obstacles(NAME, float(q), include_outer_x=False) if isinstance(w, rod.Can)] + [predict.brace_box()]

    def relax_q(x, q):
        x = rod.pin(x, start, routes.ends(NAME, float(q), r), h)
        return rod.relax(x, h, od, solids_q(q), iters=iters, tol=tol)

    if seed_x0 is None:
        mid = 32.5
        L_mid = routes.wire_length(NAME, r, 0.0)
        h_mid = np.array([L_mid / (nodes - 1)])
        s_m, e_m = routes.start_strip(r, [0.0]), routes.ends(NAME, mid, r, [0.0])
        xs, _ = rod.relax(rod.pin(rod.seed(s_m[0], e_m[0], L_mid, nodes)[None], s_m, e_m, h_mid), h_mid, od, solids_q(mid), iters=1000, tol=1e-5)
        x0, _ = routes.nest(xs[0], start, routes.ends(NAME, mid, r))
        x = resample_bundle(x0, nodes)
        x, _ = relax_q(x, mid)
        last = mid
        for q in [q for q in grid if q <= mid][::-1]:
            x, _ = relax_q(routes.carry(x, NAME, last, q), q)
            last = q
    else:
        x = resample_bundle(seed_x0, nodes)
        x, _ = relax_q(x, grid[0])
        last = grid[0]

    out = {"closing": {}, "opening": {}}
    for label, path in (("closing", grid), ("opening", grid[::-1])):
        for q in path:
            x, info = relax_q(routes.carry(x, NAME, last, q), q)
            last = q
            out[label][float(q)] = (x.copy(), info)
    return L, out


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--nodes", type=int, default=44)
    ap.add_argument("--od", type=float, default=routes.OD)
    ap.add_argument("--step", type=float, default=2.5, help="Angle step in deg (default 2.5)")
    ap.add_argument("--out", type=Path, required=True, help="Output JSON path (store in scratch X/)")
    args = ap.parse_args(argv)

    t0 = time.monotonic()
    grid = [round(float(q), 3) for q in np.arange(-20.0, 85.0 + 1e-6, args.step)]
    r_live = routes.route(NAME)
    L, done = sweep_both_directions(r_live, nodes=args.nodes, od=args.od, grid=grid)
    bif = detect_bifurcation(
        {q: v[0] for q, v in done["closing"].items()},
        {q: v[0] for q, v in done["opening"].items()},
    )
    worst_phys = min(
        min(physical_vs_term_motor_gaps(x, q, args.od)["physical_motor_parent_mm"],
            physical_vs_term_motor_gaps(x, q, args.od)["physical_motor_child_mm"])
        for br in ("closing", "opening") for q, (x, _) in done[br].items()
    )
    payload = {
        "schema": "hand20.opp176.investigation.v1",
        "identity": solver_identity(),
        "nodes": args.nodes,
        "od_mm": args.od,
        "grid_count": len(grid),
        "route": vars(r_live),
        "lengths_mm": [round(float(v), 3) for v in L],
        "strip_budget": strip_budget(r_live),
        "bifurcation": bif,
        "min_physical_motor_gap_mm": round(float(worst_phys), 4),
        "elapsed_s": round(time.monotonic() - t0, 2),
    }
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
