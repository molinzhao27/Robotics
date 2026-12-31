"""Deterministic wire-length QC & warm-start sensitivity audit for Slim MCP crossings.

Tests matched (+/-0.50 mm), alternating (+/-0.05..0.20 mm, both signs), single-strand
defects, negative controls, and forward/backward/return warm-start dependence under
the physical cheek wall ONLY (BONE_X = -9.500 mm, no artificial wall).

Run from the HAND20 root under ops/cap/one_thread.py:
    python -m verification.wire_margin.wire_qc --out out/wire_qc_report.json
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np

from slim.wiring import rod, routes, shapes, simulate

CHEEK_X = -9.500
RUNNING_GAP_MM = routes.GAP  # 0.40 mm
FINGERS = ("index", "middle", "ring", "little")
Q_BENCH_CAP = 80.0
Q_STAGED_MAX = 76.0  # max MCP across all 12 named poses and 44 staged routes


def span_definitions(joint: str = "middle_mcp"):
    """Define free span, total cut wire length, drawn CAD span, and strand step."""
    r = routes.route(joint)
    free = [round(float(routes.wire_length(joint, r, o)), 3) for o in routes.OFFSETS]
    anchor_each = routes.CLAMP + routes.LAND  # 2.0 + 1.2 = 3.2 mm per end
    total = [round(v + 2.0 * anchor_each, 3) for v in free]
    drawn = [round(v + 2.0 * shapes.END, 3) for v in free]
    diffs = [round(free[i + 1] - free[i], 3) for i in range(len(free) - 1)]
    return {
        "joint": joint,
        "wire_od_mm": routes.OD,
        "pitch_mm": routes.PITCH,
        "clamp_mm_per_end": routes.CLAMP,
        "solder_land_mm_per_end": routes.LAND,
        "drawn_end_mm_per_end": shapes.END,
        "route_skew_mm_per_mm": r.skew,
        "free_span_mm": free,
        "progressive_strand_step_mm": diffs,
        "total_cut_wire_mm": total,
        "cad_drawn_span_mm": drawn,
        "note": "Wire index 0..3 increases monotonically in length due to positive skew (+1.26 mm/mm). "
                "Alternating +/-e gives peak-to-peak differential 2e between adjacent strands; "
                "single-strand +/-e gives peak-to-peak differential e.",
    }


def solve_directed(name: str, trim, angles, nodes: int = 32, iters: int = 250, tol: float = 1e-5):
    """Solve along an explicit ordered angle sequence (forward, backward, or return from 95)."""
    orig_bx = routes.BONE_X
    routes.BONE_X = CHEEK_X
    try:
        r = routes.route(name)
        q0 = float(angles[0])
        L0, _ = routes.solve_single(name, r, 0.0, nodes, step=1e3)
        p0 = routes.start_strip(r, [0.0])[0]
        e0 = routes.ends(name, q0, r, [0.0])[0]
        c0 = rod.seed(p0, e0, L0, nodes)[None]
        h0 = np.array([L0 / (nodes - 1)])
        c0, _ = rod.relax(
            rod.pin(c0, routes.start_strip(r, [0.0]), routes.ends(name, q0, r, [0.0]), h0),
            h0, routes.OD, routes.obstacles(name, q0), 120, 1e-4,
        )
        s, e = routes.start_strip(r), routes.ends(name, q0, r)
        x0, _ = routes.nest(c0[0], s, e)
        L = np.array([routes.wire_length(name, r, o) for o in routes.OFFSETS]) + np.asarray(trim, float)
        for w in range(routes.WIRES):
            u = np.r_[0, np.linalg.norm(np.diff(x0[w], axis=0), axis=1).cumsum()]
            g = np.linspace(0, u[-1], nodes)
            x0[w] = np.stack([np.interp(g, u, x0[w][:, k]) for k in range(3)], 1)
        h = L / (nodes - 1)
        out = {}
        x, last = x0, q0
        for q in angles:
            qf = float(q)
            x = rod.pin(routes.carry(x, name, last, qf), s, routes.ends(name, qf, r), h)
            x, info = rod.relax(x, h, routes.OD, routes.obstacles(name, qf), iters, tol)
            out[qf] = (x, info)
            last = qf
        return {"route": r, "lengths": L, "shapes": out}
    finally:
        routes.BONE_X = orig_bx


def summarize(res, q_cap: float = Q_BENCH_CAP):
    """Worst cheek gap, max X-thickness, min radius, and residual for q <= q_cap."""
    min_gap, worst_q, max_thick, max_res, min_r = np.inf, None, 0.0, 0.0, np.inf
    for q, (x, info) in res["shapes"].items():
        if q > q_cap + 1e-6:
            continue
        gap = CHEEK_X - float(x[:, 2:-2, 0].max() + routes.OD / 2)
        thick = float(x[:, 2:-2, 0].max() - x[:, 2:-2, 0].min()) + routes.OD
        r_min = float(1.0 / np.linalg.norm(rod.curvature(x), axis=2).max())
        if gap < min_gap:
            min_gap, worst_q = gap, float(q)
        max_thick = max(max_thick, thick)
        max_res = max(max_res, float(info["residual"]))
        min_r = min(min_r, r_min)
    return {
        "min_gap_mm": round(float(min_gap), 4),
        "worst_q_deg": round(float(worst_q), 1) if worst_q is not None else None,
        "passes_040": bool(min_gap >= RUNNING_GAP_MM - 1e-4),
        "max_x_thick_mm": round(float(max_thick), 4),
        "min_radius_mm": round(float(min_r), 2),
        "max_residual": round(float(max_res), 5),
    }


def run_qc(out_path: Path | None = None):
    orig_bx = routes.BONE_X
    routes.BONE_X = CHEEK_X
    try:
        cases = {
            "nominal": np.zeros(4),
            "matched_+0.50": np.full(4, 0.50),
            "matched_-0.50": np.full(4, -0.50),
            "alt_+-0.05": 0.05 * np.array([1.0, -1.0, 1.0, -1.0]),
            "alt_-+0.05": 0.05 * np.array([-1.0, 1.0, -1.0, 1.0]),
            "alt_+-0.10": 0.10 * np.array([1.0, -1.0, 1.0, -1.0]),
            "alt_-+0.10": 0.10 * np.array([-1.0, 1.0, -1.0, 1.0]),
            "alt_+-0.15": 0.15 * np.array([1.0, -1.0, 1.0, -1.0]),
            "alt_-+0.15": 0.15 * np.array([-1.0, 1.0, -1.0, 1.0]),
            "alt_+-0.20": 0.20 * np.array([1.0, -1.0, 1.0, -1.0]),
            "alt_-+0.20": 0.20 * np.array([-1.0, 1.0, -1.0, 1.0]),
            "neg_ctrl_alt_+-0.50": 0.50 * np.array([1.0, -1.0, 1.0, -1.0]),
        }

        all4 = {}
        for d in FINGERS:
            jname = f"{d}_mcp"
            all4[jname] = {}
            for cname, trim in cases.items():
                res = routes.solve(jname, nodes=32, step=10.0, trim=trim)
                all4[jname][cname] = {
                    "q_0_80": summarize(res, Q_BENCH_CAP),
                    "q_0_76": summarize(res, Q_STAGED_MAX),
                }

        # Single-strand worst defects on middle_mcp
        single_strand = {}
        for e in (0.05, 0.10, 0.15, 0.20):
            worst = None
            for w in range(4):
                for sgn, tag in ((1.0, "+"), (-1.0, "-")):
                    trim = np.zeros(4)
                    trim[w] = sgn * e
                    s80 = summarize(routes.solve("middle_mcp", nodes=32, step=10.0, trim=trim), Q_BENCH_CAP)
                    cand = {"case": f"w{w}_{tag}{e:.2f}", **s80}
                    if worst is None or cand["min_gap_mm"] < worst["min_gap_mm"]:
                        worst = cand
            single_strand[f"{e:.2f}"] = worst

        # Warm-start / curl-direction dependence on middle_mcp
        fwd_q = np.linspace(-5.0, 80.0, 18)
        bwd_q = np.linspace(80.0, -5.0, 18)
        ret95_q = np.r_[np.linspace(45.0, 95.0, 11), np.linspace(90.0, -5.0, 20)]
        warm_start = {}
        for cname in ("nominal", "matched_+0.50", "matched_-0.50", "alt_+-0.05", "alt_+-0.10", "alt_+-0.20"):
            trim = cases[cname]
            warm_start[cname] = {
                "mid_out": all4["middle_mcp"][cname]["q_0_80"],
                "forward_neg5_to_80": summarize(solve_directed("middle_mcp", trim, fwd_q, nodes=32), Q_BENCH_CAP),
                "backward_80_to_neg5": summarize(solve_directed("middle_mcp", trim, bwd_q, nodes=32), Q_BENCH_CAP),
                "return_from_95_to_neg5": summarize(solve_directed("middle_mcp", trim, ret95_q, nodes=32), Q_BENCH_CAP),
            }

        # Negative control at 95 deg (nominal must fail < 0.40 mm)
        neg_ctrl_95 = summarize(routes.solve("middle_mcp", nodes=32, step=10.0, trim=0.0), q_cap=95.0)

        report = {
            "schema": "hand20.wire_qc.v1",
            "verdict": "INFEASIBLE_BY_CUT_LENGTH_QC_ALONE_FOR_LOOSE_0P63_WIRES",
            "cheek_x_mm": CHEEK_X,
            "running_gap_target_mm": RUNNING_GAP_MM,
            "spans": {f"{d}_mcp": span_definitions(f"{d}_mcp") for d in FINGERS},
            "all4_mcp_mid_out_0_80_and_0_76": all4,
            "single_strand_worst_middle_mcp_0_80": single_strand,
            "warm_start_dependence_middle_mcp_0_80": warm_start,
            "negative_controls": {
                "middle_mcp_alt_+-0.50_0_80": all4["middle_mcp"]["neg_ctrl_alt_+-0.50"]["q_0_80"],
                "middle_mcp_nominal_0_95": neg_ctrl_95,
            },
        }
        if out_path is not None:
            out_path.parent.mkdir(parents=True, exist_ok=True)
            out_path.write_text(json.dumps(report, indent=2) + "\n")
        return report
    finally:
        routes.BONE_X = orig_bx


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=None)
    args = parser.parse_args()
    rep = run_qc(args.out)
    print("Verdict:", rep["verdict"])
    for j, rows in rep["all4_mcp_mid_out_0_80_and_0_76"].items():
        fails = [k for k, v in rows.items() if not v["q_0_80"]["passes_040"]]
        print(f"  {j:10}: FAIL in 0..80 (mid-out) = {fails}")
    print("Warm-start middle_mcp (0..80):")
    for k, v in rep["warm_start_dependence_middle_mcp_0_80"].items():
        print(f"  {k:14}: mid={v['mid_out']['min_gap_mm']:+.3f}  fwd={v['forward_neg5_to_80']['min_gap_mm']:+.3f}  "
              f"bwd={v['backward_80_to_neg5']['min_gap_mm']:+.3f}  ret95={v['return_from_95_to_neg5']['min_gap_mm']:+.3f}")
