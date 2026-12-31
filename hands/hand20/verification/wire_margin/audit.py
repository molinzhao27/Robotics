"""Audit Slim MCP-to-PIP wire-to-cheek clearance, virtual-wall reactions, and bench limits.

Run from the HAND20 root under ops/cap/one_thread.py:
    python -m verification.wire_margin.audit --out out/wire_release88_report.json
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np

from slim import profile as sp
from slim.wiring import rod, routes, shapes, simulate

FINGERS = ("index", "middle", "ring", "little")
CHEEK_X = -9.500
RUNNING_GAP_MM = routes.GAP  # 0.40 mm
BENCH_MCP_LIMIT_DEG = 80.0


def wall_reaction_and_release(name: str, q: float, x: np.ndarray, lengths: np.ndarray):
    """Measure BONE_X wall reaction, free-equilibrium residual, and snap-back to real cheek (-9.50)."""
    h = lengths / (x.shape[1] - 1)
    obs = routes.obstacles(name, q)
    bone_walls = [w for w in obs if isinstance(w, rod.Wall) and np.allclose(w.normal, (-1, 0, 0))]
    phys_walls = [w for w in obs if w not in bone_walls]

    n_act, f_wall, max_pen = 0, 0.0, 0.0
    if bone_walls:
        gap_w, _ = bone_walls[0].gap(x.reshape(-1, 3))
        r_w = np.minimum(gap_w.reshape(x.shape[0], x.shape[1]) - routes.OD / 2, 0.0)
        r_w[:, :2] = r_w[:, -2:] = 0.0
        n_act = int((r_w < 0).sum())
        max_pen = float((-r_w).max())
        f_wall = float(rod.CONTACT * (-r_w).sum())

    _, g_with, _ = rod._assemble(x[None], h[None], routes.OD, obs)
    _, g_no_bone, _ = rod._assemble(x[None], h[None], routes.OD, phys_walls)

    orig_bx = routes.BONE_X
    routes.BONE_X = CHEEK_X
    try:
        x_rel, _ = rod.relax(x, h, routes.OD, routes.obstacles(name, q), iters=250, tol=1e-5)
    finally:
        routes.BONE_X = orig_bx

    max_surf_x = float(x[:, 2:-2, 0].max() + routes.OD / 2)
    min_surf_x = float(x[:, 2:-2, 0].min() - routes.OD / 2)
    rel_gap = CHEEK_X - float(x_rel[:, 2:-2, 0].max() + routes.OD / 2)
    shift = float(np.linalg.norm(x_rel - x, axis=2).max())
    return {
        "cheek_gap_mm": round(CHEEK_X - max_surf_x, 4),
        "outer_surf_x_mm": round(min_surf_x, 4),
        "active_wall_nodes": n_act,
        "wall_reaction_EI_mm2": round(f_wall, 4),
        "max_wall_penetration_mm": round(max_pen, 6),
        "residual_with_wall": round(float(np.abs(g_with).max()), 6),
        "residual_no_bone_wall": round(float(np.abs(g_no_bone).max()), 6),
        "released_to_real_cheek_gap_mm": round(rel_gap, 4),
        "released_max_node_shift_mm": round(shift, 4),
    }


def x_stacking_profile(joint: str = "middle_mcp", angles=(0.0, 72.0, 80.0, 85.0, 90.0, 95.0)):
    """Show single-layer (0.63 mm) to 2-wire X-stacking (~1.24 mm) transition vs MCP angle."""
    rows = []
    for qv in angles:
        x = shapes.crossing(joint, float(qv))
        thickness = float(x[:, 2:-2, 0].max() - x[:, 2:-2, 0].min()) + routes.OD
        gap = CHEEK_X - (float(x[:, 2:-2, 0].max()) + routes.OD / 2)
        rows.append({
            "angle_deg": float(qv),
            "total_x_thickness_mm": round(thickness, 4),
            "cheek_gap_mm": round(gap, 4),
        })
    return rows


def run_audit(out_path: Path | None = None):
    orig_bx = routes.BONE_X
    wall_audit = {}
    try:
        for d in FINGERS:
            jname = f"{d}_mcp"
            wall_audit[jname] = {}
            for label, bx in (("baseline_neg9p60", -9.60), ("virtual_neg9p95_rejected", -9.95), ("real_cheek_neg9p50", CHEEK_X)):
                routes.BONE_X = bx
                res = routes.solve(jname, nodes=simulate.NODES, step=simulate.STEP)
                x95 = res["shapes"][95.0][0]
                wall_audit[jname][label] = {
                    "installed_lengths_mm": [round(float(v), 2) for v in res["lengths"]],
                    **wall_reaction_and_release(jname, 95.0, x95, res["lengths"]),
                }
    finally:
        routes.BONE_X = orig_bx

    # Named pose envelope
    named_envelope = {}
    for d in FINGERS:
        jname = f"{d}_mcp"
        qmax = max(float(sp.POSES[p][jname]) for p in sp.POSES)
        x = shapes.crossing(jname, qmax)
        gap = CHEEK_X - float(x[:, 2:-2, 0].max() + routes.OD / 2)
        named_envelope[jname] = {"max_named_mcp_deg": qmax, "min_cheek_gap_mm": round(gap, 4)}

    # Cut variation under real cheek (-9.50, no virtual wall): 0..80 vs 0..95
    routes.BONE_X = CHEEK_X
    cut_sensitivity = {}
    try:
        for label, trim in (("nominal", 0.0), ("all_+0.5mm", 0.5), ("all_-0.5mm", -0.5),
                            ("alt_+-0.2mm", 0.2 * np.array([1, -1, 1, -1]))):
            res = routes.solve("middle_mcp", nodes=32, step=10.0, trim=trim)
            g80 = min(CHEEK_X - float(x[:, 2:-2, 0].max() + routes.OD / 2) for q, (x, _) in res["shapes"].items() if q <= 80.5)
            g95 = min(CHEEK_X - float(x[:, 2:-2, 0].max() + routes.OD / 2) for q, (x, _) in res["shapes"].items())
            m = routes.measure("middle_mcp", res)
            cut_sensitivity[label] = {
                "min_gap_0_80deg_mm": round(g80, 4),
                "min_gap_0_95deg_mm": round(g95, 4),
                "min_radius_mm": round(m["min_radius"], 3),
            }
    finally:
        routes.BONE_X = orig_bx

    report = {
        "schema": "hand20.wire_margin_release.v2",
        "decision": "REJECT_VIRTUAL_WALL_BONE_X_NEG9P95_USE_BENCH_MCP_LIMIT_80DEG",
        "cheek_face_x_mm": CHEEK_X,
        "outer_x_limit_mm": routes.OUTER_X,
        "available_x_slot_mm": round(CHEEK_X - routes.OUTER_X, 3),
        "wire_od_mm": routes.OD,
        "two_wire_stack_mm": round(2 * routes.OD, 3),
        "bench_mcp_limit_deg": BENCH_MCP_LIMIT_DEG,
        "named_pose_mcp_envelope": named_envelope,
        "middle_mcp_x_stacking_profile": x_stacking_profile("middle_mcp"),
        "wall_reaction_and_release_95deg": wall_audit,
        "real_cheek_cut_variation_middle_mcp": cut_sensitivity,
    }
    if out_path is not None:
        out_path.parent.mkdir(parents=True, exist_ok=True)
        out_path.write_text(json.dumps(report, indent=2) + "\n")
    return report


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=None)
    args = parser.parse_args()
    rep = run_audit(args.out)
    print("Decision:", rep["decision"])
    for j, rows in rep["wall_reaction_and_release_95deg"].items():
        b = rows["baseline_neg9p60"]
        v = rows["virtual_neg9p95_rejected"]
        print(f"  {j:10}: base(-9.60) gap={b['cheek_gap_mm']:+.4f} F={b['wall_reaction_EI_mm2']:.3f} | "
              f"virt(-9.95) gap={v['cheek_gap_mm']:+.4f} act={v['active_wall_nodes']:2d} F={v['wall_reaction_EI_mm2']:.3f} "
              f"res_no_wall={v['residual_no_bone_wall']:.4f} -> rel={v['released_to_real_cheek_gap_mm']:+.4f}")
