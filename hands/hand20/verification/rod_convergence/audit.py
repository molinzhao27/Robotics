"""Independent all-crossing elastic-rod convergence & phantom-wall audit (HAND20 Slim).

Read-only against `slim.wiring.{rod,routes,shapes,simulate}`. Quantifies for any
subset of the 15 moving crossings:
  1. Exact stored residual & active obstacles (real solids vs phantom OUTER_X walls).
  2. True convergence (identical 44 nodes & obstacles, up to --iters iterations, --tol).
  3. Phantom-wall removal (dropping the 2 non-physical OUTER_X planes) & protrusion past OUTER_X.
  4. Reversal/warm-start hysteresis (upper -> lower -> upper sweep at converged tolerance).
  5. Exact interpolated wire shift & protrusion at `neutral` and `hero` poses.

No host paths are written into output JSON.
"""
from __future__ import annotations

import argparse
from hashlib import sha256
import json
import os
from pathlib import Path
import time

for _v in (
    "OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS",
    "BLIS_NUM_THREADS", "VECLIB_MAXIMUM_THREADS", "NUMEXPR_NUM_THREADS",
):
    os.environ[_v] = "1"

import numpy as np

from slim import profile as P
from slim.wiring import rod, routes, shapes as wire_shapes, simulate


def labeled_obstacles(name: str, q: float):
    """Return list of (label, kind, obstacle) matching routes.obstacles(name, q) exactly."""
    obs = routes.obstacles(name, q)
    T = routes._relative(name, float(q))
    labels = [
        ("can_parent", "real_solid", obs[0]),
        ("can_child", "real_solid", obs[1]),
        ("seat_parent", "real_solid", obs[2]),
        ("seat_child", "real_solid", obs[3]),
        ("outer_x_parent", "phantom_wall", obs[4]),
        ("outer_x_child", "phantom_wall", obs[5]),
    ]
    idx = 6
    if np.allclose(T[:3, 0], [1, 0, 0]):
        labels.append(("bone_x_plane", "proxy_plane", obs[idx]))
        idx += 1
    if name == "thumb_opposition":
        labels.append(("palm_brace", "real_solid", obs[idx]))
        idx += 1
    assert idx == len(obs), f"{name}: obstacle count mismatch {idx} vs {len(obs)}"
    return labels


def eval_residual(x: np.ndarray, h: np.ndarray, walls) -> tuple[float, float]:
    E, g, _ = rod._assemble(x[None], h[None], routes.OD, walls)
    return float(E[0]), float(np.abs(g[0]).max())


def min_radius(x: np.ndarray) -> float:
    k = rod.curvature(x)
    return float(1.0 / np.linalg.norm(k, axis=2).max())


def active_obstacles(x: np.ndarray, labeled, tol_mm: float = 0.05) -> list[dict]:
    pts = x[:, 2:-2].reshape(-1, 3)
    out = []
    for lbl, kind, w in labeled:
        g = float(w.gap(pts)[0].min() - routes.OD / 2.0)
        if g < tol_mm:
            out.append({"label": lbl, "kind": kind, "min_gap_mm": round(g, 5)})
    return out


def phantom_protrusion_mm(x: np.ndarray, labeled) -> float:
    """Positive mm by which wire outer surface protrudes past either phantom OUTER_X plane."""
    pts = x[:, 2:-2].reshape(-1, 3)
    worst = 0.0
    for lbl, kind, w in labeled:
        if kind == "phantom_wall":
            g = float(w.gap(pts)[0].min() - routes.OD / 2.0)
            if g < 0.0:
                worst = max(worst, -g)
    return worst


def interp_curve(angles: np.ndarray, curves: np.ndarray, q_target: float) -> np.ndarray:
    if q_target <= angles[0]:
        return curves[0]
    if q_target >= angles[-1]:
        return curves[-1]
    i = int(np.searchsorted(angles, q_target)) - 1
    t = (q_target - angles[i]) / (angles[i + 1] - angles[i])
    return (1.0 - t) * curves[i] + t * curves[i + 1]


def audit_crossing(name: str, iters: int = 4000, tol: float = 1e-6, rev_iters: int = 2000) -> dict:
    t0 = time.monotonic()
    data = np.load(simulate.SHAPES)
    angles = np.asarray(data[f"{name}.angles"], dtype=np.float64)
    stored = np.asarray(data[f"{name}.nodes"], dtype=np.float64)  # (A, 4, 44, 3)
    r = routes.route(name)
    L = np.array([routes.wire_length(name, r, o) for o in routes.OFFSETS], dtype=np.float64)
    nodes = stored.shape[2]
    h = L / (nodes - 1)
    s_strip = routes.start_strip(r)

    per_angle = []
    conv_curves = np.empty_like(stored)
    noph_curves = np.empty_like(stored)

    active_counts = {}
    phantom_active_angles = 0
    bone_active_angles = 0
    real_active_angles = 0

    for idx, q in enumerate(angles):
        qf = float(q)
        labeled = labeled_obstacles(name, qf)
        all_walls = [w for _, _, w in labeled]
        real_walls = [w for _, kind, w in labeled if kind != "phantom_wall"]

        x_st = stored[idx]
        E_st, res_st = eval_residual(x_st, h, all_walls)
        R_st = min_radius(x_st)

        # Converge from stored curve with IDENTICAL obstacles
        x_cv, info_cv = rod.relax(x_st, h, routes.OD, all_walls, iters=iters, tol=tol)
        conv_curves[idx] = x_cv
        shift_cv = float(np.linalg.norm(x_cv - x_st, axis=2).max())
        R_cv = min_radius(x_cv)
        act_cv = active_obstacles(x_cv, labeled, tol_mm=0.05)
        for a in act_cv:
            active_counts[a["label"]] = active_counts.get(a["label"], 0) + 1
        if any(a["kind"] == "phantom_wall" for a in act_cv):
            phantom_active_angles += 1
        if any(a["kind"] == "proxy_plane" for a in act_cv):
            bone_active_angles += 1
        if any(a["kind"] == "real_solid" for a in act_cv):
            real_active_angles += 1

        # Remove ONLY the 2 phantom OUTER_X walls and relax to convergence from x_cv
        x_np, info_np = rod.relax(x_cv, h, routes.OD, real_walls, iters=iters, tol=tol)
        noph_curves[idx] = x_np
        shift_np_vs_cv = float(np.linalg.norm(x_np - x_cv, axis=2).max())
        shift_np_vs_st = float(np.linalg.norm(x_np - x_st, axis=2).max())
        protr_np = phantom_protrusion_mm(x_np, labeled)
        R_np = min_radius(x_np)

        per_angle.append({
            "q_deg": round(qf, 3),
            "res_stored": float(f"{res_st:.3e}"),
            "res_conv": float(f"{info_cv['residual']:.3e}"),
            "E_stored": round(E_st, 6),
            "E_conv": round(info_cv["energy"], 6),
            "R_stored_mm": round(R_st, 4),
            "R_conv_mm": round(R_cv, 4),
            "shift_conv_mm": round(shift_cv, 4),
            "active_obstacles": [a["label"] for a in act_cv],
            "res_no_phantom": float(f"{info_np['residual']:.3e}"),
            "shift_no_phantom_vs_conv_mm": round(shift_np_vs_cv, 4),
            "shift_no_phantom_vs_stored_mm": round(shift_np_vs_st, 4),
            "protrusion_past_outer_x_mm": round(protr_np, 4),
            "R_no_phantom_mm": round(R_np, 4),
        })

    # Reversal / warm-start hysteresis sweep (upper -> lower -> upper at converged tol)
    x_walk = conv_curves[-1].copy()
    last_q = float(angles[-1])
    max_rev_drift = 0.0
    max_rev_at = float(angles[-1])
    for idx in list(range(len(angles) - 2, -1, -1)) + list(range(1, len(angles))):
        qf = float(angles[idx])
        e_strip = routes.ends(name, qf, r)
        x_walk = rod.pin(routes.carry(x_walk, name, last_q, qf), s_strip, e_strip, h)
        x_walk, _ = rod.relax(x_walk, h, routes.OD, routes.obstacles(name, qf), iters=rev_iters, tol=tol)
        drift = float(np.linalg.norm(x_walk - conv_curves[idx], axis=2).max())
        if drift > max_rev_drift:
            max_rev_drift = drift
            max_rev_at = qf
        last_q = qf

    # Evaluate exact interpolated shifts & protrusion at neutral and hero
    pose_checks = {}
    for pname in ("neutral", "hero"):
        qp = float(P.POSES[pname][name])
        st_p = interp_curve(angles, stored, qp)
        cv_p = interp_curve(angles, conv_curves, qp)
        np_p = interp_curve(angles, noph_curves, qp)
        labeled_p = labeled_obstacles(name, qp)
        pose_checks[pname] = {
            "q_deg": round(qp, 3),
            "shift_conv_mm": round(float(np.linalg.norm(cv_p - st_p, axis=2).max()), 4),
            "shift_no_phantom_vs_conv_mm": round(float(np.linalg.norm(np_p - cv_p, axis=2).max()), 4),
            "protrusion_past_outer_x_mm": round(phantom_protrusion_mm(np_p, labeled_p), 4),
        }

    worst_cv = max(per_angle, key=lambda d: d["shift_conv_mm"])
    worst_np = max(per_angle, key=lambda d: d["protrusion_past_outer_x_mm"])
    worst_np_shift = max(per_angle, key=lambda d: d["shift_no_phantom_vs_conv_mm"])
    max_res_st = max(d["res_stored"] for d in per_angle)
    max_res_cv = max(d["res_conv"] for d in per_angle)

    return {
        "crossing": name,
        "angles_count": len(angles),
        "elapsed_s": round(time.monotonic() - t0, 2),
        "max_res_stored": float(f"{max_res_st:.3e}"),
        "max_res_conv": float(f"{max_res_cv:.3e}"),
        "converged_within_tol": bool(max_res_cv <= tol * 10.0),
        "max_shift_conv_mm": worst_cv["shift_conv_mm"],
        "max_shift_conv_at_deg": worst_cv["q_deg"],
        "moves_gt_0_1mm_on_conv": bool(worst_cv["shift_conv_mm"] > 0.10),
        "min_R_stored_mm": min(d["R_stored_mm"] for d in per_angle),
        "min_R_conv_mm": min(d["R_conv_mm"] for d in per_angle),
        "min_R_no_phantom_mm": min(d["R_no_phantom_mm"] for d in per_angle),
        "active_obstacle_angle_counts": active_counts,
        "phantom_active_angles": phantom_active_angles,
        "bone_proxy_active_angles": bone_active_angles,
        "real_solid_active_angles": real_active_angles,
        "max_shift_no_phantom_vs_conv_mm": worst_np_shift["shift_no_phantom_vs_conv_mm"],
        "max_shift_no_phantom_at_deg": worst_np_shift["q_deg"],
        "max_protrusion_past_outer_x_mm": worst_np["protrusion_past_outer_x_mm"],
        "max_protrusion_at_deg": worst_np["q_deg"],
        "max_reversal_drift_mm": round(max_rev_drift, 4),
        "max_reversal_drift_at_deg": round(max_rev_at, 3),
        "poses": pose_checks,
        "per_angle": per_angle,
    }


def main(argv=None) -> int:
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--crossings", nargs="*", default=list(routes.CROSSINGS))
    p.add_argument("--iters", type=int, default=4000)
    p.add_argument("--tol", type=float, default=1e-6)
    p.add_argument("--rev-iters", type=int, default=2000)
    p.add_argument("--out", type=Path, required=True)
    args = p.parse_args(argv)

    t0 = time.monotonic()
    rows = []
    for name in args.crossings:
        res = audit_crossing(name, iters=args.iters, tol=args.tol, rev_iters=args.rev_iters)
        rows.append(res)
        print(
            f"{name:17s} n={res['angles_count']:2d} res={res['max_res_stored']:.1e}->{res['max_res_conv']:.1e} "
            f"d_conv={res['max_shift_conv_mm']:5.3f}mm@{res['max_shift_conv_at_deg']:5.1f} "
            f"ph_act={res['phantom_active_angles']:2d}/{res['angles_count']:2d} "
            f"protr={res['max_protrusion_past_outer_x_mm']:5.3f}mm "
            f"d_noph={res['max_shift_no_phantom_vs_conv_mm']:5.3f}mm "
            f"rev={res['max_reversal_drift_mm']:5.3f}mm "
            f"neu={res['poses']['neutral']['shift_conv_mm']:.3f} hero={res['poses']['hero']['shift_conv_mm']:.3f} "
            f"({res['elapsed_s']:.1f}s)",
            flush=True,
        )

    args.out.parent.mkdir(parents=True, exist_ok=True)
    payload = {
        "schema": "hand20.rod_convergence.v1",
        "elapsed_s": round(time.monotonic() - t0, 2),
        "params": {"iters": args.iters, "tol": args.tol, "rev_iters": args.rev_iters, "nodes": simulate.NODES},
        "sources_sha256": {
            "shapes.npz": sha256(simulate.SHAPES.read_bytes()).hexdigest(),
            "summary.json": sha256(simulate.SUMMARY.read_bytes()).hexdigest(),
            "rod.py": sha256(Path(rod.__file__).read_bytes()).hexdigest(),
            "routes.py": sha256(Path(routes.__file__).read_bytes()).hexdigest(),
            "simulate.py": sha256(Path(simulate.__file__).read_bytes()).hexdigest(),
        },
        "crossings": rows,
    }
    args.out.write_text(json.dumps(payload, indent=2) + "\n")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
