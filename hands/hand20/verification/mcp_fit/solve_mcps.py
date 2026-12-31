"""Stage 1: Cold-bench elastic-rod equilibrium, hysteresis, and +-0.10 mm trim solver for the 5 MCP crossings.

Evaluates index_mcp, middle_mcp, ring_mcp, little_mcp, and thumb_mcp using the real
slim.wiring.{rod,routes,simulate} solver (44 nodes, OD=0.63 mm, iters=4000, tol=1e-6):
  1. Named-pose and 44-staged-path q ranges from slim.profile.POSES and waypoints.json.
  2. Converged forward & reverse sweeps WITH phantom OUTER_X walls (baseline) and WITHOUT
     the 2 phantom OUTER_X walls (real motor cans, seats, and bone_x_plane only).
  3. Explicit -X and +X imperfection kicks (-/+0.20 mm) to capture both mirror-symmetric
     out-of-plane buckling branches and identify conservative branches.
  4. +-0.10 mm wire-length trim sensitivity (+0.10 uniform, -0.10 uniform, and alternating
     [+0.10, -0.10, +0.10, -0.10] differential cut-length tolerance).

No host paths are written into outputs.
"""
from __future__ import annotations

import argparse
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
from slim.wiring import rod, routes, simulate

MCP_CROSSINGS = ("index_mcp", "middle_mcp", "ring_mcp", "little_mcp", "thumb_mcp")

FINGER_PROBE = (0.0, 59.0, 72.0, 76.0, 80.0, 85.0, 90.0, 95.0)
FINGER_SWEEP = (0.0, 20.0, 40.0, 59.0, 72.0, 76.0, 80.0, 85.0, 90.0, 95.0)
FINGER_TRIM_ANGLES = (80.0, 85.0, 90.0, 95.0)

THUMB_PROBE = (0.0, 29.22, 58.68, 60.0, 67.5, 70.0, 75.0)
THUMB_SWEEP = (0.0, 15.0, 29.22, 45.0, 58.68, 60.0, 67.5, 70.0, 75.0)
THUMB_TRIM_ANGLES = (58.68, 60.0, 67.5, 75.0)


def split_obstacles(name: str, q: float):
    """Return (all_walls_with_historical_outer_x, real_walls_nominal, outer_x_walls, bone_x_wall).

    `real_walls_nominal` uses physical-free nominal obstacles (`include_outer_x=False`).
    `all_walls_with_historical_outer_x` explicitly activates the two historical OUTER_X
    reference planes (`include_outer_x=True`) so baseline comparisons and analytic OUTER_X
    measurements remain exact without re-introducing fake walls into default routes.
    """
    real_walls = list(routes.obstacles(name, float(q), include_outer_x=False))
    all_walls = list(routes.obstacles(name, float(q), include_outer_x=True))
    bone_x = next(
        (w for w in real_walls if isinstance(w, rod.Wall) and np.allclose(w.normal, (-1.0, 0.0, 0.0))),
        None,
    )
    outer_x = [w for w in all_walls if isinstance(w, rod.Wall) and w is not bone_x and not np.allclose(w.normal, (-1.0, 0.0, 0.0))]
    return all_walls, real_walls, outer_x, bone_x


def min_bend_radius(x: np.ndarray) -> float:
    k = rod.curvature(x)
    return float(1.0 / np.linalg.norm(k, axis=2).max())


def length_strain(x: np.ndarray, L: np.ndarray) -> float:
    seg = np.linalg.norm(np.diff(x, axis=1), axis=2).sum(axis=1)
    return float(np.abs(seg / L - 1.0).max())


def wire_to_wire_gap(x: np.ndarray) -> float:
    return float(rod.spacing(x) - routes.OD)


def outer_x_protrusion(x: np.ndarray, outer_x_walls) -> float:
    """Positive mm by which wire outer surface (OD/2) protrudes past either phantom OUTER_X plane."""
    pts = x[:, 2:-2].reshape(-1, 3)
    worst = 0.0
    for w in outer_x_walls:
        g = float(w.gap(pts)[0].min() - routes.OD / 2.0)
        if g < 0.0:
            worst = max(worst, -g)
    return worst


def bone_x_surface_gap(x: np.ndarray, bone_wall) -> float | None:
    if bone_wall is None:
        return None
    pts = x[:, 2:-2].reshape(-1, 3)
    return float(bone_wall.gap(pts)[0].min() - routes.OD / 2.0)


def collect_q_ranges() -> dict:
    """Collect joint limits, named-pose ranges, and 44-staged-path ranges for all 5 MCPs."""
    wp_path = Path(P.__file__).resolve().parent / "reach" / "results" / "waypoints.json"
    wp = json.loads(wp_path.read_text())
    jnames = wp["joints"]
    out = {}
    for name in MCP_CROSSINGS:
        j = next(x for x in P.joints() if x.name == name)
        named_vals = [(float(q[name]), pname) for pname, q in P.POSES.items()]
        lo_n, lo_n_src = min(named_vals)
        hi_n, hi_n_src = max(named_vals)

        idx = jnames.index(name)
        lo_s, hi_s = 1e9, -1e9
        lo_s_src = hi_s_src = ""
        for ep_name, vec in wp["endpoints"].items():
            v = float(vec[idx])
            if v < lo_s:
                lo_s, lo_s_src = v, f"endpoint:{ep_name}"
            if v > hi_s:
                hi_s, hi_s_src = v, f"endpoint:{ep_name}"
        for p in wp["paths"]:
            pid = p["id"]
            for k_i, pt in enumerate(p["waypoints"]):
                v = float(pt["q_deg"][idx])
                if v < lo_s:
                    lo_s, lo_s_src = v, f"{pid}[{k_i}:{pt['name']}]"
                if v > hi_s:
                    hi_s, hi_s_src = v, f"{pid}[{k_i}:{pt['name']}]"

        out[name] = {
            "joint_limits_deg": [float(j.limits[0]), float(j.limits[1])],
            "named_poses_min_deg": round(lo_n, 3),
            "named_poses_min_pose": lo_n_src,
            "named_poses_max_deg": round(hi_n, 3),
            "named_poses_max_pose": hi_n_src,
            "staged_44_min_deg": round(lo_s, 3),
            "staged_44_min_src": lo_s_src,
            "staged_44_max_deg": round(hi_s, 3),
            "staged_44_max_src": hi_s_src,
            "named_pose_values_deg": {pname: round(float(q[name]), 3) for pname, q in P.POSES.items()},
        }
    return out


def _solve_sweep(
    name: str,
    angles_seq: list[float],
    stored_ang: np.ndarray,
    stored_nod: np.ndarray,
    no_phantom: bool,
    trim: float | np.ndarray = 0.0,
    iters: int = 4000,
    tol: float = 1e-6,
) -> dict[float, tuple[np.ndarray, dict]]:
    r = routes.route(name)
    trim_arr = np.broadcast_to(np.asarray(trim, float), (routes.WIRES,))
    L = np.array([routes.wire_length(name, r, o) for o in routes.OFFSETS], float) + trim_arr
    nodes = stored_nod.shape[2]
    h = L / (nodes - 1)
    s = routes.start_strip(r)

    q0 = float(angles_seq[0])
    i0 = int(np.argmin(np.abs(stored_ang - q0)))
    x = routes.carry(stored_nod[i0].copy(), name, float(stored_ang[i0]), q0)
    last = q0
    out = {}
    for q in angles_seq:
        qf = float(q)
        e = routes.ends(name, qf, r)
        x = rod.pin(routes.carry(x, name, last, qf), s, e, h)
        all_w, real_w, _, _ = split_obstacles(name, qf)
        walls = real_w if no_phantom else all_w
        x, info = rod.relax(x, h, routes.OD, walls, iters=iters, tol=tol)
        out[qf] = (x.copy(), info)
        last = qf
    return out


def _solve_kicked(
    name: str,
    q: float,
    x_seed: np.ndarray,
    kick_x_mm: float,
    trim: float | np.ndarray = 0.0,
    iters: int = 4000,
    tol: float = 1e-6,
) -> tuple[np.ndarray, dict]:
    """Solve without phantom OUTER_X starting from a half-sine X-kicked seed to isolate a buckling branch."""
    r = routes.route(name)
    trim_arr = np.broadcast_to(np.asarray(trim, float), (routes.WIRES,))
    L = np.array([routes.wire_length(name, r, o) for o in routes.OFFSETS], float) + trim_arr
    nodes = x_seed.shape[1]
    h = L / (nodes - 1)
    s = routes.start_strip(r)
    e = routes.ends(name, float(q), r)
    x0 = x_seed.copy()
    bump = np.sin(np.linspace(0.0, np.pi, nodes))
    # Break mirror symmetry across the 4 strands with a smooth X kick
    signs = np.array([1.0, -1.0, 1.0, -1.0]) if kick_x_mm >= 0 else np.array([-1.0, 1.0, -1.0, 1.0])
    x0[:, 2:-2, 0] += abs(kick_x_mm) * 0.6 * signs[:, None] * bump[None, 2:-2]
    x0[:, 2:-2, 0] += kick_x_mm * 0.4 * bump[None, 2:-2]
    x0 = rod.pin(x0, s, e, h)
    _, real_w, _, _ = split_obstacles(name, float(q))
    return rod.relax(x0, h, routes.OD, real_w, iters=iters, tol=tol)


def _branch_metrics(name: str, q: float, x: np.ndarray, info: dict, L: np.ndarray) -> dict:
    _, _, outer_x, bone_x = split_obstacles(name, q)
    protr = outer_x_protrusion(x, outer_x)
    bx = bone_x_surface_gap(x, bone_x)
    pts = x[:, 2:-2]
    return {
        "residual": float(f"{info['residual']:.3e}"),
        "energy": round(float(info["energy"]), 6),
        "protrusion_past_outer_x_mm": round(protr, 4),
        "min_x_surface_mm": round(float(pts[..., 0].min() - routes.OD / 2.0), 4),
        "max_x_surface_mm": round(float(pts[..., 0].max() + routes.OD / 2.0), 4),
        "bone_x_surface_gap_mm": round(bx, 4) if bx is not None else None,
        "min_radius_mm": round(min_bend_radius(x), 3),
        "wire_to_wire_gap_mm": round(wire_to_wire_gap(x), 4),
        "length_strain": float(f"{length_strain(x, L):.3e}"),
    }


def solve_crossing(name: str, iters: int = 4000, tol: float = 1e-6) -> tuple[dict, dict[str, np.ndarray]]:
    t0 = time.monotonic()
    data = np.load(simulate.SHAPES)
    stored_ang = np.asarray(data[f"{name}.angles"], float)
    stored_nod = np.asarray(data[f"{name}.nodes"], float)
    r = routes.route(name)
    L_nom = np.array([routes.wire_length(name, r, o) for o in routes.OFFSETS], float)

    if name == "thumb_mcp":
        probe = list(THUMB_PROBE)
        sweep = list(THUMB_SWEEP)
        trim_angles = set(THUMB_TRIM_ANGLES)
    else:
        probe = list(FINGER_PROBE)
        sweep = list(FINGER_SWEEP)
        trim_angles = set(FINGER_TRIM_ANGLES)

    rev_sweep = list(reversed(sweep))

    walled_fwd = _solve_sweep(name, sweep, stored_ang, stored_nod, no_phantom=False, iters=iters, tol=tol)
    walled_rev = _solve_sweep(name, rev_sweep, stored_ang, stored_nod, no_phantom=False, iters=iters, tol=tol)
    noph_fwd = _solve_sweep(name, sweep, stored_ang, stored_nod, no_phantom=True, iters=iters, tol=tol)
    noph_rev = _solve_sweep(name, rev_sweep, stored_ang, stored_nod, no_phantom=True, iters=iters, tol=tol)

    curves_out: dict[str, np.ndarray] = {}
    per_angle = []

    for q in probe:
        xw_f, iw_f = walled_fwd[q]
        xw_r, iw_r = walled_rev[q]
        xn_f, in_f = noph_fwd[q]
        xn_r, in_r = noph_rev[q]

        # Explicit +-0.20 mm X imperfection kicks to expose both mirror-symmetric buckled equilibria
        xn_kn, in_kn = _solve_kicked(name, q, xn_r, kick_x_mm=-0.20, iters=iters, tol=tol)
        xn_kp, in_kp = _solve_kicked(name, q, xn_r, kick_x_mm=+0.20, iters=iters, tol=tol)

        candidates = {
            "noph_fwd": (xn_f, in_f),
            "noph_rev": (xn_r, in_r),
            "noph_kick_neg": (xn_kn, in_kn),
            "noph_kick_pos": (xn_kp, in_kp),
        }

        metrics_by_branch = {
            "walled_fwd": _branch_metrics(name, q, xw_f, iw_f, L_nom),
            "walled_rev": _branch_metrics(name, q, xw_r, iw_r, L_nom),
        }
        for bname, (xb, ib) in candidates.items():
            metrics_by_branch[bname] = _branch_metrics(name, q, xb, ib, L_nom)

        # Identify conservative -X branch (most outward toward covers/shells) and +X branch (toward cheek)
        cons_neg_name = min(candidates.keys(), key=lambda b: metrics_by_branch[b]["min_x_surface_mm"])
        cons_pos_name = max(candidates.keys(), key=lambda b: metrics_by_branch[b]["max_x_surface_mm"])
        cons_neg_x = candidates[cons_neg_name][0]
        cons_pos_x = candidates[cons_pos_name][0]

        hyst_walled = float(np.linalg.norm(xw_f - xw_r, axis=2).max())
        hyst_noph = float(np.linalg.norm(xn_f - xn_r, axis=2).max())
        kick_sep = float(np.linalg.norm(xn_kn - xn_kp, axis=2).max())
        shift_cons_vs_walled = float(np.linalg.norm(cons_neg_x - xw_f, axis=2).max())

        # Save key curves for Stage 2 3D solid checks
        qtag = f"{q:.2f}".replace(".", "p")
        curves_out[f"{name}__q{qtag}__walled_fwd"] = xw_f.astype(np.float64)
        curves_out[f"{name}__q{qtag}__noph_fwd"] = xn_f.astype(np.float64)
        curves_out[f"{name}__q{qtag}__noph_rev"] = xn_r.astype(np.float64)
        curves_out[f"{name}__q{qtag}__cons_neg"] = cons_neg_x.astype(np.float64)
        curves_out[f"{name}__q{qtag}__cons_pos"] = cons_pos_x.astype(np.float64)

        # +-0.10 mm trim sensitivity at critical/high angles
        trim_results = {}
        if q in trim_angles:
            for tlabel, tval in (
                ("trim_p10", np.full(routes.WIRES, +0.10)),
                ("trim_m10", np.full(routes.WIRES, -0.10)),
                ("trim_alt10", np.array([+0.10, -0.10, +0.10, -0.10])),
            ):
                L_t = L_nom + tval
                # Solve from conservative -X branch seed with slight -X bias to stay on conservative outward branch
                xt, it = _solve_kicked(name, q, cons_neg_x, kick_x_mm=-0.05, trim=tval, iters=iters, tol=tol)
                trim_results[tlabel] = _branch_metrics(name, q, xt, it, L_t)
                curves_out[f"{name}__q{qtag}__{tlabel}"] = xt.astype(np.float64)

        per_angle.append({
            "q_deg": round(q, 2),
            "hyst_walled_mm": round(hyst_walled, 4),
            "hyst_noph_mm": round(hyst_noph, 4),
            "mirror_kick_sep_mm": round(kick_sep, 4),
            "shift_cons_neg_vs_walled_mm": round(shift_cons_vs_walled, 4),
            "conservative_neg_x_branch": cons_neg_name,
            "conservative_pos_x_branch": cons_pos_name,
            "branches": metrics_by_branch,
            "trim_sensitivity_pm010": trim_results,
        })

    summary = {
        "crossing": name,
        "elapsed_s": round(time.monotonic() - t0, 2),
        "probe_angles_deg": probe,
        "max_hyst_walled_mm": max(r["hyst_walled_mm"] for r in per_angle),
        "max_hyst_noph_mm": max(r["hyst_noph_mm"] for r in per_angle),
        "max_mirror_kick_sep_mm": max(r["mirror_kick_sep_mm"] for r in per_angle),
        "max_protrusion_cons_neg_mm": max(
            r["branches"][r["conservative_neg_x_branch"]]["protrusion_past_outer_x_mm"]
            for r in per_angle
        ),
        "min_x_surface_cons_neg_mm": min(
            r["branches"][r["conservative_neg_x_branch"]]["min_x_surface_mm"]
            for r in per_angle
        ),
        "per_angle": per_angle,
    }
    return summary, curves_out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--crossings", nargs="*", default=list(MCP_CROSSINGS))
    ap.add_argument("--iters", type=int, default=4000)
    ap.add_argument("--tol", type=float, default=1e-6)
    ap.add_argument("--summary-out", type=Path, required=True)
    ap.add_argument("--curves-out", type=Path, required=True)
    args = ap.parse_args(argv)

    t0 = time.monotonic()
    q_ranges = collect_q_ranges()
    results = []
    all_curves: dict[str, np.ndarray] = {}

    for name in args.crossings:
        s, c = solve_crossing(name, iters=args.iters, tol=args.tol)
        results.append(s)
        all_curves.update(c)
        print(
            f"{name:12s} done in {s['elapsed_s']:5.1f}s | "
            f"max_protr={s['max_protrusion_cons_neg_mm']:.4f}mm "
            f"min_x={s['min_x_surface_cons_neg_mm']:.3f}mm "
            f"hyst_np={s['max_hyst_noph_mm']:.4f}mm "
            f"kick_sep={s['max_mirror_kick_sep_mm']:.4f}mm",
            flush=True,
        )

    args.curves_out.parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(args.curves_out, **all_curves)

    payload = {
        "schema": "hand20.mcp_fit.solver.v1",
        "solver_params": {
            "nodes": 44,
            "wire_od_mm": routes.OD,
            "wire_radius_mm": routes.OD / 2.0,
            "pitch_mm": routes.PITCH,
            "wire_x_mm": routes.WIRE_X,
            "outer_x_phantom_mm": routes.OUTER_X,
            "bone_x_proxy_mm": routes.BONE_X,
            "iters": args.iters,
            "tol": args.tol,
        },
        "total_elapsed_s": round(time.monotonic() - t0, 2),
        "q_ranges": q_ranges,
        "crossings": results,
    }
    args.summary_out.parent.mkdir(parents=True, exist_ok=True)
    args.summary_out.write_text(json.dumps(payload, indent=2) + "\n")
    print(f"Wrote {args.summary_out.name} and {args.curves_out.name} ({len(all_curves)} curves) in {payload['total_elapsed_s']}s")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
