"""Step 1: Discriminate real 3D out-of-plane roll-out mode vs solver/symmetry artifact at q=0 deg.

Tests tiny-to-moderate -X perturbations (0.01, 0.05, 0.10, 0.20 mm) on individual strands
and all-4-wire ribbons for middle_mcp, index_mcp, ring_mcp, little_mcp, thumb_mcp at q=0 deg
(and 15/30/45 deg on middle_mcp), recording:
  - Energy change dE = E(final) - E(planar)
  - Continuous relaxation path snapshots (wire-to-wire gap, obstacle gap, -X excursion)
  - Chord length, wire length, excess slack dL, and clamp tangent geometry per strand.
"""
from __future__ import annotations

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
from slim.wiring import rod, routes, simulate


def real_obstacles(name: str, q: float):
    return list(routes.obstacles(name, float(q), include_outer_x=False))


def planar_at_zero(name: str, q: float = 0.0):
    data = np.load(simulate.SHAPES)
    ang = np.asarray(data[f"{name}.angles"], float)
    nod = np.asarray(data[f"{name}.nodes"], float)
    i0 = int(np.argmin(np.abs(ang - q)))
    r = routes.route(name)
    L = np.array([routes.wire_length(name, r, o) for o in routes.OFFSETS], float)
    h = L / (nod.shape[2] - 1)
    s = routes.start_strip(r)
    e = routes.ends(name, q, r)
    x0 = rod.pin(routes.carry(nod[i0].copy(), name, float(ang[i0]), q), s, e, h)
    walls = real_obstacles(name, q)
    x_pl, info_pl = rod.relax(x0, h, routes.OD, walls, iters=4000, tol=1e-6)
    return x_pl, info_pl, h, L, s, e, walls


def trace_path(x_start: np.ndarray, h: np.ndarray, walls, chunk: int = 50, max_chunks: int = 80, tol: float = 1e-6):
    """Relax in small chunks to trace the continuous quasi-static trajectory and check intermediate clashes."""
    x = x_start.copy()
    min_w2w = float("inf")
    min_obs = float("inf")
    traj = []
    for k in range(max_chunks):
        x, info = rod.relax(x, h, routes.OD, walls, iters=chunk, tol=tol)
        w2w = float(rod.spacing(x) - routes.OD)
        pts = x[:, 2:-2].reshape(-1, 3)
        obs_g = float(min(w.gap(pts)[0].min() - routes.OD / 2.0 for w in walls))
        min_w2w = min(min_w2w, w2w)
        min_obs = min(min_obs, obs_g)
        min_x = float(pts[:, 0].min() - routes.OD / 2.0)
        traj.append((k + 1, round(float(info["energy"]), 6), round(min_x, 3), round(w2w, 4), round(obs_g, 4)))
        if info["residual"] <= tol:
            break
    return x, info, min_w2w, min_obs, traj


def main():
    t0 = time.monotonic()
    for name in ("middle_mcp", "index_mcp", "ring_mcp", "little_mcp", "thumb_mcp"):
        x_pl, info_pl, h, L, s, e, walls = planar_at_zero(name, 0.0)
        nodes = x_pl.shape[1]
        bump = np.sin(np.linspace(0.0, np.pi, nodes))
        print(f"\n=== {name} @ q=0.0° (planar E={info_pl['energy']:.6f}, res={info_pl['residual']:.1e}) ===", flush=True)
        for w in range(4):
            chord = float(np.linalg.norm(e[w][0] - s[w][0]))
            dl = float(L[w] - chord)
            # In-plane bow height in Y-Z
            c_dir = (e[w][0] - s[w][0]) / chord
            rel = x_pl[w] - s[w][0]
            perp = rel - (rel @ c_dir)[:, None] * c_dir
            bow_yz = float(np.linalg.norm(perp[:, 1:], axis=1).max())
            print(f"  wire {w}: L={L[w]:.2f} chord={chord:.2f} dL={dl:.2f} bow_YZ={bow_yz:.2f}mm", flush=True)

        # Test tiny -X perturbations on ALL 4 wires uniformly vs single outer wire 3 vs single wire 2
        for mode, w_list in [("uniform_all4", [0, 1, 2, 3]), ("wire3_only", [3]), ("wire2_only", [2])]:
            for amp in (-0.01, -0.05, -0.20):
                x0 = x_pl.copy()
                for w in w_list:
                    x0[w, 2:-2, 0] += amp * bump[2:-2]
                x0 = rod.pin(x0, s, e, h)
                xf, inf, mw2w, mobs, traj = trace_path(x0, h, walls, chunk=80, max_chunks=50)
                min_x = float(xf[:, 2:-2, 0].min() - routes.OD / 2.0)
                protr = max(0.0, routes.OUTER_X - min_x)
                dE = float(inf["energy"] - info_pl["energy"])
                moved_w = [w for w in range(4) if np.abs(xf[w, :, 0] - x_pl[w, :, 0]).max() > 0.10]
                if protr > 0.01 or amp == -0.20:
                    print(
                        f"  {mode:12s} amp={amp:+.2f} -> protr={protr:5.3f}mm (min_x={min_x:7.3f}) "
                        f"dE={dE:+.6f} res={inf['residual']:.1e} moved={moved_w} "
                        f"path_min_w2w={mw2w:+.4f} path_min_obs={mobs:+.4f} steps={len(traj)*80}",
                        flush=True,
                    )

    # Also test middle_mcp across angles 0, 15, 30, 45, 59, 72 deg with wire3 -0.05 and -0.20 kick
    print("\n=== middle_mcp angle sweep for 3D roll-out onset (uniform -0.05 / -0.20 & wire3 -0.20) ===", flush=True)
    for q in (0.0, 15.0, 30.0, 45.0, 59.0, 72.0):
        x_pl, info_pl, h, L, s, e, walls = planar_at_zero("middle_mcp", q)
        bump = np.sin(np.linspace(0.0, np.pi, x_pl.shape[1]))
        for mode, w_list, amp in [("all4_-0.05", [0, 1, 2, 3], -0.05), ("wire3_-0.20", [3], -0.20)]:
            x0 = x_pl.copy()
            for w in w_list:
                x0[w, 2:-2, 0] += amp * bump[2:-2]
            x0 = rod.pin(x0, s, e, h)
            xf, inf, mw2w, mobs, traj = trace_path(x0, h, walls, chunk=100, max_chunks=40)
            min_x = float(xf[:, 2:-2, 0].min() - routes.OD / 2.0)
            protr = max(0.0, routes.OUTER_X - min_x)
            dE = float(inf["energy"] - info_pl["energy"])
            moved_w = [w for w in range(4) if np.abs(xf[w, :, 0] - x_pl[w, :, 0]).max() > 0.10]
            print(
                f"  q={q:5.1f}° {mode:11s} -> protr={protr:5.3f}mm (min_x={min_x:7.3f}) "
                f"dE={dE:+.6f} res={inf['residual']:.1e} moved={moved_w} min_w2w={mw2w:+.4f}",
                flush=True,
            )
    print(f"\nDone in {time.monotonic() - t0:.1f}s")


if __name__ == "__main__":
    main()
