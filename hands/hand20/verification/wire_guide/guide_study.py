"""Fail-closed evaluation of floating single-layer guides in the 1.35 mm Slim MCP chase.

Enforces ONLY the physical cheek (-9.500 mm) and OUTER_X (-10.850 mm), with zero
artificial wall. Accounts for 3D keeper/sleeve wall intrusion on both +X and -X faces
and tests spontaneous out-of-plane buckling via explicit imperfection kicks.

Run from the HAND20 root under ops/cap/one_thread.py:
    python -m verification.wire_guide.guide_study --out out/wire_guide_report.json
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np

from slim.wiring import rod, routes

CHEEK_X = -9.500
OUTER_X = routes.OUTER_X  # -10.850
OD = routes.OD            # 0.630
RUNNING_GAP_MM = routes.GAP  # 0.400
FINGERS = ("index", "middle", "ring", "little")
SLEEVE_FRACS = tuple(np.linspace(0.15, 0.85, 22))


def relax_with_guide(x, step, diameter, walls, guide_nodes=(), wall_mm: float = 0.0,
                     k_link: float = 200.0, iters: int = 250, tol: float = 1e-5):
    """Relax 4 wires with floating transverse X-coupling and real 3D sleeve intrusion."""
    x = np.array(x, float)
    W, N, _ = x.shape
    h = np.asarray(step, float)
    eff_r = diameter / 2.0 + wall_mm

    def assemble(xk):
        E, g_flat, A = rod._assemble(xk[None], h[None], diameter, walls)
        E_val = float(E[0])
        g = g_flat[0].reshape(W, N - 4, 3).copy()
        H = A[0].reshape(W, N - 4, 3, W, N - 4, 3).copy()
        for idx in guide_nodes:
            ii = idx - 2
            if not (0 <= ii < N - 4):
                continue
            xs = xk[:, idx, 0]
            dx = xs - xs.mean()
            E_val += 0.5 * k_link * float((dx * dx).sum())
            g[:, ii, 0] += k_link * dx
            for a in range(W):
                for b in range(W):
                    H[a, ii, 0, b, ii, 0] += k_link * ((1.0 if a == b else 0.0) - 1.0 / W)
            if wall_mm > 0.0:
                for wall in walls:
                    if not isinstance(wall, rod.Wall):
                        continue
                    gap, nn = wall.gap(xk[:, idx, :])
                    r_extra = np.minimum(gap - eff_r, 0.0)
                    active = r_extra < 0.0
                    if active.any():
                        E_val += 0.5 * rod.CONTACT * float((r_extra * r_extra).sum())
                        g[active, ii, :] += rod.CONTACT * r_extra[active, None] * nn[active]
                        for a in np.flatnonzero(active):
                            H[a, ii, :, a, ii, :] += rod.CONTACT * np.outer(nn[a], nn[a])
        m = W * (N - 4) * 3
        return E_val, g.reshape(m), H.reshape(m, m)

    mu = 1e-2
    E, g, A = assemble(x)
    one = np.eye(len(g))
    for _ in range(iters):
        if np.abs(g).max() <= tol:
            break
        dx = np.linalg.solve(A + mu * one, -g)
        dx *= min(1.0, 0.4 / max(float(np.abs(dx).max()), 1e-12))
        y = x.copy()
        y[:, 2:-2] += dx.reshape(W, N - 4, 3)
        E1, g1, A1 = assemble(y)
        if E1 <= E + 1e-12:
            x, E, g, A = y, E1, g1, A1
            mu = max(mu / 3.0, 1e-6)
        else:
            mu *= 5.0
            if mu > 1e9:
                break

    max_f = 0.0
    max_dx = 0.0
    for idx in guide_nodes:
        xs = x[:, idx, 0]
        max_f = max(max_f, float(k_link * np.abs(xs - xs.mean()).max()))
        max_dx = max(max_dx, float(xs.max() - xs.min()))
    return x, {
        "energy": E,
        "residual": float(np.abs(g).max()),
        "max_guide_force_EI_mm2": round(max_f, 4),
        "max_guide_x_spread_mm": round(max_dx, 4),
    }


def _seed_at(name: str, q0: float, trim, nodes: int):
    r = routes.route(name)
    L0, _ = routes.solve_single(name, r, 0.0, nodes, step=1e3)
    p0 = routes.start_strip(r, [0.0])[0]
    e0 = routes.ends(name, q0, r, [0.0])[0]
    c0 = rod.seed(p0, e0, L0, nodes)[None]
    h0 = np.array([L0 / (nodes - 1)])
    c0, _ = rod.relax(
        rod.pin(c0, routes.start_strip(r, [0.0]), routes.ends(name, q0, r, [0.0]), h0),
        h0, OD, routes.obstacles(name, q0), 120, 1e-4,
    )
    s, e = routes.start_strip(r), routes.ends(name, q0, r)
    x0, _ = routes.nest(c0[0], s, e)
    L = np.array([routes.wire_length(name, r, o) for o in routes.OFFSETS]) + np.asarray(trim, float)
    for w in range(routes.WIRES):
        u = np.r_[0, np.linalg.norm(np.diff(x0[w], axis=0), axis=1).cumsum()]
        g = np.linspace(0, u[-1], nodes)
        x0[w] = np.stack([np.interp(g, u, x0[w][:, k]) for k in range(3)], 1)
    return r, s, L, x0


def evaluate_kick(name: str, q: float, trim, guide_fracs=(), wall_mm: float = 0.0,
                  kick_mode: str = "whole_ribbon_+X", kick_amp: float = 0.20, nodes: int = 32):
    """Apply an explicit out-of-plane +X kick at angle q and relax against the physical cheek."""
    orig_bx = routes.BONE_X
    routes.BONE_X = CHEEK_X
    try:
        r, s, L, x0 = _seed_at(name, float(q), trim, nodes)
        h = L / (nodes - 1)
        bump = np.sin(np.linspace(0.0, np.pi, nodes))
        if kick_mode == "whole_ribbon_+X":
            x0[:, 2:-2, 0] += kick_amp * bump[None, 2:-2]
        elif kick_mode == "alt_wire_+-X":
            x0[:, 2:-2, 0] += kick_amp * np.array([1.0, -1.0, 1.0, -1.0])[:, None] * bump[None, 2:-2]
        x0 = rod.pin(x0, s, routes.ends(name, float(q), r), h)
        gnodes = tuple(int(round(f * (nodes - 1))) for f in guide_fracs)
        x, info = relax_with_guide(x0, h, OD, routes.obstacles(name, float(q)), gnodes, wall_mm=wall_mm, iters=300)
        wire_gap = CHEEK_X - float(x[:, 2:-2, 0].max() + OD / 2.0)
        guide_gap = min((CHEEK_X - float(x[:, idx, 0].max() + OD / 2.0 + wall_mm) for idx in gnodes), default=wire_gap)
        eff_gap = min(wire_gap, guide_gap)
        r_min = float(1.0 / np.linalg.norm(rod.curvature(x), axis=2).max())
        return {
            "eff_cheek_gap_mm": round(eff_gap, 4),
            "passes_040": bool(eff_gap >= RUNNING_GAP_MM - 1e-4),
            "wire_cheek_gap_mm": round(wire_gap, 4),
            "min_R_mm": round(r_min, 2),
            "insulation_strain_pct": round(100.0 * (OD / 2.0) / r_min, 2),
            "guide_F_EI_mm2": info["max_guide_force_EI_mm2"],
            "guide_x_spread_mm": info["max_guide_x_spread_mm"],
            "residual": round(info["residual"], 5),
        }
    finally:
        routes.BONE_X = orig_bx


def evaluate_sweep(name: str, trim, angles, guide_fracs=(), wall_mm: float = 0.0, nodes: int = 32):
    """Run a directed angle sweep (forward or backward) under physical cheek -9.500 only."""
    orig_bx = routes.BONE_X
    routes.BONE_X = CHEEK_X
    try:
        r, s, L, x = _seed_at(name, float(angles[0]), trim, nodes)
        h = L / (nodes - 1)
        gnodes = tuple(int(round(f * (nodes - 1))) for f in guide_fracs)
        out, last = {}, float(angles[0])
        for q in angles:
            qf = float(q)
            x = rod.pin(routes.carry(x, name, last, qf), s, routes.ends(name, qf, r), h)
            x, info = relax_with_guide(x, h, OD, routes.obstacles(name, qf), gnodes, wall_mm=wall_mm)
            wire_gap = CHEEK_X - float(x[:, 2:-2, 0].max() + OD / 2.0)
            guide_gap = min((CHEEK_X - float(x[:, idx, 0].max() + OD / 2.0 + wall_mm) for idx in gnodes), default=wire_gap)
            r_min = float(1.0 / np.linalg.norm(rod.curvature(x), axis=2).max())
            out[qf] = {
                "eff_cheek_gap_mm": round(min(wire_gap, guide_gap), 4),
                "min_R_mm": round(r_min, 2),
                "guide_F_EI_mm2": info["max_guide_force_EI_mm2"],
                "residual": round(info["residual"], 5),
            }
            last = qf
        return out
    finally:
        routes.BONE_X = orig_bx


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=None)
    args = parser.parse_args()
    concepts = {
        "unrestrained_control": ((), 0.0),
        "1_keeper_0.10mm_mid": ((0.50,), 0.10),
        "flat_sleeve_0.06mm": (SLEEVE_FRACS, 0.06),
        "flat_sleeve_0.10mm": (SLEEVE_FRACS, 0.10),
    }
    report = {"schema": "hand20.wire_guide.v1", "cheek_x_mm": CHEEK_X, "outer_x_mm": OUTER_X, "kick_checks": {}}
    for cname, (fracs, tw) in concepts.items():
        report["kick_checks"][cname] = {}
        for q in (76.0, 80.0, 95.0):
            for tname, trim in (("nominal", np.zeros(4)), ("alt_+-0.10", 0.10 * np.array([1, -1, 1, -1])),
                                ("alt_+-0.20", 0.20 * np.array([1, -1, 1, -1]))):
                report["kick_checks"][cname][f"q{int(q)}_{tname}"] = {
                    "whole_kick_+0.20": evaluate_kick("middle_mcp", q, trim, fracs, tw, "whole_ribbon_+X", 0.20),
                    "alt_kick_+-0.20": evaluate_kick("middle_mcp", q, trim, fracs, tw, "alt_wire_+-X", 0.20),
                }
    if args.out:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text(json.dumps(report, indent=2) + "\n")
    print("Completed guide_study kick checks.")
