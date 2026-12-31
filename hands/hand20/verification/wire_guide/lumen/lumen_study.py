"""Lateral Y-Z lumen confinement, crossover, and friction-bound study for 4x OD 0.63 mm PTFE sleeves.

PROPOSAL ONLY — does not edit existing CAD/wiring and is NOT an adopted part or qualification.
Enforces ONLY physical cheek (-9.500 mm) and OUTER_X (-10.850 mm) plus floating X and Y-Z lumen
confinement (zero net external force from the floating tube).

Run from HAND20 root under ops/cap/one_thread.py:
    python -m verification.wire_guide.lumen.lumen_study --out out/lumen_study_report.json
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
MU_CASES = (0.05, 0.15, 0.30)  # PTFE/PTFE, PTFE/PVC, aged/contaminated


def _lateral_axes(x: np.ndarray, nodes: tuple[int, ...]):
    """Fixed local lateral Y-Z unit vectors perpendicular to ribbon tangent at sleeve nodes."""
    center = x.mean(axis=0)  # (N, 3)
    tang = np.gradient(center, axis=0)
    tang[:, 0] = 0.0  # keep strictly in Y-Z plane
    tang /= np.maximum(np.linalg.norm(tang, axis=1, keepdims=True), 1e-9)
    # Lateral vector in Y-Z: rotate tangent by 90 deg in Y-Z, oriented from wire 0 toward wire 3
    lat = np.stack([np.zeros(len(tang)), -tang[:, 2], tang[:, 1]], axis=1)
    span03 = x[-1] - x[0]
    flip = (lat * span03).sum(axis=1) < 0
    lat[flip] *= -1.0
    return lat


def relax_with_lumen(x, step, diameter, walls, sleeve_nodes=(), w_in_mm: float | None = None,
                     ease_x_mm: float = 0.02, wall_mm: float = 0.05,
                     k_x: float = 200.0, k_lat: float = 250.0, iters: int = 250, tol: float = 1e-4):
    """Relax 4 wires inside a floating flat lumen of inner width w_in_mm and height OD + 2*ease_x.

    Both X-confinement and Y-Z lateral-wall confinement are zero-sum internal forces on the
    floating sleeve (zero net external force -> zero phantom wall).
    """
    x = np.array(x, float)
    W, N, _ = x.shape
    h = np.asarray(step, float)
    eff_r = diameter / 2.0 + wall_mm
    half_lat = None if w_in_mm is None else max(0.0, (w_in_mm - diameter) / 2.0)

    def assemble(xk):
        E, g_flat, A = rod._assemble(xk[None], h[None], diameter, walls)
        E_val = float(E[0])
        g = g_flat[0].reshape(W, N - 4, 3).copy()
        H = A[0].reshape(W, N - 4, 3, W, N - 4, 3).copy()
        lat_axes = _lateral_axes(xk, sleeve_nodes) if (sleeve_nodes and half_lat is not None) else None

        for idx in sleeve_nodes:
            ii = idx - 2
            if not (0 <= ii < N - 4):
                continue
            # 1. Floating X-coplanarity (outside +-ease_x deadband)
            xs = xk[:, idx, 0]
            xbar = xs.mean()
            dx = xs - xbar
            ex = np.sign(dx) * np.maximum(np.abs(dx) - ease_x_mm, 0.0)
            active_x = np.abs(dx) > ease_x_mm
            if active_x.any():
                E_val += 0.5 * k_x * float((ex * ex).sum())
                # Zero-sum gradient: d(dx_a)/dx_b = delta_ab - 1/W
                fx = k_x * ex
                g[:, ii, 0] += fx - fx.mean()
                for a in range(W):
                    if not active_x[a]:
                        continue
                    for b in range(W):
                        dab = (1.0 if a == b else 0.0) - 1.0 / W
                        for c in range(W):
                            dac = (1.0 if a == c else 0.0) - 1.0 / W
                            H[b, ii, 0, c, ii, 0] += k_x * dab * dac

            # 2. Floating Y-Z lateral lumen confinement (|s_w| <= half_lat)
            if half_lat is not None:
                u = lat_axes[idx]  # unit vector in Y-Z
                pts = xk[:, idx, :]
                cbar = pts.mean(axis=0)
                s = (pts - cbar) @ u  # (W,)
                over = np.sign(s) * np.maximum(np.abs(s) - half_lat, 0.0)
                active_l = np.abs(s) > half_lat
                if active_l.any():
                    E_val += 0.5 * k_lat * float((over * over).sum())
                    fl = k_lat * over
                    fl_zero = fl - fl.mean()  # zero net external force!
                    g[:, ii, :] += fl_zero[:, None] * u[None, :]
                    uu = np.outer(u, u)
                    for a in range(W):
                        if not active_l[a]:
                            continue
                        for b in range(W):
                            dab = (1.0 if a == b else 0.0) - 1.0 / W
                            for c in range(W):
                                dac = (1.0 if a == c else 0.0) - 1.0 / W
                                H[b, ii, :, c, ii, :] += (k_lat * dab * dac) * uu

            # 3. Real 3D sleeve outer wall intrusion against physical walls (CHEEK_X, OUTER_X)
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
        dx *= min(1.0, 0.35 / max(float(np.abs(dx).max()), 1e-12))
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

    # Diagnostics: lateral wall load, X wall load, crossovers, wire-wire gap, lateral span
    lat_axes = _lateral_axes(x, sleeve_nodes) if sleeve_nodes else None
    sum_f_lat, sum_f_x = 0.0, 0.0
    act_lat, act_x = 0, 0
    max_lat_span = 0.0
    crossover = False
    for idx in sleeve_nodes:
        xs = x[:, idx, 0]
        ex = np.maximum(np.abs(xs - xs.mean()) - ease_x_mm, 0.0)
        act_x += int((ex > 0).sum())
        sum_f_x += float(k_x * ex.sum())
        u = lat_axes[idx]
        pts = x[:, idx, :]
        s = (pts - pts.mean(axis=0)) @ u
        max_lat_span = max(max_lat_span, float(s.max() - s.min()) + diameter)
        # Strict monotonic strand order check (0 < 1 < 2 < 3)
        if not (s[0] < s[1] < s[2] < s[3]):
            crossover = True
        if half_lat is not None:
            el = np.maximum(np.abs(s) - half_lat, 0.0)
            act_lat += int((el > 0).sum())
            sum_f_lat += float(k_lat * el.sum())

    ww_gap = float(rod.spacing(x) - diameter)
    r_min = float(1.0 / np.linalg.norm(rod.curvature(x), axis=2).max())
    n_total = sum_f_lat + sum_f_x
    # Bending restoring force scale EI/R^2 (unit EI)
    f_bend_scale = 1.0 / max(r_min * r_min, 1e-6)
    friction_bounds = {
        f"mu_{m:.2f}": {
            "drag_proxy_EI_mm2": round(m * n_total, 4),
            "drag_over_bend_scale": round((m * n_total) / f_bend_scale, 2),
        }
        for m in MU_CASES
    }
    return x, {
        "residual": round(float(np.abs(g).max()), 5),
        "min_wire_wire_gap_mm": round(ww_gap, 4),
        "crossover_detected": bool(crossover),
        "max_lat_span_mm": round(max_lat_span, 3),
        "lat_active_nodes": act_lat,
        "x_active_nodes": act_x,
        "sum_f_lat_EI_mm2": round(sum_f_lat, 4),
        "sum_f_x_EI_mm2": round(sum_f_x, 4),
        "min_R_mm": round(r_min, 2),
        "insulation_strain_pct": round(100.0 * (diameter / 2.0) / r_min, 2),
        "friction_bounds": friction_bounds,
    }


def _seed(joint: str, q_deg: float, trim, nodes: int):
    r = routes.route(joint)
    L0, _ = routes.solve_single(joint, r, 0.0, nodes, step=1e3)
    p0 = routes.start_strip(r, [0.0])[0]
    e0 = routes.ends(joint, q_deg, r, [0.0])[0]
    c0 = rod.seed(p0, e0, L0, nodes)[None]
    h0 = np.array([L0 / (nodes - 1)])
    c0, _ = rod.relax(
        rod.pin(c0, routes.start_strip(r, [0.0]), routes.ends(joint, q_deg, r, [0.0]), h0),
        h0, OD, routes.obstacles(joint, q_deg), 120, 1e-4,
    )
    s, e = routes.start_strip(r), routes.ends(joint, q_deg, r)
    x0, _ = routes.nest(c0[0], s, e)
    L = np.array([routes.wire_length(joint, r, o) for o in routes.OFFSETS]) + np.asarray(trim, float)
    for w in range(routes.WIRES):
        u = np.r_[0, np.linalg.norm(np.diff(x0[w], axis=0), axis=1).cumsum()]
        g = np.linspace(0, u[-1], nodes)
        x0[w] = np.stack([np.interp(g, u, x0[w][:, k]) for k in range(3)], 1)
    return r, s, L, x0


def evaluate_lumen_case(joint: str, q_deg: float, trim, w_in_mm: float | None,
                        wall_mm: float = 0.05, kick_amp: float = 0.20, nodes: int = 32):
    """Evaluate one kicked MCP pose inside a floating flat lumen (or bare if wall_mm=0)."""
    orig_bx = routes.BONE_X
    routes.BONE_X = CHEEK_X
    try:
        r, s, L, x0 = _seed(joint, float(q_deg), trim, nodes)
        h = L / (nodes - 1)
        if kick_amp > 0.0:
            bump = np.sin(np.linspace(0.0, np.pi, nodes))
            x0[:, 2:-2, 0] += kick_amp * bump[None, 2:-2]
        x0 = rod.pin(x0, s, routes.ends(joint, float(q_deg), r), h)
        i0, i1 = int(round(0.15 * (nodes - 1))), int(round(0.85 * (nodes - 1)))
        snodes = tuple(range(i0, i1 + 1)) if wall_mm > 0.0 else ()
        x, info = relax_with_lumen(x0, h, OD, routes.obstacles(joint, float(q_deg)),
                                   sleeve_nodes=snodes, w_in_mm=w_in_mm, wall_mm=wall_mm)
        wire_gap = CHEEK_X - float(x[:, 2:-2, 0].max() + OD / 2.0)
        sleeve_gap = min((CHEEK_X - float(x[:, idx, 0].max() + OD / 2.0 + wall_mm) for idx in snodes), default=wire_gap)
        eff_gap = min(wire_gap, sleeve_gap)
        # Signed gap to motor boss/stator cans
        cans = [w for w in routes.obstacles(joint, float(q_deg)) if isinstance(w, rod.Can)]
        boss_gap = min(float(c.gap(x[:, 2:-2].reshape(-1, 3))[0].min() - OD / 2.0 - wall_mm) for c in cans)
        passed = (eff_gap >= RUNNING_GAP_MM - 1e-4 and not info["crossover_detected"]
                  and info["min_wire_wire_gap_mm"] >= -0.02 and info["min_R_mm"] >= 6.0)
        return x, {
            "w_in_mm": w_in_mm,
            "w_out_mm": round(w_in_mm + 2 * wall_mm, 2) if w_in_mm is not None else None,
            "eff_cheek_gap_mm": round(eff_gap, 4),
            "boss_can_gap_mm": round(boss_gap, 4),
            "passes_geometry_and_no_jam": bool(passed),
            **info,
        }
    finally:
        routes.BONE_X = orig_bx


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=None)
    args = parser.parse_args()

    # Step 1: Begin middle_mcp ONLY with 2 widths (3.5, 4.5 mm out) + 5.5 mm probe + impossible thin + no-sleeve
    configs = (
        ("ctrl_no_sleeve", None, 0.0),
        ("ctrl_impossible_2.20in", 2.20, 0.05),
        ("tube_3.50out_3.40in", 3.40, 0.05),
        ("tube_4.50out_4.40in", 4.40, 0.05),
        ("tube_5.50out_5.40in", 5.40, 0.05),
    )
    mid_res = {}
    print("=== 1. middle_mcp lateral lumen study (q=80, 95 deg; nom, alt+-0.10, alt+-0.20; +0.20 kick) ===", flush=True)
    for cname, win, tw in configs:
        mid_res[cname] = {}
        for qv in (80.0, 95.0):
            for tname, trim in (("nominal", np.zeros(4)), ("alt_+-0.10", 0.10 * np.array([1, -1, 1, -1])),
                                ("alt_+-0.20", 0.20 * np.array([1, -1, 1, -1]))):
                _, res = evaluate_lumen_case("middle_mcp", qv, trim, win, wall_mm=tw, kick_amp=0.20)
                key = f"q{int(qv)}_{tname}"
                mid_res[cname][key] = res
                print(f"  {cname:22} {key:14}: cheek={res['eff_cheek_gap_mm']:+.3f} ww={res['min_wire_wire_gap_mm']:+.3f} "
                      f"xover={str(res['crossover_detected']):5} span={res['max_lat_span_mm']:.2f} "
                      f"F_lat={res['sum_f_lat_EI_mm2']:6.2f} drag015/Fb={res['friction_bounds']['mu_0.15']['drag_over_bend_scale']:6.1f} "
                      f"R={res['min_R_mm']:5.2f} pass={res['passes_geometry_and_no_jam']}", flush=True)

    # Step 2: All 4 individual MCPs at 0, 80, 95 deg for 3.50, 4.50, 5.50 mm tubes (nominal & alt+-0.10)
    print("\n=== 2. All 4 MCPs (0, 80, 95 deg; nominal & alt+-0.10; +0.20 kick) ===", flush=True)
    all4 = {}
    for cname, win, tw in (("tube_3.50out_3.40in", 3.40, 0.05), ("tube_4.50out_4.40in", 4.40, 0.05), ("tube_5.50out_5.40in", 5.40, 0.05)):
        all4[cname] = {}
        for d in FINGERS:
            jname = f"{d}_mcp"
            all4[cname][jname] = {}
            for tname, trim in (("nominal", np.zeros(4)), ("alt_+-0.10", 0.10 * np.array([1, -1, 1, -1]))):
                rows = {}
                for qv in (0.0, 80.0, 95.0):
                    _, res = evaluate_lumen_case(jname, qv, trim, win, wall_mm=tw, kick_amp=0.20)
                    rows[str(int(qv))] = res
                all4[cname][jname][tname] = rows
                w_chk = min(r["eff_cheek_gap_mm"] for r in rows.values())
                w_ww = min(r["min_wire_wire_gap_mm"] for r in rows.values())
                max_fl = max(r["sum_f_lat_EI_mm2"] for r in rows.values())
                max_dr = max(r["friction_bounds"]["mu_0.15"]["drag_over_bend_scale"] for r in rows.values())
                xov = any(r["crossover_detected"] for r in rows.values())
                print(f"  {cname:20} {jname:10} {tname:10}: min_cheek={w_chk:+.3f} min_ww={w_ww:+.3f} xover={str(xov):5} max_Flat={max_fl:6.2f} drag015/Fb={max_dr:6.1f}", flush=True)

    rep = {
        "schema": "hand20.wire_guide_lumen.v1",
        "source_commit": "720428e9",
        "status": "INDEPENDENT_PROPOSAL_NOT_ADOPTED_NOT_QUALIFIED",
        "middle_mcp_matrix_and_controls": mid_res,
        "all4_mcp_lumen_matrix": all4,
    }
    if args.out is not None:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text(json.dumps(rep, indent=2) + "\n")
    print("Saved lumen study report.")
