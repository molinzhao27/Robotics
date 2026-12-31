"""Cold-bench comparison: open-sided floating PTFE bridge vs 5.5 mm flattened PTFE tube.

PROPOSAL ONLY — cold bench study on read-only base128 (720428e9). Does NOT modify production
CAD/wiring, does NOT widen the throat or alter poses, and is NOT an adopted part, procurement
recommendation, or hardware qualification. All aperture values are formula-only (inextensible
thin-wall stadium cross-section model).

Run from HAND20 root under ops/cap/one_thread.py:
    python -m verification.wire_guide.bridge.bridge_study --out out/bridge_study_report.json
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

import numpy as np

from slim.profile import drive_frame, frames
from slim.wiring import rod, routes

CHEEK_X = -9.500
OUTER_X = routes.OUTER_X        # -10.850
OD = routes.OD                  # 0.630
RUNNING_GAP_MM = routes.GAP     # 0.400
FINGERS = ("index", "middle", "ring", "little")
MU_CASES = (0.05, 0.15, 0.30)   # PTFE/PTFE, PTFE/PVC, aged/contaminated
PI_HALF = math.pi / 2.0


# ---------------------------------------------------------------------------
# 1. Exact flattened-tube aperture math (formula-only, inextensible stadium)
# ---------------------------------------------------------------------------

def flattened_tube_aperture(round_id_mm: float, wall_mm: float = 0.05,
                            target_outer_thick_mm: float = 0.77,
                            wire_od_mm: float = OD) -> dict:
    """Exact stadium (obround) aperture of a round thin-wall tube flattened to target_outer_thick_mm.

    Assumes inextensible inner perimeter P_i = pi * D_i forming two flat parallel walls of width
    W_flat joined by semicircular end-caps of inner radius r_i = H_i / 2 where H_i = H_o - 2*t_w.
    Formula-only: ignores wall creasing, spring-back, and ovalization.
    """
    h_i = target_outer_thick_mm - 2.0 * wall_mm
    if h_i <= 0.0:
        raise ValueError("Inner height must be positive")
    r_i = h_i / 2.0
    ease_x = (h_i - wire_od_mm) / 2.0
    p_i = math.pi * round_id_mm
    layflat_in = PI_HALF * round_id_mm
    layflat_out = PI_HALF * (round_id_mm + 2.0 * wall_mm)
    w_flat = max(0.0, (p_i - math.pi * h_i) / 2.0)
    w_in_total = w_flat + h_i
    w_out_total = w_in_total + 2.0 * wall_mm
    width_loss_vs_layflat = layflat_in - w_in_total  # exact: (pi/2 - 1) * H_i
    # Usable width for round wire of diameter wire_od_mm:
    # - at mid-plane (dx = 0): wire center can reach W_flat/2 + max(0, r_i - r_w)
    #   so wire outer edge reaches W_flat/2 + r_i = W_in_total/2 (if r_i >= r_w)
    # - at worst-case X-rattle (|dx| = ease_x): wire center limited to W_flat/2 -> span W_flat + OD
    w_usable_midplane = w_in_total if r_i >= wire_od_mm / 2.0 else 0.0
    w_usable_full_height = (w_flat + wire_od_mm) if r_i >= wire_od_mm / 2.0 else 0.0
    area_in = w_flat * h_i + math.pi * r_i * r_i
    area_round = math.pi * (round_id_mm / 2.0) ** 2
    area_4wires = 4.0 * math.pi * (wire_od_mm / 2.0) ** 2
    return {
        "round_id_mm": round(round_id_mm, 3),
        "wall_mm": round(wall_mm, 4),
        "outer_thick_mm": round(target_outer_thick_mm, 4),
        "inner_thick_mm": round(h_i, 4),
        "inner_edge_radius_mm": round(r_i, 4),
        "x_ease_per_side_mm": round(ease_x, 4),
        "inner_circumference_mm": round(p_i, 3),
        "math_layflat_in_mm": round(layflat_in, 3),
        "math_layflat_out_mm": round(layflat_out, 3),
        "flat_wall_width_mm": round(w_flat, 3),
        "actual_w_in_mm": round(w_in_total, 3),
        "actual_w_out_mm": round(w_out_total, 3),
        "width_loss_vs_layflat_mm": round(width_loss_vs_layflat, 3),
        "usable_w_midplane_mm": round(w_usable_midplane, 3),
        "usable_w_full_height_mm": round(w_usable_full_height, 3),
        "inner_area_mm2": round(area_in, 3),
        "round_area_mm2": round(area_round, 3),
        "four_wire_fill_ratio": round(area_4wires / max(area_in, 1e-9), 3),
    }


def round_id_for_actual_w_out(w_out_target_mm: float, wall_mm: float = 0.05,
                              target_outer_thick_mm: float = 0.77) -> float:
    """Inverse formula: round ID needed to achieve exact actual_w_out_mm at target_outer_thick_mm."""
    h_i = target_outer_thick_mm - 2.0 * wall_mm
    w_in_target = w_out_target_mm - 2.0 * wall_mm
    return (w_in_target + (PI_HALF - 1.0) * h_i) / PI_HALF


def aperture_table() -> dict:
    """Formula-only aperture comparison table + dimensional tolerance stack."""
    id_for_550_out = round_id_for_actual_w_out(5.50, wall_mm=0.05, target_outer_thick_mm=0.77)
    id_for_550_layflat = 5.50 / PI_HALF
    rows = [
        ("nom_layflat_4.50mm", flattened_tube_aperture(4.50 / PI_HALF)),
        ("nom_layflat_5.50mm_actual_5.22out", flattened_tube_aperture(id_for_550_layflat)),
        ("target_actual_5.50out_needs_5.78layflat", flattened_tube_aperture(id_for_550_out)),
        ("round_id_4.00mm_layflat_6.28mm", flattened_tube_aperture(4.00)),
        ("round_id_4.50mm_layflat_7.07mm", flattened_tube_aperture(4.50)),
    ]
    # Realistic dimensional tolerance stack (formula-only):
    # - Thin-wall extruded PTFE tube: ID +-0.15 mm, wall 0.05 +-0.015 mm
    # - Skived PTFE tape / folded bridge: thickness 0.05 +-0.008 mm, cut width +-0.25 mm
    tol_tube_worst_tight = flattened_tube_aperture(id_for_550_out - 0.15, wall_mm=0.065,
                                                   target_outer_thick_mm=0.77 + 0.03)
    tol_tube_worst_loose = flattened_tube_aperture(id_for_550_out + 0.15, wall_mm=0.035,
                                                   target_outer_thick_mm=0.77 - 0.03)
    return {
        "note": "FORMULA-ONLY (inextensible thin-wall stadium model; no physical ovalization/creasing tested)",
        "cases": {k: v for k, v in rows},
        "tolerance_stack_formula_only": {
            "extruded_ptfe_tube_id_tol_mm": 0.15,
            "extruded_ptfe_tube_wall_tol_mm": 0.015,
            "tube_550out_tight_corner": tol_tube_worst_tight,
            "tube_550out_loose_corner": tol_tube_worst_loose,
            "folded_ptfe_tape_wall_tol_mm": 0.008,
            "folded_ptfe_bridge_width_tol_mm": 0.25,
            "bridge_x_thickness_range_mm": [round(OD + 2 * 0.02 + 2 * 0.042, 3),
                                            round(OD + 2 * 0.02 + 2 * 0.058, 3)],
            "tube_x_thickness_range_mm": [round(OD + 2 * 0.02 + 2 * 0.035, 3),
                                          round(OD + 2 * 0.02 + 2 * 0.065, 3)],
        },
    }


# ---------------------------------------------------------------------------
# 2. Floating guide solver (closed tube vs open-sided bridge + side-escape)
# ---------------------------------------------------------------------------

def _lateral_axes(x: np.ndarray) -> np.ndarray:
    """Local lateral Y-Z unit vectors perpendicular to ribbon tangent, oriented wire 0 -> wire 3."""
    center = x.mean(axis=0)
    tang = np.gradient(center, axis=0)
    tang[:, 0] = 0.0
    tang /= np.maximum(np.linalg.norm(tang, axis=1, keepdims=True), 1e-9)
    lat = np.stack([np.zeros(len(tang)), -tang[:, 2], tang[:, 1]], axis=1)
    span03 = x[-1] - x[0]
    flip = (lat * span03).sum(axis=1) < 0
    lat[flip] *= -1.0
    return lat


def _tilt_tangent(t: np.ndarray, tilt_x_deg: float) -> np.ndarray:
    if abs(tilt_x_deg) < 1e-9:
        return t
    a = math.radians(tilt_x_deg)
    t2 = np.array([math.sin(a), t[1] * math.cos(a), t[2] * math.cos(a)], dtype=float)
    return t2 / np.linalg.norm(t2)


def relax_guide(x: np.ndarray, step: np.ndarray, diameter: float, walls,
                guide_mode: str,
                sleeve_nodes: tuple[int, ...],
                end_nodes: tuple[int, ...] = (),
                w_in_mm: float | None = None,
                w_bridge_mm: float | None = None,
                w_end_mm: float | None = None,
                ease_x_mm: float = 0.02,
                wall_mm: float = 0.05,
                k_x: float = 200.0,
                k_lat: float = 250.0,
                iters: int = 260,
                tol: float = 1e-4):
    """Zero-sum floating guide relaxation for closed tube OR open-sided PTFE bridge.

    guide_mode:
      - 'bare': no guide (wall_mm ignored)
      - 'closed_tube': X-coplanarity + lateral wall |s_w| <= (w_in_mm - OD)/2 on all sleeve_nodes
      - 'open_bridge': X-coplanarity on sleeve_nodes ONLY for wires inside |s_w| + OD/2 <= w_bridge_mm/2
                       (if a wire escapes out the open side, it loses X-confinement and flags side_escape!),
                       zero lateral wall force on mid-span, optional short end-retainer collars on end_nodes
                       with inner width w_end_mm.
    """
    x = np.array(x, float)
    W, N, _ = x.shape
    h = np.asarray(step, float)
    eff_r = diameter / 2.0 + (wall_mm if guide_mode != "bare" else 0.0)
    end_set = set(end_nodes)
    mid_nodes = tuple(i for i in sleeve_nodes if i not in end_set)

    half_lat_closed = None if (guide_mode != "closed_tube" or w_in_mm is None) else max(0.0, (w_in_mm - diameter) / 2.0)
    half_lat_end = None if (guide_mode != "open_bridge" or w_end_mm is None) else max(0.0, (w_end_mm - diameter) / 2.0)
    half_bridge = None if (guide_mode != "open_bridge" or w_bridge_mm is None) else max(0.0, (w_bridge_mm - diameter) / 2.0)

    def assemble(xk):
        E, g_flat, A = rod._assemble(xk[None], h[None], diameter, walls)
        E_val = float(E[0])
        g = g_flat[0].reshape(W, N - 4, 3).copy()
        H = A[0].reshape(W, N - 4, 3, W, N - 4, 3).copy()
        if guide_mode == "bare" or not sleeve_nodes:
            m = W * (N - 4) * 3
            return E_val, g.reshape(m), H.reshape(m, m)

        lat_axes = _lateral_axes(xk)
        for idx in sleeve_nodes:
            ii = idx - 2
            if not (0 <= ii < N - 4):
                continue
            u = lat_axes[idx]
            pts = xk[:, idx, :]
            cbar = pts.mean(axis=0)
            s = (pts - cbar) @ u

            # Determine which wires are captured inside the guide at this node
            if guide_mode == "open_bridge" and half_bridge is not None and idx not in end_set:
                captured = np.abs(s) <= half_bridge + 1e-6
            else:
                captured = np.ones(W, dtype=bool)

            # 1. Floating X-coplanarity on captured wires (zero net force!)
            cap_idx = np.flatnonzero(captured)
            if len(cap_idx) >= 2:
                xs = xk[cap_idx, idx, 0]
                xbar = xs.mean()
                dx = xs - xbar
                ex = np.sign(dx) * np.maximum(np.abs(dx) - ease_x_mm, 0.0)
                act = np.abs(dx) > ease_x_mm
                if act.any():
                    E_val += 0.5 * k_x * float((ex * ex).sum())
                    fx = k_x * ex
                    fx_zero = fx - fx.mean()
                    g[cap_idx, ii, 0] += fx_zero
                    n_cap = len(cap_idx)
                    for ia, a in enumerate(cap_idx):
                        if not act[ia]:
                            continue
                        for ib, b in enumerate(cap_idx):
                            dab = (1.0 if ia == ib else 0.0) - 1.0 / n_cap
                            for ic, c in enumerate(cap_idx):
                                dac = (1.0 if ia == ic else 0.0) - 1.0 / n_cap
                                H[b, ii, 0, c, ii, 0] += k_x * dab * dac

            # 2. Lateral wall confinement (closed tube along all sleeve_nodes; open bridge ONLY on end_nodes)
            hl = half_lat_closed if guide_mode == "closed_tube" else (half_lat_end if idx in end_set else None)
            if hl is not None:
                over = np.sign(s) * np.maximum(np.abs(s) - hl, 0.0)
                act_l = np.abs(s) > hl
                if act_l.any():
                    E_val += 0.5 * k_lat * float((over * over).sum())
                    fl = k_lat * over
                    fl_zero = fl - fl.mean()
                    g[:, ii, :] += fl_zero[:, None] * u[None, :]
                    uu = np.outer(u, u)
                    for a in range(W):
                        if not act_l[a]:
                            continue
                        for b in range(W):
                            dab = (1.0 if a == b else 0.0) - 1.0 / W
                            for c in range(W):
                                dac = (1.0 if a == c else 0.0) - 1.0 / W
                                H[b, ii, :, c, ii, :] += (k_lat * dab * dac) * uu

            # 3. Real 3D guide wall thickness against physical walls (CHEEK_X, OUTER_X)
            if wall_mm > 0.0 and len(cap_idx) > 0:
                for wall in walls:
                    if not isinstance(wall, rod.Wall):
                        continue
                    gap, nn = wall.gap(xk[cap_idx, idx, :])
                    r_extra = np.minimum(gap - eff_r, 0.0)
                    act_w = r_extra < 0.0
                    if act_w.any():
                        E_val += 0.5 * rod.CONTACT * float((r_extra * r_extra).sum())
                        for k_local in np.flatnonzero(act_w):
                            a = cap_idx[k_local]
                            g[a, ii, :] += rod.CONTACT * r_extra[k_local] * nn[k_local]
                            H[a, ii, :, a, ii, :] += rod.CONTACT * np.outer(nn[k_local], nn[k_local])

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

    # Diagnostics
    lat_axes = _lateral_axes(x)
    sum_f_lat, sum_f_x = 0.0, 0.0
    max_lat_span, max_end_span = 0.0, 0.0
    min_side_margin = 999.0
    side_escape = False
    crossover = False

    for idx in sleeve_nodes:
        u = lat_axes[idx]
        pts = x[:, idx, :]
        s = (pts - pts.mean(axis=0)) @ u
        span = float(s.max() - s.min()) + diameter
        max_lat_span = max(max_lat_span, span)
        if idx in end_set:
            max_end_span = max(max_end_span, span)
        if not (s[0] < s[1] < s[2] < s[3]):
            crossover = True

        if guide_mode == "open_bridge" and half_bridge is not None and idx in mid_nodes:
            margin = float(half_bridge - np.abs(s).max())
            min_side_margin = min(min_side_margin, margin)
            if margin < 0.0:
                side_escape = True
            captured = np.abs(s) <= half_bridge + 1e-6
        else:
            captured = np.ones(W, dtype=bool)

        cap_idx = np.flatnonzero(captured)
        if guide_mode != "bare" and len(cap_idx) >= 2:
            xs = x[cap_idx, idx, 0]
            ex = np.maximum(np.abs(xs - xs.mean()) - ease_x_mm, 0.0)
            sum_f_x += float(k_x * ex.sum())

        hl = half_lat_closed if guide_mode == "closed_tube" else (half_lat_end if idx in end_set else None)
        if hl is not None:
            el = np.maximum(np.abs(s) - hl, 0.0)
            sum_f_lat += float(k_lat * el.sum())

    ww_gap = float(rod.spacing(x) - diameter)
    r_min = float(1.0 / np.linalg.norm(rod.curvature(x), axis=2).max())
    n_total = sum_f_lat + sum_f_x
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
        "side_escape_detected": bool(side_escape),
        "min_side_margin_mm": round(min_side_margin, 3) if min_side_margin < 900.0 else None,
        "max_lat_span_mm": round(max_lat_span, 3),
        "max_end_span_mm": round(max_end_span, 3) if end_nodes else None,
        "sum_f_lat_EI_mm2": round(sum_f_lat, 4),
        "sum_f_x_EI_mm2": round(sum_f_x, 4),
        "min_R_mm": round(r_min, 2),
        "insulation_strain_pct": round(100.0 * (diameter / 2.0) / r_min, 2),
        "friction_bounds": friction_bounds,
    }


def _route_endpoints(joint: str, q_deg: float, r_mod: routes.Route, anchor_dx: float, tilt_x_deg: float):
    s = [(p + np.array([anchor_dx, 0.0, 0.0]), _tilt_tangent(t, tilt_x_deg))
         for p, t in routes.start_strip(r_mod)]
    e = [(p + np.array([anchor_dx, 0.0, 0.0]), _tilt_tangent(t, -tilt_x_deg))
         for p, t in routes.ends(joint, float(q_deg), r_mod)]
    return s, e


_SEED_CACHE: dict = {}


def _cached_center_seed(joint: str, q_deg: float, d_slack_mm: float, anchor_dx_mm: float,
                        tilt_x_deg: float, nodes: int):
    key = (joint, float(q_deg), round(d_slack_mm, 4), round(anchor_dx_mm, 4), round(tilt_x_deg, 4), nodes)
    if key in _SEED_CACHE:
        L0, c0 = _SEED_CACHE[key]
        return L0, c0.copy()
    r = routes.route(joint)
    r_mod = routes.Route(r.exit, r.back, r.side, r.y, r.z, r.enter, r.slack + d_slack_mm, r.skew)
    L0, _ = routes.solve_single(joint, r_mod, 0.0, nodes, step=1e3)
    s0 = [(p + np.array([anchor_dx_mm, 0.0, 0.0]), _tilt_tangent(t, tilt_x_deg))
          for p, t in routes.start_strip(r_mod, [0.0])]
    e0 = [(p + np.array([anchor_dx_mm, 0.0, 0.0]), _tilt_tangent(t, -tilt_x_deg))
          for p, t in routes.ends(joint, float(q_deg), r_mod, [0.0])]
    c0 = rod.seed(s0[0], e0[0], L0, nodes)[None]
    h0 = np.array([L0 / (nodes - 1)])
    c0, _ = rod.relax(rod.pin(c0, s0, e0, h0), h0, OD, routes.obstacles(joint, float(q_deg)), 120, 1e-4)
    _SEED_CACHE[key] = (L0, c0.copy())
    return L0, c0


def evaluate_sweep(joint: str, angles_deg: tuple[float, ...], trim,
                   guide_mode: str,
                   w_in_mm: float | None = None,
                   w_bridge_mm: float | None = None,
                   w_end_mm: float | None = None,
                   d_slack_mm: float = 0.0,
                   anchor_dx_mm: float = 0.0,
                   tilt_x_deg: float = 0.0,
                   ease_x_mm: float = 0.02,
                   wall_mm: float = 0.05,
                   kick_amp: float = 0.20,
                   nodes: int = 32,
                   warm_start: bool = False):
    """Evaluate a sequence of MCP angles (forward or reverse) for one guide & fixture setting."""
    orig_bx = routes.BONE_X
    routes.BONE_X = CHEEK_X
    try:
        r = routes.route(joint)
        r_mod = routes.Route(r.exit, r.back, r.side, r.y, r.z, r.enter, r.slack + d_slack_mm, r.skew)
        L = np.array([routes.wire_length(joint, r_mod, o) for o in routes.OFFSETS]) + np.asarray(trim, float)
        h = L / (nodes - 1)
        i0, i1 = int(round(0.15 * (nodes - 1))), int(round(0.85 * (nodes - 1)))
        snodes = tuple(range(i0, i1 + 1)) if guide_mode != "bare" else ()
        enodes = (i0, i0 + 1, i1 - 1, i1) if guide_mode == "open_bridge" else ()

        results = {}
        shapes = {}
        prev_x, prev_q = None, None
        for q_deg in angles_deg:
            s, e = _route_endpoints(joint, q_deg, r_mod, anchor_dx_mm, tilt_x_deg)
            if warm_start and prev_x is not None:
                x0 = routes.carry(prev_x, joint, prev_q, q_deg)
            else:
                _, c0 = _cached_center_seed(joint, q_deg, d_slack_mm, anchor_dx_mm, tilt_x_deg, nodes)
                x0, _ = routes.nest(c0[0], s, e)
                for w in range(routes.WIRES):
                    u = np.r_[0, np.linalg.norm(np.diff(x0[w], axis=0), axis=1).cumsum()]
                    g = np.linspace(0, u[-1], nodes)
                    x0[w] = np.stack([np.interp(g, u, x0[w][:, k]) for k in range(3)], 1)
            if kick_amp > 0.0:
                bump = np.sin(np.linspace(0.0, math.pi, nodes))
                x0[:, 2:-2, 0] += kick_amp * bump[None, 2:-2]
            x0 = rod.pin(x0, s, e, h)
            x, info = relax_guide(
                x0, h, OD, routes.obstacles(joint, float(q_deg)),
                guide_mode=guide_mode, sleeve_nodes=snodes, end_nodes=enodes,
                w_in_mm=w_in_mm, w_bridge_mm=w_bridge_mm, w_end_mm=w_end_mm,
                ease_x_mm=ease_x_mm, wall_mm=wall_mm,
            )
            prev_x, prev_q = x.copy(), float(q_deg)
            shapes[float(q_deg)] = x
            tw = wall_mm if guide_mode != "bare" else 0.0
            wire_gap = CHEEK_X - float(x[:, 2:-2, 0].max() + OD / 2.0)
            sleeve_gap = min((CHEEK_X - float(x[:, idx, 0].max() + OD / 2.0 + tw) for idx in snodes), default=wire_gap)
            eff_gap = min(wire_gap, sleeve_gap)
            outer_gap = float(x[:, 2:-2, 0].min() - OD / 2.0 - tw) - OUTER_X
            cans = [w for w in routes.obstacles(joint, float(q_deg)) if isinstance(w, rod.Can)]
            boss_gap = min(float(c.gap(x[:, 2:-2].reshape(-1, 3))[0].min() - OD / 2.0 - tw) for c in cans)
            passed = (
                eff_gap >= RUNNING_GAP_MM - 1e-4
                and outer_gap >= -0.02
                and not info["crossover_detected"]
                and not info["side_escape_detected"]
                and info["min_wire_wire_gap_mm"] >= -0.02
                and info["min_R_mm"] >= 6.0
            )
            results[str(int(q_deg))] = {
                "eff_cheek_gap_mm": round(eff_gap, 4),
                "outer_lane_gap_mm": round(outer_gap, 4),
                "boss_can_gap_mm": round(boss_gap, 4),
                "passes_all": bool(passed),
                **info,
            }
        return shapes, results
    finally:
        routes.BONE_X = orig_bx


# ---------------------------------------------------------------------------
# 3. 3D base128 Plate signed clearance check (from cached triangle mesh)
# ---------------------------------------------------------------------------

def _point_triangle_min_dist(pts: np.ndarray, V: np.ndarray, F: np.ndarray) -> float:
    """Exact minimum Euclidean distance from point cloud pts (M,3) to triangle mesh (V,F)."""
    # Fast vectorized vertex+centroid + exact triangle projection on nearest candidates
    A = V[F[:, 0]]
    B = V[F[:, 1]]
    C = V[F[:, 2]]
    centroids = (A + B + C) / 3.0
    ab = B - A
    ac = C - A
    tri_rad = np.maximum(np.linalg.norm(A - centroids, axis=1),
                         np.maximum(np.linalg.norm(B - centroids, axis=1),
                                    np.linalg.norm(C - centroids, axis=1)))
    best = float("inf")
    for p in pts:
        # Lower bound filter via triangle bounding sphere
        d_c = np.linalg.norm(centroids - p, axis=1)
        cand = np.flatnonzero(d_c - tri_rad < best)
        if len(cand) == 0:
            continue
        # Project p onto each candidate triangle (Ericson closest-point-on-triangle)
        for ti in cand:
            a, b, c = A[ti], B[ti], C[ti]
            ab_i, ac_i = ab[ti], ac[ti]
            ap = p - a
            d1 = float(np.dot(ab_i, ap))
            d2 = float(np.dot(ac_i, ap))
            if d1 <= 0.0 and d2 <= 0.0:
                q = a
            else:
                bp = p - b
                d3 = float(np.dot(ab_i, bp))
                d4 = float(np.dot(ac_i, bp))
                if d3 >= 0.0 and d4 <= d3:
                    q = b
                else:
                    vc = d1 * d4 - d3 * d2
                    if vc <= 0.0 and d1 >= 0.0 and d3 <= 0.0:
                        q = a + (d1 / (d1 - d3)) * ab_i
                    else:
                        cp = p - c
                        d5 = float(np.dot(ab_i, cp))
                        d6 = float(np.dot(ac_i, cp))
                        if d6 >= 0.0 and d5 <= d6:
                            q = c
                        else:
                            vb = d5 * d2 - d1 * d6
                            if vb <= 0.0 and d2 >= 0.0 and d6 <= 0.0:
                                q = a + (d2 / (d2 - d6)) * ac_i
                            else:
                                va = d3 * d6 - d5 * d4
                                if va <= 0.0 and (d4 - d3) >= 0.0 and (d5 - d6) >= 0.0:
                                    q = b + ((d4 - d3) / ((d4 - d3) + (d5 - d6))) * (c - b)
                                else:
                                    denom = 1.0 / (va + vb + vc)
                                    q = a + ab_i * (vb * denom) + ac_i * (vc * denom)
            dist = float(np.linalg.norm(p - q))
            if dist < best:
                best = dist
    return best


def plate_clearance_3d(mesh_npz: Path, joint: str, shapes: dict[float, np.ndarray],
                       guide_width_mm: float, wall_mm: float = 0.05) -> dict:
    """3D clearance from guide outer envelope (full width across Y-Z, thickness OD+2*ease+2*wall) to base128 Plate.

    Properly applies proximal-link rotation frames({joint: q})[joint] @ inv(frames({joint: 0})[joint])
    to plate_{joint}_back/clamp while keeping plate_{finger}_spread_cap fixed on the spread yoke.
    """
    data = np.load(mesh_npz)
    part_names = sorted({k[:-3] for k in data.files if k.endswith("__V")})
    T_drive = drive_frame(joint, {joint: 0.0})
    T_prox_0 = frames({joint: 0.0})[joint]
    out = {}
    for q_deg, x in shapes.items():
        N = x.shape[1]
        i0, i1 = int(round(0.15 * (N - 1))), int(round(0.85 * (N - 1)))
        lat = _lateral_axes(x)
        pts_local = []
        half_w = guide_width_mm / 2.0
        half_x = OD / 2.0 + 0.02 + wall_mm
        for idx in range(i0, i1 + 1):
            c = x[:, idx, :].mean(axis=0)
            u = lat[idx]
            for frac in (-1.0, -0.5, 0.0, 0.5, 1.0):
                for sx in (-1.0, 1.0):
                    p = c + frac * half_w * u + np.array([sx * half_x, 0.0, 0.0])
                    pts_local.append(p)
        pts_local = np.asarray(pts_local)
        pts_world = (T_drive[:3, :3] @ pts_local.T).T + T_drive[:3, 3]
        # Inverse motion of proximal link from q back to q=0 (where mesh vertices live)
        T_prox_q = frames({joint: float(q_deg)})[joint]
        T_inv_prox = T_prox_0 @ np.linalg.inv(T_prox_q)
        pts_in_prox0 = (T_inv_prox[:3, :3] @ pts_world.T).T + T_inv_prox[:3, 3]
        per_part = {}
        for pname in part_names:
            if "mcp_back" in pname or "mcp_clamp" in pname:
                d = _point_triangle_min_dist(pts_in_prox0, data[f"{pname}__V"], data[f"{pname}__F"])
                per_part[pname] = round(d, 3)
            elif "spread_cap" in pname:
                d = _point_triangle_min_dist(pts_world, data[f"{pname}__V"], data[f"{pname}__F"])
                per_part[pname] = round(d, 3)
        out[str(int(q_deg))] = per_part
    return out


# ---------------------------------------------------------------------------
# 4. Main study: train on middle_mcp ONLY -> evaluate held-out fingers/cases
# ---------------------------------------------------------------------------

def run_study(plate_middle_npz: Path | None = None) -> dict:
    # A. Exact formula-only aperture math
    ap = aperture_table()

    # B. Train sweep on middle_mcp ONLY (q=0, 80, 95; nominal & alt +-0.10; +0.20 kick)
    train_angles = (0.0, 80.0, 95.0)
    train_trims = (("nominal", np.zeros(4)), ("alt_+-0.10", 0.10 * np.array([1, -1, 1, -1])))
    w_in_550_actual = 5.40
    w_in_550_layflat = ap["cases"]["nom_layflat_5.50mm_actual_5.22out"]["actual_w_in_mm"]

    train_grid = []
    print("=== 1. TRAIN SWEEP on middle_mcp ONLY (q=0, 80, 95; nom & alt+-0.10; +0.20 kick) ===", flush=True)
    for d_slack in (0.0, 0.4, 0.8):
        for anchor_dx in (0.0, -0.08):
            for tilt_x in (0.0, -3.0):
                for arch_name, mode, win, wbr, wend in (
                    ("tube_5.50out_actual", "closed_tube", w_in_550_actual, None, None),
                    ("tube_5.50layflat_real", "closed_tube", w_in_550_layflat, None, None),
                    ("open_bridge_7.60mm", "open_bridge", None, 7.60, 5.20),
                ):
                    row = {
                        "arch": arch_name,
                        "d_slack_mm": d_slack,
                        "anchor_dx_mm": anchor_dx,
                        "tilt_x_deg": tilt_x,
                        "cases": {},
                    }
                    for tname, trim in train_trims:
                        _, res = evaluate_sweep(
                            "middle_mcp", train_angles, trim,
                            guide_mode=mode, w_in_mm=win, w_bridge_mm=wbr, w_end_mm=wend,
                            d_slack_mm=d_slack, anchor_dx_mm=anchor_dx, tilt_x_deg=tilt_x,
                        )
                        row["cases"][tname] = res
                    all_vals = [v for c in row["cases"].values() for v in c.values()]
                    row["summary"] = {
                        "min_cheek_mm": round(min(v["eff_cheek_gap_mm"] for v in all_vals), 4),
                        "min_outer_mm": round(min(v["outer_lane_gap_mm"] for v in all_vals), 4),
                        "min_ww_mm": round(min(v["min_wire_wire_gap_mm"] for v in all_vals), 4),
                        "min_R_mm": round(min(v["min_R_mm"] for v in all_vals), 2),
                        "max_lat_span_mm": round(max(v["max_lat_span_mm"] for v in all_vals), 3),
                        "max_drag015_over_Fb": round(max(v["friction_bounds"]["mu_0.15"]["drag_over_bend_scale"] for v in all_vals), 2),
                        "any_side_escape": any(v["side_escape_detected"] for v in all_vals),
                        "any_crossover": any(v["crossover_detected"] for v in all_vals),
                        "all_pass": all(v["passes_all"] for v in all_vals),
                    }
                    train_grid.append(row)
                    s = row["summary"]
                    print(f"  {arch_name:22} ds={d_slack:+.1f} dx={anchor_dx:+.2f} tilt={tilt_x:+.0f} | "
                          f"cheek={s['min_cheek_mm']:+.3f} out={s['min_outer_mm']:+.3f} R={s['min_R_mm']:5.2f} "
                          f"span={s['max_lat_span_mm']:4.2f} drag15={s['max_drag015_over_Fb']:5.2f} "
                          f"esc={str(s['any_side_escape']):5} pass={s['all_pass']}", flush=True)

    # Pick leading open_bridge and leading closed_tube strictly from middle_mcp train summary
    def rank_key(r):
        s = r["summary"]
        return (
            not s["any_side_escape"],
            not s["any_crossover"],
            s["min_R_mm"] >= 6.0,
            s["min_cheek_mm"],
            -s["max_drag015_over_Fb"],
        )

    best_bridge = max([r for r in train_grid if r["arch"] == "open_bridge_7.60mm"], key=rank_key)
    best_tube = max([r for r in train_grid if r["arch"] == "tube_5.50out_actual"], key=rank_key)
    base_tube = next(r for r in train_grid if r["arch"] == "tube_5.50out_actual"
                     and r["d_slack_mm"] == 0.0 and r["anchor_dx_mm"] == 0.0 and r["tilt_x_deg"] == 0.0)

    print(f"\nSelected from TRAIN (middle_mcp only):", flush=True)
    print(f"  Leading bridge: ds={best_bridge['d_slack_mm']:+.1f} dx={best_bridge['anchor_dx_mm']:+.2f} "
          f"tilt={best_bridge['tilt_x_deg']:+.0f} -> {best_bridge['summary']}", flush=True)
    print(f"  Leading 5.50out tube: ds={best_tube['d_slack_mm']:+.1f} dx={best_tube['anchor_dx_mm']:+.2f} "
          f"tilt={best_tube['tilt_x_deg']:+.0f} -> {best_tube['summary']}", flush=True)

    # C. Held-out validation (frozen parameters from train!)
    # Compare:
    #   1) baseline_tube_5.50out (ds=0, dx=0, tilt=0)
    #   2) tuned_tube_5.50out (best_tube params)
    #   3) tuned_open_bridge_7.60 (best_bridge params)
    #   4) ctrl_narrow_open_bridge_4.50 (negative control: must trigger side_escape!)
    eval_configs = (
        ("baseline_tube_5.50out", "closed_tube", w_in_550_actual, None, None, 0.0, 0.0, 0.0),
        ("tuned_tube_5.50out", "closed_tube", w_in_550_actual, None, None,
         best_tube["d_slack_mm"], best_tube["anchor_dx_mm"], best_tube["tilt_x_deg"]),
        ("tuned_open_bridge_7.60", "open_bridge", None, 7.60, 5.20,
         best_bridge["d_slack_mm"], best_bridge["anchor_dx_mm"], best_bridge["tilt_x_deg"]),
        ("ctrl_narrow_bridge_4.50", "open_bridge", None, 4.50, 4.50,
         best_bridge["d_slack_mm"], best_bridge["anchor_dx_mm"], best_bridge["tilt_x_deg"]),
    )

    # C1. Held-out fingers (index, ring, little) + middle full 4-pose sweep (0, 45, 80, 95)
    #     across mismatch ladder: nominal, alt+-0.05, alt+-0.10, alt+-0.20, mono+-0.10
    print("\n=== 2. HELD-OUT VALIDATION: All 4 MCPs (0, 45, 80, 95 deg) & mismatch ladder ===", flush=True)
    heldout_angles = (0.0, 45.0, 80.0, 95.0)
    mismatch_ladder = (
        ("nominal", np.zeros(4)),
        ("alt_+-0.05", 0.05 * np.array([1, -1, 1, -1])),
        ("alt_+-0.10", 0.10 * np.array([1, -1, 1, -1])),
        ("alt_+-0.20", 0.20 * np.array([1, -1, 1, -1])),
        ("mono_+-0.10", 0.10 * np.array([1.0, 1.0 / 3.0, -1.0 / 3.0, -1.0])),
    )
    heldout_fingers = {}
    plate_3d_results = {}
    for cname, mode, win, wbr, wend, ds, dx, tilt in eval_configs:
        heldout_fingers[cname] = {}
        for finger in FINGERS:
            jname = f"{finger}_mcp"
            heldout_fingers[cname][jname] = {}
            trims_to_run = mismatch_ladder if (finger == "middle" or cname != "ctrl_narrow_bridge_4.50") else mismatch_ladder[:2]
            for tname, trim in trims_to_run:
                shapes, res = evaluate_sweep(
                    jname, heldout_angles, trim,
                    guide_mode=mode, w_in_mm=win, w_bridge_mm=wbr, w_end_mm=wend,
                    d_slack_mm=ds, anchor_dx_mm=dx, tilt_x_deg=tilt,
                )
                heldout_fingers[cname][jname][tname] = res
                if plate_middle_npz is not None and plate_middle_npz.exists() and finger == "middle" and tname == "nominal":
                    gw = wbr if mode == "open_bridge" else (win + 0.10)
                    plate_3d_results[cname] = plate_clearance_3d(plate_middle_npz, jname, shapes, gw)
            # Compact print per finger (alt_+-0.05 and alt_+-0.10)
            if "alt_+-0.05" in heldout_fingers[cname][jname] and "alt_+-0.10" in heldout_fingers[cname][jname]:
                r05 = heldout_fingers[cname][jname]["alt_+-0.05"]
                r10 = heldout_fingers[cname][jname]["alt_+-0.10"]
                c05 = min(v["eff_cheek_gap_mm"] for v in r05.values())
                c10 = min(v["eff_cheek_gap_mm"] for v in r10.values())
                d10 = max(v["friction_bounds"]["mu_0.15"]["drag_over_bend_scale"] for v in r10.values())
                esc10 = any(v["side_escape_detected"] for v in r10.values())
                sp10 = max(v["max_lat_span_mm"] for v in r10.values())
                print(f"  {cname:24} {jname:10} | cheek(+-0.05)={c05:+.3f} cheek(+-0.10)={c10:+.3f} "
                      f"span={sp10:4.2f} drag15={d10:5.2f} esc={esc10}", flush=True)

    # C2. Held-out reverse curl hysteresis (95 -> 80 -> 45 -> 0 warm-started) on middle_mcp & index_mcp
    print("\n=== 3. HELD-OUT REVERSE CURL (95 -> 80 -> 45 -> 0 deg, warm-started) ===", flush=True)
    reverse_angles = (95.0, 80.0, 45.0, 0.0)
    heldout_reverse = {}
    for cname, mode, win, wbr, wend, ds, dx, tilt in eval_configs[:3]:
        heldout_reverse[cname] = {}
        for jname in ("middle_mcp", "index_mcp"):
            heldout_reverse[cname][jname] = {}
            for tname, trim in (("nominal", np.zeros(4)), ("alt_+-0.10", 0.10 * np.array([1, -1, 1, -1]))):
                _, res = evaluate_sweep(
                    jname, reverse_angles, trim,
                    guide_mode=mode, w_in_mm=win, w_bridge_mm=wbr, w_end_mm=wend,
                    d_slack_mm=ds, anchor_dx_mm=dx, tilt_x_deg=tilt, warm_start=True,
                )
                heldout_reverse[cname][jname][tname] = res
            r10 = heldout_reverse[cname][jname]["alt_+-0.10"]
            c10 = min(v["eff_cheek_gap_mm"] for v in r10.values())
            d10 = max(v["friction_bounds"]["mu_0.15"]["drag_over_bend_scale"] for v in r10.values())
            esc10 = any(v["side_escape_detected"] for v in r10.values())
            print(f"  {cname:24} {jname:10} rev(+-0.10) | min_cheek={c10:+.3f} drag15={d10:5.2f} esc={esc10}", flush=True)

    return {
        "schema": "hand20.wire_guide_bridge.v1",
        "source_commit": "720428e9",
        "status": "COLD_BENCH_PROPOSAL_ONLY_NOT_ADOPTED_NOT_QUALIFIED",
        "aperture_math_formula_only": ap,
        "train_middle_mcp_sweep": train_grid,
        "selected_from_train_only": {
            "baseline_tube_5.50out": base_tube["summary"],
            "tuned_tube_5.50out": {
                "d_slack_mm": best_tube["d_slack_mm"],
                "anchor_dx_mm": best_tube["anchor_dx_mm"],
                "tilt_x_deg": best_tube["tilt_x_deg"],
                "summary": best_tube["summary"],
            },
            "tuned_open_bridge_7.60": {
                "d_slack_mm": best_bridge["d_slack_mm"],
                "anchor_dx_mm": best_bridge["anchor_dx_mm"],
                "tilt_x_deg": best_bridge["tilt_x_deg"],
                "w_bridge_mm": 7.60,
                "w_end_mm": 5.20,
                "summary": best_bridge["summary"],
            },
        },
        "heldout_all4_fingers_and_mismatch": heldout_fingers,
        "heldout_reverse_curl": heldout_reverse,
        "plate_3d_clearances_middle_mm": plate_3d_results,
    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=None)
    parser.add_argument("--plate-middle-npz", type=Path, default=None)
    args = parser.parse_args()
    rep = run_study(plate_middle_npz=args.plate_middle_npz)
    if args.out is not None:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text(json.dumps(rep, indent=2) + "\n")
    print("Saved bridge study report.")
