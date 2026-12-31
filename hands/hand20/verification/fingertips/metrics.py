"""Per-digit numerical fidelity metrology against the frozen approved target and Slim keepouts.

Computes honest, strict metrics from genuinely sliced B-rep solids and triangle meshes:
- Tip reach, axial allowance, apex Z, dorsal bias %, and osculating apex radius R_lip
- Dorsal & palmar max signed/unsigned deviations, exact Y locations, and RMS
- Dorsal plan half-width envelope and nail planform/reveal/proudness
- True 3D PETG pocket/roof wall thickness (separate from 2D medial Z-thickness)
- True 3D signed hard-tip-to-glove clearance and poke-through detection
- Printability overhang/undercut screening along +Y build direction
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any

import numpy as np

from .approved import ApprovedTarget
from .geometry import (
    DigitGeometry,
    TriangleMesh,
    check_printability,
    classify_section_loops,
    extract_envelope_yz,
    extract_plan_envelope_yx,
    measure_cover_clearance_3d,
    measure_hard_tip_wall_3d,
    slice_mesh_yz,
    slice_shape_yz,
    tessellate_shape,
)

# Strict CAD verification tolerances (mm) — never weakened
TOLERANCES: dict[str, float] = {
    "outer_medial_mm": 0.15,
    "outer_plan_mm": 0.25,
    "nail_medial_mm": 0.15,
    "reach_mm": 0.25,
    "petg_wall_min_3d_mm": 0.85,
    "glove_wall_min_3d_mm": 1.20,
}

# Aesthetic nail-width guidance (live 80-83% target, flag <78% as aesthetic finding)
NAIL_WIDTH_TARGET_PCT: tuple[float, float] = (80.0, 83.0)
NAIL_WIDTH_MIN_AESTHETIC_PCT: float = 78.0

# Substantial distal coverage guard (mm) — prevents partial/holed covers from passing
MIN_COVERAGE_SPAN_MM: float = 10.0
MAX_INTERNAL_GAP_MM: float = 0.50
MAX_LOCAL_SEAM_SLIT_WIDTH_MM: float = 0.45


def _transverse_dorsal_z_profile(
    mesh: TriangleMesh, y_station: float, half_band: float = 1.0
) -> tuple[np.ndarray, np.ndarray]:
    """Extract binned (x, z_top) dorsal profile of `mesh` near Y = y_station."""
    v = mesh.vertices
    m = (np.abs(v[:, 1] - y_station) <= half_band) & (v[:, 2] > -2.0)
    if not m.any():
        return np.zeros(0), np.zeros(0)
    pts = v[m]
    x_min, x_max = float(pts[:, 0].min()), float(pts[:, 0].max())
    if x_max - x_min < 0.3:
        return pts[:, 0], pts[:, 2]
    edges = np.arange(x_min, x_max + 0.25, 0.25)
    xs, zs = [], []
    for a, b in zip(edges[:-1], edges[1:]):
        bm = (pts[:, 0] >= a) & (pts[:, 0] <= b)
        if bm.any():
            xs.append(0.5 * (a + b))
            zs.append(float(pts[bm, 2].max()))
    return np.asarray(xs, dtype=float), np.asarray(zs, dtype=float)


def _max_false_gap_mm(y: np.ndarray, present: np.ndarray) -> float:
    """Largest contiguous missing run (mm) strictly between first and last True sample."""
    idx = np.nonzero(present)[0]
    if len(idx) < 2:
        return 0.0
    sub = present[idx[0] : idx[-1] + 1]
    sub_y = y[idx[0] : idx[-1] + 1]
    missing = ~sub
    if not missing.any():
        return 0.0
    best = 0.0
    run_start = None
    for i, is_m in enumerate(missing):
        if is_m and run_start is None:
            run_start = i
        elif not is_m and run_start is not None:
            best = max(best, float(sub_y[i] - sub_y[max(0, run_start - 1)]))
            run_start = None
    return best


def _derive_cover_domains(
    g_ext: list[np.ndarray],
    n_loops: list[np.ndarray],
    y_plan: np.ndarray,
    g_hw: np.ndarray,
    gy_min: float,
    gy_max: float,
    digit: str,
    L3_mm: float,
    thumb_pad_yz: list[np.ndarray],
) -> dict[str, Any]:
    """Geometrically derive dorsal, palmar, open-mouth fillet, and full-perimeter domains
    from actual sliced boundaries (zero hard-coded Y windows)."""
    y_fine = np.arange(max(0.0, gy_min), max(gy_min + 0.5, gy_max - 0.05), 0.05)
    g_zd, g_zp = extract_envelope_yz(g_ext, y_fine)
    if n_loops:
        n_zd, _ = extract_envelope_yz(n_loops, y_fine)
        eff_zd = np.where(np.isfinite(n_zd), np.fmax(g_zd, n_zd), g_zd)
    else:
        eff_zd = g_zd

    # Integrate actual thumb_ip_pad palmar surface when present alongside dorsal thumb shell
    used_thumb_pad = False
    eff_zp = g_zp.copy()
    if digit == "thumb" and thumb_pad_yz:
        _, pad_zp = extract_envelope_yz(thumb_pad_yz, y_fine)
        if np.isfinite(pad_zp).any():
            eff_zp = np.where(np.isfinite(pad_zp), np.fmin(eff_zp, pad_zp), eff_zp)
            used_thumb_pad = True

    has_dorsal = np.isfinite(eff_zd) & (eff_zd > 0.0)
    # Genuine palmar coverage reaches Z < -1.0 mm (distal peel-up rises > 0 near apex)
    palmar_present = bool(np.isfinite(eff_zp).any() and float(np.nanmin(eff_zp)) < -1.0)
    has_palmar = np.isfinite(eff_zp) & palmar_present

    dorsal_start_y = float(y_fine[np.nonzero(has_dorsal)[0][0]]) if has_dorsal.any() else float("nan")
    palmar_start_y = float(y_fine[np.nonzero(has_palmar)[0][0]]) if has_palmar.any() else float("nan")

    # Open-mouth palmar edge fillet detection (purely geometric: turning point to local minimum)
    palmar_fillet_end_y = palmar_start_y
    if has_palmar.any() and gy_min > 1.0:
        win = has_palmar & (y_fine >= palmar_start_y) & (y_fine <= min(palmar_start_y + 2.5, gy_max - 2.0))
        if win.sum() >= 3:
            yw = y_fine[win]
            zw = eff_zp[win]
            i_min = int(np.argmin(zw))
            # If the open lip turns upward by > 0.10 mm above the local palmar floor, mark fillet end
            if float(zw[0] - zw[i_min]) > 0.10:
                palmar_fillet_end_y = float(yw[i_min]) + 0.05
            else:
                palmar_fillet_end_y = palmar_start_y + 0.15
    elif has_palmar.any():
        palmar_fillet_end_y = max(0.25, palmar_start_y + 0.15)

    # Full-perimeter plan onset: on a scalloped open-mouth cup (gy_min > 1.0), half-width
    # ramps up from the narrow mouth lip to its peak, then tapers distally.
    fin_hw = np.isfinite(g_hw)
    if fin_hw.any():
        first_hw_i = int(np.nonzero(fin_hw)[0][0])
        peak_hw_i = int(np.nanargmax(g_hw))
        if gy_min > 1.0 and y_plan[peak_hw_i] > gy_min + 0.4 and float(g_hw[peak_hw_i] - g_hw[first_hw_i]) > 0.5:
            full_perim_start_y = float(y_plan[peak_hw_i])
        else:
            full_perim_start_y = max(0.25, gy_min + 0.15)
    else:
        full_perim_start_y = float("nan")

    # Internal gap check (strictly inside [start, gy_max - 0.25])
    in_d = y_fine <= gy_max - 0.25
    dorsal_gap = _max_false_gap_mm(y_fine[in_d], has_dorsal[in_d]) if has_dorsal.any() else float("inf")
    palmar_gap = _max_false_gap_mm(y_fine[in_d], has_palmar[in_d]) if has_palmar.any() else float("inf")

    dorsal_span = float(gy_max - dorsal_start_y) if np.isfinite(dorsal_start_y) else 0.0
    palmar_span = float(gy_max - palmar_start_y) if np.isfinite(palmar_start_y) else 0.0

    min_span = min(MIN_COVERAGE_SPAN_MM, 0.40 * L3_mm)
    issues: list[str] = []
    if not has_dorsal.any():
        issues.append("missing_dorsal_coverage")
    elif dorsal_span < min_span:
        issues.append(f"insufficient_dorsal_span ({dorsal_span:.2f} mm < {min_span:.2f} mm)")
    if not palmar_present:
        issues.append("partial_dorsal_hood_only (no palmar pad/coverage)")
    elif palmar_span < min_span:
        issues.append(f"insufficient_palmar_span ({palmar_span:.2f} mm < {min_span:.2f} mm)")
    if has_dorsal.any() and dorsal_gap > MAX_INTERNAL_GAP_MM:
        issues.append(f"dorsal_discontinuity_hole ({dorsal_gap:.2f} mm > {MAX_INTERNAL_GAP_MM:.2f} mm)")
    if palmar_present and palmar_gap > MAX_INTERNAL_GAP_MM:
        issues.append(f"palmar_discontinuity_hole ({palmar_gap:.2f} mm > {MAX_INTERNAL_GAP_MM:.2f} mm)")

    return {
        "open_mouth_cover": bool(gy_min > 1.0),
        "used_thumb_pad": used_thumb_pad,
        "dorsal_start_y_mm": round(dorsal_start_y, 3) if np.isfinite(dorsal_start_y) else None,
        "palmar_start_y_mm": round(palmar_start_y, 3) if np.isfinite(palmar_start_y) else None,
        "palmar_fillet_end_y_mm": round(palmar_fillet_end_y, 3) if np.isfinite(palmar_fillet_end_y) else None,
        "full_perimeter_start_y_mm": round(full_perim_start_y, 3) if np.isfinite(full_perim_start_y) else None,
        "missing_dorsal_open_collar_mm": (
            [round(gy_min, 3), round(dorsal_start_y, 3)]
            if np.isfinite(dorsal_start_y) and dorsal_start_y > gy_min + 0.15
            else None
        ),
        "scalloped_non_full_collar_mm": (
            [round(gy_min, 3), round(full_perim_start_y, 3)]
            if np.isfinite(full_perim_start_y) and full_perim_start_y > gy_min + 0.35
            else None
        ),
        "dorsal_span_mm": round(dorsal_span, 3),
        "palmar_span_mm": round(palmar_span, 3),
        "dorsal_max_internal_gap_mm": round(dorsal_gap, 3) if np.isfinite(dorsal_gap) else None,
        "palmar_max_internal_gap_mm": round(palmar_gap, 3) if np.isfinite(palmar_gap) else None,
        "coverage_complete": len(issues) == 0,
        "coverage_issues": issues,
    }


def _detect_nail_seat_seams(
    g_ext: list[np.ndarray],
    n_loops: list[np.ndarray],
    target: ApprovedTarget,
    ny_min: float,
    ny_max: float,
    dorsal_start_y: float,
    gy_max: float,
) -> dict[str, Any]:
    """Measure localized physical nail-seat clearance slits near ny_min and ny_max."""
    out: dict[str, Any] = {"proximal": None, "distal": None}
    for key, y_edge in (("proximal", ny_min), ("distal", ny_max)):
        lo = max(dorsal_start_y, y_edge - 0.40)
        hi = min(gy_max - 0.15, y_edge + 0.40)
        if hi <= lo + 0.04:
            continue
        ys = np.arange(lo, hi + 1e-6, 0.02)
        czd, _ = extract_envelope_yz(g_ext, ys)
        nzd, _ = extract_envelope_yz(n_loops, ys)
        comp = np.where(np.isfinite(nzd), np.fmax(czd, nzd), czd)
        rzd, _ = target.eval_outer(ys)
        rzn = target.eval_nail(ys)
        ref = np.where(np.isfinite(rzn), rzn, rzd)
        diff = comp - ref
        slit = np.isfinite(diff) & (diff < -TOLERANCES["outer_medial_mm"])
        if slit.any():
            sy = ys[slit]
            sd = diff[slit]
            i_w = int(np.argmin(sd))
            width = float(sy[-1] - sy[0]) + 0.02
            out[key] = {
                "y_range_mm": [round(float(sy[0]), 3), round(float(sy[-1]), 3)],
                "width_mm": round(width, 3),
                "depth_mm": round(float(sd[i_w]), 4),
                "at_y_mm": round(float(sy[i_w]), 3),
                "is_narrow_slit": width <= MAX_LOCAL_SEAM_SLIT_WIDTH_MM,
            }
    return out

SECTION_3D_CAVEAT = (
    "2D medial (X=0) and screw-plane sections show planar intersections only and DO NOT "
    "prove full 3D clearance; off-plane pocket chamfers, corners, and lateral cover walls "
    "are audited separately by true 3D Euclidean distance."
)


def _r_lip_from_envelope(y: np.ndarray, zd: np.ndarray, zp: np.ndarray, y_max: float) -> float:
    """Estimate osculating apex radius R_lip from actual exterior envelope near y_max.

    Near a smooth vertical-tangent apex, half-depth dz(y) ~ sqrt(2 * R_lip * (y_max - y)),
    so R_lip = dz(y)^2 / (2 * (y_max - y)). Uses median over [y_max - 1.0, y_max - 0.12].
    """
    valid = np.isfinite(zd) & np.isfinite(zp) & (y >= y_max - 1.0) & (y <= y_max - 0.12)
    if valid.sum() < 2:
        return float("nan")
    dy = y_max - y[valid]
    dz_half = 0.5 * (zd[valid] - zp[valid])
    r_est = (dz_half ** 2) / (2.0 * dy)
    r_est = r_est[np.isfinite(r_est) & (r_est > 0.0)]
    if len(r_est) == 0:
        return float("nan")
    return float(np.median(r_est))


def _apex_from_loops(loops: list[np.ndarray]) -> tuple[float, float]:
    """Return (y_max, z_at_y_max) from actual exterior 2D (Y, Z) polylines."""
    if not loops:
        return float("nan"), float("nan")
    pts = np.vstack(loops)
    y_max = float(pts[:, 0].max())
    near = pts[pts[:, 0] >= y_max - 0.08]
    z_apex = float(0.5 * (near[:, 1].max() + near[:, 1].min()))
    return y_max, z_apex


def _deviation_stats(
    y: np.ndarray, actual: np.ndarray, target: np.ndarray
) -> dict[str, Any]:
    """Compute signed/unsigned max deviation, location Y, and RMS over finite overlap."""
    m = np.isfinite(actual) & np.isfinite(target)
    if not m.any():
        return {
            "samples": 0,
            "max_abs_mm": None,
            "max_signed_mm": None,
            "max_at_y_mm": None,
            "rms_mm": None,
            "mean_signed_mm": None,
        }
    diff = actual[m] - target[m]
    yv = y[m]
    i_max = int(np.argmax(np.abs(diff)))
    return {
        "samples": int(m.sum()),
        "max_abs_mm": round(float(np.abs(diff[i_max])), 4),
        "max_signed_mm": round(float(diff[i_max]), 4),
        "max_at_y_mm": round(float(yv[i_max]), 3),
        "rms_mm": round(float(np.sqrt(np.mean(diff ** 2))), 4),
        "mean_signed_mm": round(float(np.mean(diff)), 4),
    }


def _screw_x_centroid(shape: Any) -> float:
    bb = shape.BoundingBox(0.05)
    return 0.5 * (float(bb.xmin) + float(bb.xmax))


@dataclass
class DigitTraces:
    """Actual sliced 2D polylines and envelopes for SVG plotting (zero schematic curves)."""

    hard_exterior_yz: list[np.ndarray] = field(default_factory=list)
    hard_interior_yz: list[np.ndarray] = field(default_factory=list)
    tongue_yz: list[np.ndarray] = field(default_factory=list)
    screw_yz: list[tuple[float, list[np.ndarray]]] = field(default_factory=list)
    thumb_pad_yz: list[np.ndarray] = field(default_factory=list)
    glove_exterior_yz: list[np.ndarray] = field(default_factory=list)
    glove_interior_yz: list[np.ndarray] = field(default_factory=list)
    nail_yz: np.ndarray = field(default_factory=lambda: np.zeros((0, 2), float))
    nail_section_yz: list[np.ndarray] = field(default_factory=list)
    # Plan view (Y, X_min, X_max)
    plan_y: np.ndarray = field(default_factory=lambda: np.zeros(0, float))
    hard_plan_xmin: np.ndarray = field(default_factory=lambda: np.zeros(0, float))
    hard_plan_xmax: np.ndarray = field(default_factory=lambda: np.zeros(0, float))
    glove_plan_xmin: np.ndarray = field(default_factory=lambda: np.zeros(0, float))
    glove_plan_xmax: np.ndarray = field(default_factory=lambda: np.zeros(0, float))
    nail_plan_y: np.ndarray = field(default_factory=lambda: np.zeros(0, float))
    nail_plan_xmin: np.ndarray = field(default_factory=lambda: np.zeros(0, float))
    nail_plan_xmax: np.ndarray = field(default_factory=lambda: np.zeros(0, float))


@dataclass
class DigitMetrics:
    digit: str
    joint: str
    L3_mm: float
    status: str  # "PASS", "FAIL", "INCOMPLETE"
    metrics: dict[str, Any]
    checks: list[dict[str, Any]]
    caveats: list[str]
    traces: DigitTraces = field(repr=False)


@dataclass
class AuditResult:
    label: str
    status: str
    approved: dict[str, Any]
    tolerances: dict[str, float]
    digits: dict[str, DigitMetrics]
    caveats: list[str]

    def to_json_dict(self) -> dict[str, Any]:
        return {
            "schema": "hand20.fingertip_profile_audit.v1",
            "label": self.label,
            "status": self.status,
            "approved": self.approved,
            "tolerances_mm": dict(self.tolerances),
            "caveats": list(self.caveats),
            "digits": {
                d: {
                    "digit": dm.digit,
                    "joint": dm.joint,
                    "L3_mm": dm.L3_mm,
                    "status": dm.status,
                    "metrics": dm.metrics,
                    "checks": dm.checks,
                    "caveats": dm.caveats,
                }
                for d, dm in self.digits.items()
            },
        }


def audit_digit(
    dg: DigitGeometry,
    target: ApprovedTarget,
    *,
    is_middle_authority: bool | None = None,
) -> DigitMetrics:
    """Run complete 2D section + true 3D metrology for one digit."""
    is_mid = (dg.digit == "middle") if is_middle_authority is None else is_middle_authority
    traces = DigitTraces()
    metrics: dict[str, Any] = {
        "digit": dg.digit,
        "joint": dg.joint,
        "L3_mm": round(dg.L3_mm, 3),
        "hard_target_end_mm": round(dg.L3_mm - 2.0, 3),
        "provenance": {k: v for k, v in dg.provenance.items() if not isinstance(v, (TriangleMesh, list)) or k == "parts"},
    }
    checks: list[dict[str, Any]] = []
    caveats: list[str] = [SECTION_3D_CAVEAT]

    y_plan = np.linspace(0.0, dg.L3_mm + 1.0, 140)
    traces.plan_y = y_plan

    # ---- 1. Hard tip B-rep or mesh ----
    hard_mesh: TriangleMesh | None = None
    if dg.hard_tip is not None:
        raw_loops = slice_shape_yz(dg.hard_tip, x0=0.0, deflection=0.02)
        ext_loops, int_loops = classify_section_loops(raw_loops, split_open_mouth=True)
        traces.hard_exterior_yz = ext_loops
        traces.hard_interior_yz = int_loops
        hard_mesh = tessellate_shape(dg.hard_tip, tolerance=0.06, angular=0.18)
    elif "hard_tip_mesh" in dg.provenance:
        hard_mesh = dg.provenance["hard_tip_mesh"]
        raw_loops, _ = slice_mesh_yz(hard_mesh, x0=0.0)
        ext_loops, int_loops = classify_section_loops(raw_loops, split_open_mouth=True)
        traces.hard_exterior_yz = ext_loops
        traces.hard_interior_yz = int_loops

    if traces.hard_exterior_yz:
        hy_max, hz_apex = _apex_from_loops(traces.hard_exterior_yz)
        y_h = np.linspace(12.30, max(12.5, hy_max - 0.02), 200)
        h_zd, h_zp = extract_envelope_yz(traces.hard_exterior_yz, y_h)
        h_rlip = _r_lip_from_envelope(y_h, h_zd, h_zp, hy_max)
        # DIP proximal hard-tip depth at Y=12.5
        h_zd0 = float(np.nanmax(h_zd[:10])) if np.isfinite(h_zd[:10]).any() else float("nan")
        h_zp0 = float(np.nanmin(h_zp[:10])) if np.isfinite(h_zp[:10]).any() else float("nan")
        h_bias = target.dorsal_bias_pct(hz_apex, h_zd0, h_zp0)

        metrics["hard_tip"] = {
            "reach_mm": round(hy_max, 4),
            "reach_error_mm": round(hy_max - (dg.L3_mm - 2.0), 4),
            "apex_z_mm": round(hz_apex, 4),
            "dorsal_bias_pct": round(h_bias, 2) if np.isfinite(h_bias) else None,
            "r_lip_mm": round(h_rlip, 3) if np.isfinite(h_rlip) else None,
            "proximal_z_range_mm": [round(h_zp0, 3), round(h_zd0, 3)],
        }
        if hard_mesh is not None:
            hxmin, hxmax = extract_plan_envelope_yx(hard_mesh, y_plan)
            traces.hard_plan_xmin = hxmin
            traces.hard_plan_xmax = hxmax

        # Compare hard tip against frozen hard.csv on middle finger
        if is_mid:
            y_cmp = target.hard_y[(target.hard_y >= 12.35) & (target.hard_y <= min(hy_max - 0.05, float(target.hard_y[-1]) - 0.05))]
            act_zd, act_zp = extract_envelope_yz(traces.hard_exterior_yz, y_cmp)
            ref_zd, ref_zp = target.eval_hard(y_cmp)
            metrics["hard_vs_approved_hard_csv"] = {
                "dorsal": _deviation_stats(y_cmp, act_zd, ref_zd),
                "palmar": _deviation_stats(y_cmp, act_zp, ref_zp),
                "apex_z_delta_mm": round(hz_apex - float(target.constants["hard_apex_mm"][1]), 4),
                "note": "Reference comparison against frozen green hard.csv; internal pocket-roof wall relief (~0.35 mm) is allowed internally if needed for >=0.85 mm 3D PETG wall.",
            }

        # 2D medial Z-wall thickness from interior loop vs exterior loop
        if traces.hard_interior_yz:
            int_pts = np.vstack(traces.hard_interior_yz)
            y_i = np.linspace(float(int_pts[:, 0].min()) + 0.1, float(int_pts[:, 0].max()) - 0.05, 80)
            izd, izp = extract_envelope_yz(traces.hard_interior_yz, y_i)
            ezd, ezp = extract_envelope_yz(traces.hard_exterior_yz, y_i)
            pal_w = izp - ezp
            dor_w = ezd - izd
            m_p = np.isfinite(pal_w)
            m_d = np.isfinite(dor_w)
            metrics["hard_medial_2d_z_wall"] = {
                "palmar_min_z_mm": round(float(np.min(pal_w[m_p])), 4) if m_p.any() else None,
                "palmar_min_at_y_mm": round(float(y_i[m_p][int(np.argmin(pal_w[m_p]))]), 3) if m_p.any() else None,
                "dorsal_min_z_mm": round(float(np.min(dor_w[m_d])), 4) if m_d.any() else None,
                "dorsal_min_at_y_mm": round(float(y_i[m_d][int(np.argmin(dor_w[m_d]))]), 3) if m_d.any() else None,
                "caveat": "2D X=0 vertical Z-only thickness; does NOT capture 3D oblique roof/corner thinning.",
            }

    # ---- 2. Physical hardware intersections (tongue/blade, screws, thumb pad) ----
    if dg.tongue is not None:
        traces.tongue_yz = slice_shape_yz(dg.tongue, x0=0.0, deflection=0.03)
    elif "tongue_mesh" in dg.provenance:
        traces.tongue_yz, _ = slice_mesh_yz(dg.provenance["tongue_mesh"], x0=0.0)

    if dg.screws:
        for sc in dg.screws:
            sx = _screw_x_centroid(sc)
            sloops = slice_shape_yz(sc, x0=sx, deflection=0.03)
            if sloops:
                traces.screw_yz.append((round(sx, 2), sloops))
    elif "screw_meshes" in dg.provenance:
        for sm in dg.provenance["screw_meshes"]:
            sx = float(sm.vertices[:, 0].mean()) if len(sm.vertices) else 0.0
            sloops, _ = slice_mesh_yz(sm, x0=sx)
            if sloops:
                traces.screw_yz.append((round(sx, 2), sloops))

    if dg.thumb_pad is not None:
        traces.thumb_pad_yz = slice_shape_yz(dg.thumb_pad, x0=0.0, deflection=0.03)
    elif "thumb_pad_mesh" in dg.provenance:
        traces.thumb_pad_yz, _ = slice_mesh_yz(dg.provenance["thumb_pad_mesh"], x0=0.0)

    # ---- 3. True 3D PETG wall thickness & printability ----
    if dg.hard_tip is not None:
        wall_3d = measure_hard_tip_wall_3d(dg.hard_tip, dg.tongue, dg.L3_mm, dg.digit)
        metrics["hard_wall_3d"] = wall_3d
        overall_w = (wall_3d.get("overall_pocket_min_3d") or {}).get("min_3d_mm")
        roof_w = (wall_3d.get("palmar_under_roof_3d") or {}).get("min_3d_mm")
        min_petg = overall_w if overall_w is not None else roof_w
        if min_petg is not None:
            ok_petg = min_petg >= TOLERANCES["petg_wall_min_3d_mm"]
            checks.append(
                {
                    "name": "petg_pocket_wall_3d",
                    "passed": ok_petg,
                    "measured_mm": min_petg,
                    "limit_mm": TOLERANCES["petg_wall_min_3d_mm"],
                    "detail": f"min 3D pocket/roof PETG wall = {min_petg:.3f} mm (limit >= {TOLERANCES['petg_wall_min_3d_mm']:.2f} mm)",
                }
            )
            if not ok_petg:
                caveats.append(
                    f"THIN 3D PETG WALL: {min_petg:.3f} mm < {TOLERANCES['petg_wall_min_3d_mm']:.2f} mm "
                    f"(roof zone={roof_w} mm)."
                )

        pr = check_printability(dg.hard_tip, print_up=(0.0, 1.0, 0.0))
        metrics["printability"] = pr
        ok_print = not pr.get("has_undercut_over_55deg", False)
        checks.append(
            {
                "name": "printability_no_severe_undercut",
                "passed": ok_print,
                "measured_deg": pr.get("max_overhang_from_vertical_deg"),
                "detail": f"max overhang = {pr.get('max_overhang_from_vertical_deg')} deg, >55 deg area = {pr.get('severe_overhang_over_55deg_area_mm2')} mm^2",
            }
        )

    # ---- 4. Connected Outer Glove / Plate Cover & Independent Nail Metrology ----
    if dg.glove_mesh is not None and len(dg.glove_mesh.faces) > 0:
        g_loops, g_nail_pts = slice_mesh_yz(dg.glove_mesh, x0=0.0)
        g_ext, g_int = classify_section_loops(g_loops, split_open_mouth=True)
        traces.glove_exterior_yz = g_ext
        traces.glove_interior_yz = g_int

        ext_all = np.vstack(g_ext) if g_ext else np.zeros((0, 2), float)
        gy_min = float(ext_all[:, 0].min()) if len(ext_all) else float("nan")
        gy_max, gz_apex = _apex_from_loops(g_ext)
        y_g = np.linspace(max(0.0, gy_min), max(gy_min + 1.0, gy_max - 0.02), 300)
        g_zd, g_zp = extract_envelope_yz(g_ext, y_g)
        g_rlip = _r_lip_from_envelope(y_g, g_zd, g_zp, gy_max)
        # DIP depth at Y=0..1 mm if cover extends to DIP, else reference middle DIP depth
        m_dip = (y_g >= 0.0) & (y_g <= 1.0)
        if np.isfinite(g_zd[m_dip]).any() and np.isfinite(g_zp[m_dip]).any():
            g_zd0 = float(np.nanmedian(g_zd[m_dip]))
            g_zp0 = float(np.nanmedian(g_zp[m_dip]))
            bias_ref = "measured_dip"
        else:
            g_zd0, g_zp0 = target.outer_dip_depth()
            bias_ref = "approved_dip_ref"
        g_bias = target.dorsal_bias_pct(gz_apex, g_zd0, g_zp0)

        gxmin, gxmax = extract_plan_envelope_yx(dg.glove_mesh, y_plan)
        traces.glove_plan_xmin = gxmin
        traces.glove_plan_xmax = gxmax
        g_hw = 0.5 * (gxmax - gxmin)
        g_asym = 0.5 * (gxmax + gxmin)

        hard_reach = metrics.get("hard_tip", {}).get("reach_mm")
        axial_allow = round(gy_max - hard_reach, 4) if hard_reach is not None else None

        metrics["outer_glove"] = {
            "y_min_mm": round(gy_min, 4) if np.isfinite(gy_min) else None,
            "reach_mm": round(gy_max, 4),
            "reach_error_mm": round(gy_max - dg.L3_mm, 4),
            "axial_allowance_mm": axial_allow,
            "apex_z_mm": round(gz_apex, 4),
            "dorsal_bias_pct": round(g_bias, 2) if np.isfinite(g_bias) else None,
            "dorsal_bias_ref": bias_ref,
            "r_lip_mm": round(g_rlip, 3) if np.isfinite(g_rlip) else None,
            "dip_z_range_mm": [round(g_zp0, 3), round(g_zd0, 3)],
            "plan_max_asymmetry_mm": (
                round(float(g_asym[np.nanargmax(np.abs(g_asym))]), 4)
                if np.isfinite(g_asym).any()
                else None
            ),
            "source": dg.glove_mesh.source,
        }

        # Reach check
        reach_err = abs(gy_max - dg.L3_mm)
        checks.append(
            {
                "name": "glove_reach",
                "passed": reach_err <= TOLERANCES["reach_mm"],
                "measured_mm": round(gy_max - dg.L3_mm, 4),
                "limit_mm": TOLERANCES["reach_mm"],
                "detail": f"cover reach = {gy_max:.3f} mm vs L3 = {dg.L3_mm:.3f} mm (err = {gy_max - dg.L3_mm:+.3f} mm)",
            }
        )

        # Independent nail trace: prefer explicit nail_mesh if supplied, else glove_mesh.nail_mask
        nail_pts_yz = g_nail_pts
        nail_mesh_for_plan: TriangleMesh | None = None
        independent_nail = False
        if dg.nail_mesh is not None and len(dg.nail_mesh.faces) > 0:
            independent_nail = True
            n_loops, _ = slice_mesh_yz(dg.nail_mesh, x0=0.0)
            traces.nail_section_yz = n_loops
            if n_loops:
                n_all = np.vstack(n_loops)
                ny0, ny1 = float(n_all[:, 0].min()), float(n_all[:, 0].max())
                y_n_dense = np.linspace(ny0 + 0.02, ny1 - 0.02, 160)
                n_zd, _ = extract_envelope_yz(n_loops, y_n_dense)
                ok_n = np.isfinite(n_zd)
                nail_pts_yz = np.column_stack([y_n_dense[ok_n], n_zd[ok_n]])
            nail_mesh_for_plan = dg.nail_mesh
        elif dg.glove_mesh.nail_mask is not None and dg.glove_mesh.nail_mask.any():
            nm = dg.glove_mesh.nail_mask
            keep_f = nm[dg.glove_mesh.faces].all(axis=1)
            if keep_f.any():
                sub_f = dg.glove_mesh.faces[keep_f]
                uniq, inv = np.unique(sub_f.ravel(), return_inverse=True)
                nail_mesh_for_plan = TriangleMesh(
                    dg.glove_mesh.vertices[uniq], inv.reshape(-1, 3).astype(np.int32), source="glove_nail_mask"
                )

        traces.nail_yz = nail_pts_yz
        nail_metrics: dict[str, Any] = {
            "present": len(nail_pts_yz) > 0,
            "independent_part": independent_nail,
        }
        if len(nail_pts_yz) > 0:
            ny_min = float(nail_pts_yz[:, 0].min())
            ny_max = float(nail_pts_yz[:, 0].max())
            # Measure actual nail dorsal surface relative to underlying cover dorsal surface
            cov_zd_under_nail, _ = extract_envelope_yz(g_ext, nail_pts_yz[:, 0])
            step_above_cov = nail_pts_yz[:, 1] - cov_zd_under_nail
            m_st = np.isfinite(step_above_cov)
            nail_metrics.update(
                {
                    "y_min_mm": round(ny_min, 3),
                    "y_max_mm": round(ny_max, 3),
                    "length_mm": round(ny_max - ny_min, 3),
                    "distal_reveal_mm": round(gy_max - ny_max, 3),
                    "step_above_cover_min_mm": round(float(np.min(step_above_cov[m_st])), 3) if m_st.any() else None,
                    "step_above_cover_median_mm": round(float(np.median(step_above_cov[m_st])), 3) if m_st.any() else None,
                    "step_above_cover_max_mm": round(float(np.max(step_above_cov[m_st])), 3) if m_st.any() else None,
                }
            )
            if nail_mesh_for_plan is not None:
                y_np = np.linspace(ny_min, ny_max, 80)
                nxmin, nxmax = extract_plan_envelope_yx(nail_mesh_for_plan, y_np)
                traces.nail_plan_y = y_np
                traces.nail_plan_xmin = nxmin
                traces.nail_plan_xmax = nxmax
                n_w = nxmax - nxmin
                n_asym = 0.5 * (nxmax + nxmin)
                y_mid_n = 0.5 * (ny_min + ny_max)
                g_w_mid = float(np.interp(y_mid_n, y_plan, gxmax - gxmin))
                n_w_mid = float(np.interp(y_mid_n, y_np, n_w))
                n_w_max = float(np.nanmax(n_w)) if np.isfinite(n_w).any() else float("nan")
                nail_metrics["y_mid_mm"] = round(y_mid_n, 3)
                nail_metrics["midpoint_chord_width_mm"] = round(n_w_mid, 3) if np.isfinite(n_w_mid) else None
                nail_metrics["tip_width_at_nail_mid_mm"] = round(g_w_mid, 3) if np.isfinite(g_w_mid) else None
                nail_metrics["max_chord_width_mm"] = round(n_w_max, 3) if np.isfinite(n_w_max) else None
                if np.isfinite(n_w_mid) and np.isfinite(g_w_mid) and g_w_mid > 1e-3:
                    raw_pct = round(100.0 * n_w_mid / g_w_mid, 1)
                    nail_metrics["width_frac_pct"] = raw_pct
                else:
                    raw_pct = None
                # Exposed nail width at y_mid (where nail dorsal Z >= skin dorsal Z - 0.02 mm)
                nx_tr, nz_tr = _transverse_dorsal_z_profile(nail_mesh_for_plan, y_mid_n, half_band=1.0)
                sx_tr, sz_tr = _transverse_dorsal_z_profile(dg.glove_mesh, y_mid_n, half_band=1.0)
                exp_pct = None
                if len(nx_tr) >= 3 and len(sx_tr) >= 3 and np.isfinite(g_w_mid) and g_w_mid > 1e-3:
                    sz_at_nx = np.interp(nx_tr, sx_tr, sz_tr, left=-99.0, right=-99.0)
                    vis = nz_tr >= (sz_at_nx - 0.02)
                    if vis.any():
                        exp_w = float(nx_tr[vis].max() - nx_tr[vis].min())
                        exp_pct = round(100.0 * exp_w / g_w_mid, 1)
                        nail_metrics["exposed_width_mid_mm"] = round(exp_w, 3)
                        nail_metrics["exposed_width_frac_pct"] = exp_pct
                # Aesthetic finding flag (<78% vs 80-83% target; informational, does not weaken strict geometry checks)
                check_pct = exp_pct if exp_pct is not None else raw_pct
                if check_pct is not None and check_pct < NAIL_WIDTH_MIN_AESTHETIC_PCT:
                    nail_metrics["aesthetic_width_finding"] = "below_78pct_target"
                    caveats.append(
                        f"AESTHETIC FINDING (nail_width_below_78pct): midpoint nail width {raw_pct}% "
                        f"(exposed {exp_pct}%) < {NAIL_WIDTH_MIN_AESTHETIC_PCT:.0f}% (target {NAIL_WIDTH_TARGET_PCT[0]:.0f}-{NAIL_WIDTH_TARGET_PCT[1]:.0f}%)."
                    )
                if np.isfinite(n_asym).any():
                    nail_metrics["lateral_lean_median_mm"] = round(float(np.nanmedian(n_asym)), 4)
                    nail_metrics["lateral_lean_max_mm"] = round(
                        float(n_asym[np.nanargmax(np.abs(n_asym))]), 4
                    )
        metrics["nail"] = nail_metrics

        # Geometric domain derivation & substantial coverage gate (all digits)
        domains = _derive_cover_domains(
            g_ext,
            traces.nail_section_yz,
            y_plan,
            g_hw,
            gy_min,
            gy_max,
            dg.digit,
            dg.L3_mm,
            traces.thumb_pad_yz,
        )
        metrics["cover_domains"] = domains
        if not domains["coverage_complete"]:
            checks.append(
                {
                    "name": "cover_substantial_coverage",
                    "passed": False,
                    "detail": "Incomplete cover geometry: " + "; ".join(domains["coverage_issues"]),
                }
            )
            caveats.append("INCOMPLETE COVERAGE: " + "; ".join(domains["coverage_issues"]))
        else:
            checks.append(
                {
                    "name": "cover_substantial_coverage",
                    "passed": True,
                    "detail": (
                        f"dorsal span={domains['dorsal_span_mm']:.2f} mm, palmar span={domains['palmar_span_mm']:.2f} mm, "
                        f"max internal gaps=({domains['dorsal_max_internal_gap_mm']}, {domains['palmar_max_internal_gap_mm']}) mm"
                    ),
                }
            )
        if not nail_metrics["present"]:
            checks.append(
                {
                    "name": "nail_present",
                    "passed": False,
                    "detail": "No nail surface/mask detected on outer cover.",
                }
            )

        # Compare against frozen approved middle.csv (authoritative on middle finger)
        if is_mid:
            y_hi_cmp = min(gy_max - 0.15, float(target.outer_y[-1]) - 0.15)
            d_start = domains["dorsal_start_y_mm"] if domains["dorsal_start_y_mm"] is not None else max(0.25, gy_min + 0.15)
            p_start = domains["palmar_fillet_end_y_mm"] if domains["palmar_fillet_end_y_mm"] is not None else max(0.25, gy_min + 0.15)
            fp_start = domains["full_perimeter_start_y_mm"] if domains["full_perimeter_start_y_mm"] is not None else max(0.25, gy_min + 0.15)

            # 1) Dorsal comparison strictly over geometrically covered dorsal domain [d_start, y_hi_cmp]
            y_d_cmp = target.outer_y[(target.outer_y >= max(0.25, d_start)) & (target.outer_y <= y_hi_cmp)]
            act_zd, _ = extract_envelope_yz(g_ext, y_d_cmp)
            ref_zd_d, _ = target.eval_outer(y_d_cmp)
            ref_zn_d = target.eval_nail(y_d_cmp)
            ref_upper_d = np.where(np.isfinite(ref_zn_d), ref_zn_d, ref_zd_d)

            seams = None
            smooth_dor = None
            if independent_nail and traces.nail_section_yz:
                n_zd_cmp, _ = extract_envelope_yz(traces.nail_section_yz, y_d_cmp)
                comp_zd = np.where(np.isfinite(n_zd_cmp), np.fmax(act_zd, n_zd_cmp), act_zd)
                nail_vs_approved = _deviation_stats(y_d_cmp, n_zd_cmp, ref_zn_d)
                ny_min_v = nail_metrics.get("y_min_mm") or 10.0
                ny_max_v = nail_metrics.get("y_max_mm") or 25.5
                distal_mask = y_d_cmp > ny_max_v + 0.05
                lip_vs_approved = _deviation_stats(
                    y_d_cmp[distal_mask], act_zd[distal_mask], ref_zd_d[distal_mask]
                )
                seams = _detect_nail_seat_seams(
                    g_ext, traces.nail_section_yz, target, ny_min_v, ny_max_v, d_start, gy_max
                )
                # Separate smooth-surface score excluding ONLY narrow detected seat slits (<= 0.45 mm)
                keep_smooth = np.ones(len(y_d_cmp), dtype=bool)
                for skey in ("proximal", "distal"):
                    sinfo = seams.get(skey)
                    if sinfo and sinfo.get("is_narrow_slit"):
                        s0, s1 = sinfo["y_range_mm"]
                        keep_smooth &= ~((y_d_cmp >= s0 - 0.05) & (y_d_cmp <= s1 + 0.05))
                smooth_dor = _deviation_stats(y_d_cmp[keep_smooth], comp_zd[keep_smooth], ref_upper_d[keep_smooth])
            else:
                comp_zd = act_zd
                nail_vs_approved = None
                lip_vs_approved = None

            dor_vs_black = _deviation_stats(y_d_cmp, act_zd, ref_zd_d)
            dor_vs_nail_envelope = _deviation_stats(y_d_cmp, comp_zd, ref_upper_d)

            # 2) Palmar comparison over covered palmar domain distal of open-mouth fillet [p_start, y_hi_cmp]
            y_p_cmp = target.outer_y[(target.outer_y >= max(0.25, p_start)) & (target.outer_y <= y_hi_cmp)]
            _, act_zp = extract_envelope_yz(g_ext, y_p_cmp)
            _, ref_zp_p = target.eval_outer(y_p_cmp)
            pal_vs_black = _deviation_stats(y_p_cmp, act_zp, ref_zp_p)

            # Raw unfiltered palmar including open-mouth fillet (reported separately for transparency)
            y_p_raw = target.outer_y[(target.outer_y >= max(0.25, gy_min + 0.05)) & (target.outer_y <= y_hi_cmp)]
            _, act_zp_raw = extract_envelope_yz(g_ext, y_p_raw)
            _, ref_zp_raw = target.eval_outer(y_p_raw)
            pal_raw_incl_fillet = _deviation_stats(y_p_raw, act_zp_raw, ref_zp_raw)

            # 3) Plan half-width over full-perimeter domain [fp_start, gy_max - 0.25]
            y_pcmp = y_plan[(y_plan >= max(0.25, fp_start)) & (y_plan <= min(gy_max - 0.25, float(target.outer_y[-1]) - 0.25))]
            act_hw = np.interp(y_pcmp, y_plan, g_hw)
            ref_hw = target.eval_outer_half_width(y_pcmp)
            plan_dev = _deviation_stats(y_pcmp, act_hw, ref_hw)

            plan_comp_dev = None
            if independent_nail and nail_mesh_for_plan is not None:
                nxmin_p, nxmax_p = extract_plan_envelope_yx(nail_mesh_for_plan, y_pcmp)
                cxmin_p = np.interp(y_pcmp, y_plan, gxmin)
                cxmax_p = np.interp(y_pcmp, y_plan, gxmax)
                comp_xmin = np.where(np.isfinite(nxmin_p), np.minimum(cxmin_p, nxmin_p), cxmin_p)
                comp_xmax = np.where(np.isfinite(nxmax_p), np.maximum(cxmax_p, nxmax_p), cxmax_p)
                plan_comp_dev = _deviation_stats(y_pcmp, 0.5 * (comp_xmax - comp_xmin), ref_hw)

            metrics["outer_vs_approved_middle_csv"] = {
                "y_eval_dorsal_mm": [round(float(y_d_cmp[0]), 3), round(float(y_d_cmp[-1]), 3)] if len(y_d_cmp) else None,
                "y_eval_palmar_mm": [round(float(y_p_cmp[0]), 3), round(float(y_p_cmp[-1]), 3)] if len(y_p_cmp) else None,
                "y_eval_plan_mm": [round(float(y_pcmp[0]), 3), round(float(y_pcmp[-1]), 3)] if len(y_pcmp) else None,
                "dorsal_vs_black_outer": dor_vs_black,
                "dorsal_vs_nail_plus_outer": dor_vs_nail_envelope,
                "dorsal_smooth_excluding_seams": smooth_dor,
                "nail_seat_seams": seams,
                "nail_dorsal_vs_approved_nail": nail_vs_approved,
                "cover_lip_distal_of_nail": lip_vs_approved,
                "palmar_vs_black_outer": pal_vs_black,
                "palmar_raw_including_open_fillet": pal_raw_incl_fillet,
                "plan_half_width": plan_dev,
                "plan_half_width_composite": plan_comp_dev,
                "apex_z_delta_mm": round(gz_apex - float(target.constants["outer_apex_mm"][1]), 4),
                "apex_y_delta_mm": round(gy_max - float(target.constants["outer_apex_mm"][0]), 4),
                "r_lip_delta_mm": (
                    round(g_rlip - float(target.constants["outer_apex_radius_mm"]), 3)
                    if np.isfinite(g_rlip)
                    else None
                ),
            }

            # Strict pass/fail against frozen ±0.15 mm outer tolerance (raw covered surface — never hides seat slits!)
            d_err = dor_vs_nail_envelope["max_abs_mm"]
            p_err = pal_vs_black["max_abs_mm"]
            w_err = (plan_comp_dev or plan_dev)["max_abs_mm"]
            if d_err is not None:
                checks.append(
                    {
                        "name": "middle_outer_dorsal_fidelity",
                        "passed": d_err <= TOLERANCES["outer_medial_mm"],
                        "measured_mm": d_err,
                        "limit_mm": TOLERANCES["outer_medial_mm"],
                        "detail": f"raw covered max |dorsal dev| = {d_err:.3f} mm at Y={dor_vs_nail_envelope['max_at_y_mm']} mm (limit <= {TOLERANCES['outer_medial_mm']:.2f} mm)",
                    }
                )
            if smooth_dor is not None and smooth_dor["max_abs_mm"] is not None:
                sm_err = smooth_dor["max_abs_mm"]
                checks.append(
                    {
                        "name": "middle_outer_dorsal_smooth_excluding_seams",
                        "passed": sm_err <= TOLERANCES["outer_medial_mm"],
                        "measured_mm": sm_err,
                        "limit_mm": TOLERANCES["outer_medial_mm"],
                        "detail": f"smooth (excl. narrow <=0.45 mm seat slits) max |dorsal dev| = {sm_err:.3f} mm at Y={smooth_dor['max_at_y_mm']} mm (limit <= {TOLERANCES['outer_medial_mm']:.2f} mm)",
                    }
                )
            if nail_vs_approved is not None and nail_vs_approved["max_abs_mm"] is not None:
                n_err = nail_vs_approved["max_abs_mm"]
                checks.append(
                    {
                        "name": "middle_independent_nail_fidelity",
                        "passed": n_err <= TOLERANCES["nail_medial_mm"],
                        "measured_mm": n_err,
                        "limit_mm": TOLERANCES["nail_medial_mm"],
                        "detail": f"max |nail dev| = {n_err:.3f} mm at Y={nail_vs_approved['max_at_y_mm']} mm (limit <= {TOLERANCES['nail_medial_mm']:.2f} mm)",
                    }
                )
            if p_err is not None:
                checks.append(
                    {
                        "name": "middle_outer_palmar_fidelity",
                        "passed": p_err <= TOLERANCES["outer_medial_mm"],
                        "measured_mm": p_err,
                        "limit_mm": TOLERANCES["outer_medial_mm"],
                        "detail": f"max |palmar dev| = {p_err:.3f} mm at Y={pal_vs_black['max_at_y_mm']} mm (limit <= {TOLERANCES['outer_medial_mm']:.2f} mm)",
                    }
                )
            if w_err is not None:
                checks.append(
                    {
                        "name": "middle_outer_plan_fidelity",
                        "passed": w_err <= TOLERANCES["outer_plan_mm"],
                        "measured_mm": w_err,
                        "limit_mm": TOLERANCES["outer_plan_mm"],
                        "detail": f"max |plan half-width dev| = {w_err:.3f} mm at Y={(plan_comp_dev or plan_dev)['max_at_y_mm']} mm (limit <= {TOLERANCES['outer_plan_mm']:.2f} mm)",
                    }
                )

        # True 3D signed clearance between hard_tip and connected outer glove
        if dg.hard_tip is not None:
            cc = measure_cover_clearance_3d(dg.hard_tip, dg.glove_mesh)
            metrics["cover_clearance_3d"] = cc
            min_cc = cc.get("min_signed_3d_mm")
            if min_cc is not None:
                ok_poke = not cc.get("poke_through", False)
                ok_wall = min_cc >= TOLERANCES["glove_wall_min_3d_mm"]
                checks.append(
                    {
                        "name": "cover_no_poke_through_3d",
                        "passed": ok_poke,
                        "measured_mm": min_cc,
                        "limit_mm": 0.0,
                        "detail": f"min 3D signed hard-tip-to-glove = {min_cc:+.3f} mm at {cc.get('worst_xyz_mm')}",
                    }
                )
                checks.append(
                    {
                        "name": "cover_min_wall_3d",
                        "passed": ok_wall,
                        "measured_mm": min_cc,
                        "limit_mm": TOLERANCES["glove_wall_min_3d_mm"],
                        "detail": f"min 3D cover wall = {min_cc:+.3f} mm (limit >= {TOLERANCES['glove_wall_min_3d_mm']:.2f} mm)",
                    }
                )
                if not ok_poke:
                    caveats.append(
                        f"HARD-TIP POKE-THROUGH IN 3D: {-min_cc:.3f} mm outside glove at {cc.get('worst_xyz_mm')}."
                    )
                elif not ok_wall:
                    caveats.append(
                        f"THIN 3D COVER WALL: {min_cc:.3f} mm < {TOLERANCES['glove_wall_min_3d_mm']:.2f} mm at {cc.get('worst_xyz_mm')}."
                    )
    else:
        caveats.append("Outer glove mesh not supplied for this digit; outer profile & 3D cover wall checks skipped.")

    if not checks:
        status = "INCOMPLETE"
    elif all(c["passed"] for c in checks):
        status = "PASS"
    else:
        status = "FAIL"

    return DigitMetrics(
        digit=dg.digit,
        joint=dg.joint,
        L3_mm=dg.L3_mm,
        status=status,
        metrics=metrics,
        checks=checks,
        caveats=caveats,
        traces=traces,
    )


def audit_assembly(
    digits_geom: dict[str, DigitGeometry],
    target: ApprovedTarget,
    *,
    label: str = "HAND20 Slim Fingertip Audit",
) -> AuditResult:
    """Audit all supplied digits and produce a strict, honest aggregate AuditResult."""
    results: dict[str, DigitMetrics] = {}
    for digit, dg in digits_geom.items():
        results[digit] = audit_digit(dg, target)

    statuses = {dm.status for dm in results.values()}
    if not results or "INCOMPLETE" in statuses and "FAIL" not in statuses:
        overall = "INCOMPLETE"
    elif "FAIL" in statuses:
        overall = "FAIL"
    else:
        overall = "PASS"

    global_caveats = [
        SECTION_3D_CAVEAT,
        (
            "Authoritative frozen target (middle.csv, hard.csv, approved_curves.json) applies "
            "verbatim to the middle finger (L3=26.187 mm). Other digits report measured reach, "
            "apex bias, R_lip, true 3D PETG wall, and 3D cover clearance without altering the target."
        ),
    ]
    return AuditResult(
        label=label,
        status=overall,
        approved=target.summary_dict(),
        tolerances=dict(TOLERANCES),
        digits=results,
        caveats=global_caveats,
    )
