"""Clean 728pt standalone HTML report generator using equal-scale local inline SVGs.

Plots ONLY actual sliced B-rep/mesh geometry and frozen approved numeric arrays.
Zero external CDN/assets, zero schematic curves, zero private paths.
"""
from __future__ import annotations

from html import escape
import json
from pathlib import Path
from typing import Any

import numpy as np

from .approved import ApprovedTarget
from .metrics import AuditResult, DigitMetrics


def _poly_str(pts: np.ndarray, sx: float, sy: float, ox: float, oy: float) -> str:
    """Map (N, 2) mm points (Y, V) to SVG polyline points string with +V UP."""
    if len(pts) == 0:
        return ""
    return " ".join(f"{ox + p[0] * sx:.2f},{oy - p[1] * sy:.2f}" for p in pts if np.isfinite(p).all())


def _envelope_poly_str(
    y: np.ndarray, hi: np.ndarray, lo: np.ndarray, sx: float, sy: float, ox: float, oy: float
) -> str:
    """Closed polyline string from upper + reversed lower envelope."""
    m = np.isfinite(y) & np.isfinite(hi) & np.isfinite(lo)
    if m.sum() < 2:
        return ""
    yv, hv, lv = y[m], hi[m], lo[m]
    pts = np.vstack([np.column_stack([yv, hv]), np.column_stack([yv[::-1], lv[::-1]])])
    return _poly_str(pts, sx, sy, ox, oy)


def _fmt(val: Any, digits: int = 2, suffix: str = "", signed: bool = False) -> str:
    if val is None or (isinstance(val, float) and not np.isfinite(val)):
        return "—"
    if isinstance(val, (int, float)):
        fmt = f"{{:{'+' if signed else ''}.{digits}f}}"
        return fmt.format(val) + suffix
    return escape(str(val))


def render_side_svg(
    dm: DigitMetrics,
    target: ApprovedTarget | None,
    *,
    width: int = 676,
    y_range: tuple[float, float] = (-1.5, 30.0),
    z_range: tuple[float, float] = (-12.5, 12.5),
    show_approved: bool = True,
) -> str:
    """Equal-scale (1:1 mm) side elevation SVG: +Y distal right, +Z dorsal UP."""
    pad_l, pad_r, pad_t, pad_b = 42.0, 16.0, 14.0, 28.0
    y0, y1 = y_range
    z0, z1 = z_range
    scale = (width - pad_l - pad_r) / (y1 - y0)  # px per mm, IDENTICAL for Y and Z!
    plot_h = (z1 - z0) * scale
    height = int(round(pad_t + plot_h + pad_b))
    ox = pad_l - y0 * scale
    oy = pad_t + z1 * scale

    parts: list[str] = [
        f'<svg viewBox="0 0 {width} {height}" xmlns="http://www.w3.org/2000/svg">',
        '<g stroke="#F1F3F5" stroke-width="1">',
    ]
    # 5 mm equal-scale grid
    for y_tick in range(0, int(y1) + 1, 5):
        x = ox + y_tick * scale
        parts.append(f'<line x1="{x:.1f}" y1="{pad_t:.1f}" x2="{x:.1f}" y2="{pad_t + plot_h:.1f}"/>')
    for z_tick in range(-10, 11, 5):
        if z0 <= z_tick <= z1:
            yy = oy - z_tick * scale
            parts.append(f'<line x1="{pad_l:.1f}" y1="{yy:.1f}" x2="{width - pad_r:.1f}" y2="{yy:.1f}"/>')
    parts.append("</g>")

    # Axes: z=0 centerline and y=0 DIP/IP pivot
    parts.append(
        f'<line x1="{pad_l:.1f}" y1="{oy:.1f}" x2="{width - pad_r:.1f}" y2="{oy:.1f}" '
        'stroke="#CBD5E1" stroke-width="1" stroke-dasharray="4 3"/>'
    )
    parts.append(
        f'<line x1="{ox:.1f}" y1="{pad_t:.1f}" x2="{ox:.1f}" y2="{pad_t + plot_h:.1f}" '
        'stroke="#94A3B8" stroke-width="1"/>'
    )
    parts.append(f'<circle cx="{ox:.1f}" cy="{oy:.1f}" r="2.6" fill="#14171A"/>')

    tr = dm.traces

    # 1) Physical internal intersections (tongue/blade, screws, internal pocket)
    for lp in tr.tongue_yz:
        s = _poly_str(lp, scale, scale, ox, oy)
        if s:
            parts.append(
                f'<polygon points="{s}" fill="#CBD5E1" fill-opacity="0.7" stroke="#475569" stroke-width="1.0"/>'
            )
    for sx_mm, sloops in tr.screw_yz:
        for lp in sloops:
            s = _poly_str(lp, scale, scale, ox, oy)
            if s:
                parts.append(
                    f'<polygon points="{s}" fill="#7C3AED" fill-opacity="0.22" '
                    f'stroke="#6D28D9" stroke-width="1.0" stroke-dasharray="2.5 1.5"/>'
                )
    for lp in tr.hard_interior_yz:
        s = _poly_str(lp, scale, scale, ox, oy)
        if s:
            parts.append(
                f'<polyline points="{s}" fill="none" stroke="#64748B" stroke-width="1.15" stroke-dasharray="3 2"/>'
            )
    for lp in tr.thumb_pad_yz:
        s = _poly_str(lp, scale, scale, ox, oy)
        if s:
            parts.append(
                f'<polyline points="{s}" fill="none" stroke="#0891B2" stroke-width="1.4" stroke-dasharray="4 2"/>'
            )

    # 2) Frozen approved target (middle finger only)
    if show_approved and target is not None:
        h_s = _envelope_poly_str(
            target.hard_y, target.hard_z_dorsal, target.hard_z_palmar, scale, scale, ox, oy
        )
        if h_s:
            parts.append(
                f'<polyline points="{h_s}" fill="none" stroke="#0F766E" stroke-width="1.35" stroke-dasharray="4 2.5"/>'
            )
        o_s = _envelope_poly_str(
            target.outer_y, target.outer_z_dorsal, target.outer_z_palmar, scale, scale, ox, oy
        )
        if o_s:
            parts.append(
                f'<polyline points="{o_s}" fill="none" stroke="#111827" stroke-width="2.1"/>'
            )
        n_pts = np.column_stack([target.nail_y, target.nail_z])
        n_s = _poly_str(n_pts, scale, scale, ox, oy)
        if n_s:
            parts.append(f'<polyline points="{n_s}" fill="none" stroke="#1D4ED8" stroke-width="2.8"/>')

    # 3) Actual exterior traces (hard tip, outer glove, actual nail)
    for lp in tr.hard_exterior_yz:
        s = _poly_str(lp, scale, scale, ox, oy)
        if s:
            parts.append(f'<polyline points="{s}" fill="none" stroke="#D97706" stroke-width="1.8"/>')
    for lp in tr.glove_exterior_yz:
        s = _poly_str(lp, scale, scale, ox, oy)
        if s:
            parts.append(f'<polyline points="{s}" fill="none" stroke="#DC2626" stroke-width="1.9"/>')
    if len(tr.nail_yz) >= 2:
        ns = _poly_str(tr.nail_yz, scale, scale, ox, oy)
        parts.append(f'<polyline points="{ns}" fill="none" stroke="#0284C7" stroke-width="2.4"/>')

    # Tick labels (mm)
    parts.append('<g font-size="9.5" fill="#5C6670" font-family="ui-monospace, SFMono-Regular, Menlo, monospace">')
    for y_tick in range(0, int(y1) + 1, 5):
        x = ox + y_tick * scale
        parts.append(f'<text x="{x:.1f}" y="{pad_t + plot_h + 13:.1f}" text-anchor="middle">{y_tick}</text>')
    for z_tick in (-10, -5, 0, 5, 10):
        if z0 <= z_tick <= z1:
            yy = oy - z_tick * scale + 3.2
            lbl = f"{z_tick:+d}" if z_tick != 0 else "0"
            parts.append(f'<text x="{pad_l - 6:.1f}" y="{yy:.1f}" text-anchor="end">{lbl}</text>')
    parts.append(
        f'<text x="{width - pad_r:.1f}" y="{height - 3:.1f}" text-anchor="end" font-size="9">'
        f'Distal +Y (mm) · Equal 1:1 scale ({scale:.1f} px/mm)</text>'
    )
    parts.append("</g></svg>")
    return "\n".join(parts)


def render_plan_svg(
    dm: DigitMetrics,
    target: ApprovedTarget | None,
    *,
    width: int = 676,
    y_range: tuple[float, float] = (-1.5, 30.0),
    x_range: tuple[float, float] = (-13.0, 13.0),
    show_approved: bool = True,
) -> str:
    """Equal-scale (1:1 mm) dorsal plan silhouette SVG: +Y distal right, ±X lateral."""
    pad_l, pad_r, pad_t, pad_b = 42.0, 16.0, 14.0, 28.0
    y0, y1 = y_range
    x0, x1 = x_range
    scale = (width - pad_l - pad_r) / (y1 - y0)
    plot_h = (x1 - x0) * scale
    height = int(round(pad_t + plot_h + pad_b))
    ox = pad_l - y0 * scale
    oy = pad_t + x1 * scale

    parts: list[str] = [
        f'<svg viewBox="0 0 {width} {height}" xmlns="http://www.w3.org/2000/svg">',
        '<g stroke="#F1F3F5" stroke-width="1">',
    ]
    for y_tick in range(0, int(y1) + 1, 5):
        x = ox + y_tick * scale
        parts.append(f'<line x1="{x:.1f}" y1="{pad_t:.1f}" x2="{x:.1f}" y2="{pad_t + plot_h:.1f}"/>')
    for x_tick in (-10, -5, 0, 5, 10):
        yy = oy - x_tick * scale
        parts.append(f'<line x1="{pad_l:.1f}" y1="{yy:.1f}" x2="{width - pad_r:.1f}" y2="{yy:.1f}"/>')
    parts.append("</g>")
    parts.append(
        f'<line x1="{pad_l:.1f}" y1="{oy:.1f}" x2="{width - pad_r:.1f}" y2="{oy:.1f}" '
        'stroke="#CBD5E1" stroke-width="1" stroke-dasharray="4 3"/>'
    )
    parts.append(
        f'<line x1="{ox:.1f}" y1="{pad_t:.1f}" x2="{ox:.1f}" y2="{pad_t + plot_h:.1f}" '
        'stroke="#94A3B8" stroke-width="1"/>'
    )

    tr = dm.traces
    # Approved plan & nail squoval
    if show_approved and target is not None:
        ap = _envelope_poly_str(
            target.outer_y, target.outer_half_width, -target.outer_half_width, scale, scale, ox, oy
        )
        if ap:
            parts.append(f'<polyline points="{ap}" fill="none" stroke="#111827" stroke-width="2.1"/>')
        np_pts = np.column_stack([target.nail_plan_y, target.nail_plan_x])
        np_s = _poly_str(np.vstack([np_pts, np_pts[:1]]), scale, scale, ox, oy)
        if np_s:
            parts.append(
                f'<polygon points="{np_s}" fill="#DBEAFE" fill-opacity="0.35" stroke="#1D4ED8" stroke-width="1.8"/>'
            )

    # Actual hard-tip plan envelope
    if len(tr.plan_y) and len(tr.hard_plan_xmax):
        hp = _envelope_poly_str(tr.plan_y, tr.hard_plan_xmax, tr.hard_plan_xmin, scale, scale, ox, oy)
        if hp:
            parts.append(f'<polyline points="{hp}" fill="none" stroke="#D97706" stroke-width="1.7"/>')

    # Actual outer glove plan envelope
    if len(tr.plan_y) and len(tr.glove_plan_xmax):
        gp = _envelope_poly_str(tr.plan_y, tr.glove_plan_xmax, tr.glove_plan_xmin, scale, scale, ox, oy)
        if gp:
            parts.append(f'<polyline points="{gp}" fill="none" stroke="#DC2626" stroke-width="1.9"/>')

    # Actual nail plan envelope
    if len(tr.nail_plan_y) and len(tr.nail_plan_xmax):
        np_act = _envelope_poly_str(
            tr.nail_plan_y, tr.nail_plan_xmax, tr.nail_plan_xmin, scale, scale, ox, oy
        )
        if np_act:
            parts.append(
                f'<polygon points="{np_act}" fill="#0284C7" fill-opacity="0.18" stroke="#0284C7" stroke-width="1.6"/>'
            )

    parts.append('<g font-size="9.5" fill="#5C6670" font-family="ui-monospace, SFMono-Regular, Menlo, monospace">')
    for y_tick in range(0, int(y1) + 1, 5):
        x = ox + y_tick * scale
        parts.append(f'<text x="{x:.1f}" y="{pad_t + plot_h + 13:.1f}" text-anchor="middle">{y_tick}</text>')
    for x_tick in (-10, -5, 0, 5, 10):
        yy = oy - x_tick * scale + 3.2
        lbl = f"{x_tick:+d}" if x_tick != 0 else "0"
        parts.append(f'<text x="{pad_l - 6:.1f}" y="{yy:.1f}" text-anchor="end">{lbl}</text>')
    parts.append(
        f'<text x="{width - pad_r:.1f}" y="{height - 3:.1f}" text-anchor="end" font-size="9">'
        f'Distal +Y vs Lateral ±X (mm) · Equal 1:1 scale ({scale:.1f} px/mm)</text>'
    )
    parts.append("</g></svg>")
    return "\n".join(parts)


def render_html(audit: AuditResult, target: ApprovedTarget) -> str:
    """Build standalone 728pt HTML report with local equal-scale SVG charts."""
    mid = audit.digits.get("middle")
    badge_cls = "pass" if audit.status == "PASS" else "fail" if audit.status == "FAIL" else "warn"

    # Per-digit summary table rows
    digit_rows = []
    for d_name, dm in audit.digits.items():
        ht = dm.metrics.get("hard_tip", {})
        og = dm.metrics.get("outer_glove", {})
        w3 = (dm.metrics.get("hard_wall_3d", {}).get("overall_pocket_min_3d") or {}).get("min_3d_mm")
        rw3 = (dm.metrics.get("hard_wall_3d", {}).get("palmar_under_roof_3d") or {}).get("min_3d_mm")
        cc = dm.metrics.get("cover_clearance_3d", {})
        cc_min = cc.get("min_signed_3d_mm")
        st_cls = "pass" if dm.status == "PASS" else "fail" if dm.status == "FAIL" else "warn"
        digit_rows.append(
            "<tr>"
            f"<td><strong>{escape(d_name)}</strong></td>"
            f"<td>{_fmt(dm.L3_mm, 2)}</td>"
            f"<td>{_fmt(ht.get('reach_mm'), 2)} ({_fmt(ht.get('reach_error_mm'), 2, signed=True)})</td>"
            f"<td>{_fmt(og.get('reach_mm'), 2)} ({_fmt(og.get('reach_error_mm'), 2, signed=True)})</td>"
            f"<td>{_fmt(og.get('apex_z_mm'), 2, signed=True)} / {_fmt(og.get('dorsal_bias_pct'), 1, '%')}</td>"
            f"<td>{_fmt(og.get('r_lip_mm'), 2)}</td>"
            f"<td>{_fmt(w3, 2)} / {_fmt(rw3, 2)}</td>"
            f"<td>{_fmt(cc_min, 2, signed=True)}</td>"
            f'<td><span class="badge {st_cls}">{escape(dm.status)}</span></td>'
            "</tr>"
        )

    # Middle fidelity table rows
    mid_rows = []
    if mid is not None:
        ova = mid.metrics.get("outer_vs_approved_middle_csv", {})
        hva = mid.metrics.get("hard_vs_approved_hard_csv", {})
        nail = mid.metrics.get("nail", {})
        for label_row, stat in (
            ("Outer dorsal vs approved black+nail", ova.get("dorsal_vs_nail_plus_outer")),
            ("Outer dorsal vs approved black only", ova.get("dorsal_vs_black_outer")),
            ("Outer palmar vs approved black", ova.get("palmar_vs_black_outer")),
            ("Outer plan half-width vs approved", ova.get("plan_half_width")),
            ("Hard tip dorsal vs approved hard.csv", hva.get("dorsal")),
            ("Hard tip palmar vs approved hard.csv", hva.get("palmar")),
        ):
            if stat:
                mid_rows.append(
                    "<tr>"
                    f"<td>{escape(label_row)}</td>"
                    f"<td>{_fmt(stat.get('max_signed_mm'), 3, signed=True)}</td>"
                    f"<td>{_fmt(stat.get('max_at_y_mm'), 2)}</td>"
                    f"<td>{_fmt(stat.get('rms_mm'), 3)}</td>"
                    f"<td>{stat.get('samples', 0)}</td>"
                    "</tr>"
                )
        nail_summary = (
            f"Nail Y=[{_fmt(nail.get('y_min_mm'), 2)}, {_fmt(nail.get('y_max_mm'), 2)}] mm, "
            f"distal reveal={_fmt(nail.get('distal_reveal_mm'), 2)} mm, "
            f"width={_fmt(nail.get('width_frac_pct'), 1, '%')} "
            f"(approved: Y=[9.80, 25.50], reveal=0.69 mm, width 80–86%)."
        )
    else:
        nail_summary = "Middle finger not present in this audit run."

    # Secondary digits 2x2 grid
    other_panels = []
    for d_name in ("index", "ring", "little", "thumb"):
        if d_name in audit.digits:
            dm = audit.digits[d_name]
            yr = (-1.5, 31.0) if d_name == "thumb" else (-1.5, 28.0)
            svg = render_side_svg(dm, None, width=330, y_range=yr, z_range=(-11.5, 11.5), show_approved=False)
            other_panels.append(
                f'<div class="mini-panel"><div class="panel-title"><span>{escape(d_name.title())} '
                f'(L3={dm.L3_mm:.2f} mm)</span><span class="badge {"pass" if dm.status=="PASS" else "fail"}">{dm.status}</span></div>{svg}</div>'
            )

    # Caveats & checks
    all_caveats = list(audit.caveats)
    for d_name, dm in audit.digits.items():
        for cv in dm.caveats:
            if cv not in all_caveats:
                all_caveats.append(f"[{d_name}] {cv}")

    digests_html = " · ".join(f"{k}: <code>{v[:12]}</code>" for k, v in audit.approved["sha256"].items())

    mid_side_svg = render_side_svg(mid, target, width=676, show_approved=True) if mid else "<p>No middle digit.</p>"
    mid_plan_svg = render_plan_svg(mid, target, width=676, show_approved=True) if mid else ""

    return f"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=728, initial-scale=1">
<title>{escape(audit.label)} — HAND20 Fingertip Fidelity Audit</title>
<style>
  * {{ box-sizing: border-box; margin: 0; padding: 0; }}
  body {{
    background: #FFFFFF;
    color: #14171A;
    font-family: -apple-system, BlinkMacSystemFont, "Inter", "Helvetica Neue", Arial, sans-serif;
    width: 100%;
    max-width: 728px;
    padding: 18px 24px 20px;
    line-height: 1.4;
    font-size: 11.5px;
  }}
  header {{
    display: flex;
    justify-content: space-between;
    align-items: baseline;
    border-bottom: 1px solid #E2E6EA;
    padding-bottom: 8px;
    margin-bottom: 12px;
  }}
  h1 {{ font-size: 15.5px; font-weight: 600; letter-spacing: -0.01em; }}
  .meta {{ font-size: 10.5px; color: #5C6670; }}
  .badge {{
    display: inline-block;
    padding: 1px 6px;
    border-radius: 3px;
    font-size: 10px;
    font-weight: 600;
    letter-spacing: 0.03em;
  }}
  .badge.pass {{ background: #DCFCE7; color: #166534; }}
  .badge.fail {{ background: #FEE2E2; color: #991B1B; }}
  .badge.warn {{ background: #FEF3C7; color: #92400E; }}
  .panel {{ margin-bottom: 14px; }}
  .panel-title {{
    font-size: 10.5px;
    font-weight: 600;
    text-transform: uppercase;
    letter-spacing: 0.04em;
    color: #36404A;
    margin-bottom: 5px;
    display: flex;
    justify-content: space-between;
    align-items: center;
  }}
  .panel-title span.unit {{ font-weight: 400; text-transform: none; letter-spacing: 0; color: #6B7785; }}
  svg {{ display: block; width: 100%; height: auto; border: 1px solid #E5E7EB; border-radius: 4px; background: #FFFFFF; }}
  .legend {{
    display: flex;
    flex-wrap: wrap;
    gap: 10px 14px;
    font-size: 10px;
    color: #3E4852;
    margin-top: 6px;
  }}
  .leg {{ display: inline-flex; align-items: center; gap: 5px; }}
  .sw {{ display: inline-block; width: 16px; height: 2px; }}
  .sw-blk {{ background: #111827; height: 2.2px; }}
  .sw-blu {{ background: #1D4ED8; height: 2.8px; }}
  .sw-teal {{ border-top: 1.6px dashed #0F766E; }}
  .sw-red {{ background: #DC2626; height: 2px; }}
  .sw-sky {{ background: #0284C7; height: 2.4px; }}
  .sw-amb {{ background: #D97706; height: 2px; }}
  .sw-pkt {{ border-top: 1.4px dashed #64748B; }}
  .sw-tng {{ width: 11px; height: 8px; background: #CBD5E1; border: 1px solid #475569; }}
  .sw-scr {{ width: 11px; height: 8px; background: rgba(124,58,237,0.22); border: 1px dashed #6D28D9; }}
  table {{ width: 100%; border-collapse: collapse; font-size: 10px; margin-top: 4px; }}
  th, td {{ border-bottom: 1px solid #E5E7EB; padding: 4px 5px; text-align: right; }}
  th:first-child, td:first-child {{ text-align: left; }}
  th {{ color: #4B5563; font-weight: 600; background: #F9FAFB; }}
  .grid2 {{ display: grid; grid-template-columns: 1fr 1fr; gap: 10px; }}
  .mini-panel {{ min-width: 0; }}
  .caveat-box {{
    background: #F8FAFC;
    border: 1px solid #E2E8F0;
    border-radius: 4px;
    padding: 8px 10px;
    font-size: 10px;
    color: #334155;
    margin-top: 10px;
  }}
  .caveat-box ul {{ margin-left: 14px; margin-top: 4px; }}
  .caveat-box li {{ margin-bottom: 2px; }}
  footer {{
    margin-top: 10px;
    padding-top: 8px;
    border-top: 1px solid #E5E7EB;
    font-size: 9.5px;
    color: #64748B;
  }}
  code {{ font-family: ui-monospace, SFMono-Regular, Menlo, monospace; font-size: 9px; }}
</style>
</head>
<body>
<header>
  <div>
    <h1>{escape(audit.label)}</h1>
    <div class="meta">Local DIP/IP axes (+Y distal mm, +Z dorsal UP) · Actual B-rep &amp; mesh traces only</div>
  </div>
  <div><span class="badge {badge_cls}">OVERALL: {escape(audit.status)}</span></div>
</header>

<div class="panel">
  <div class="panel-title">
    <span>1. Middle Finger — Side Elevation (Equal 1:1 Scale, Actual vs Frozen Approved)</span>
    <span class="unit">X=0 medial + screws at X=±3.0 mm</span>
  </div>
  {mid_side_svg}
  <div class="legend">
    <span class="leg"><i class="sw sw-blk"></i>Approved outer (middle.csv)</span>
    <span class="leg"><i class="sw sw-blu"></i>Approved nail (+0.14 mm)</span>
    <span class="leg"><i class="sw sw-teal"></i>Approved hard (hard.csv)</span>
    <span class="leg"><i class="sw sw-red"></i>Actual glove exterior</span>
    <span class="leg"><i class="sw sw-sky"></i>Actual nail</span>
    <span class="leg"><i class="sw sw-amb"></i>Actual hard-tip exterior</span>
    <span class="leg"><i class="sw sw-pkt"></i>Actual internal pocket (X=0)</span>
    <span class="leg"><i class="sw sw-tng"></i>Actual metal tongue (X=0)</span>
    <span class="leg"><i class="sw sw-scr"></i>Actual M1.6 screw (X=±3.0)</span>
  </div>
</div>

<div class="panel">
  <div class="panel-title">
    <span>2. Middle Finger — Dorsal Plan Silhouette (Equal 1:1 Scale)</span>
    <span class="unit">Orthographic ±X envelope vs approved plan &amp; squoval nail</span>
  </div>
  {mid_plan_svg}
</div>

<div class="panel">
  <div class="panel-title">
    <span>3. Middle Finger Fidelity vs Frozen Approved Target (mm)</span>
    <span class="unit">Outer tol ±{audit.tolerances['outer_medial_mm']:.2f} mm · Plan tol ±{audit.tolerances['outer_plan_mm']:.2f} mm</span>
  </div>
  <table>
    <thead><tr><th>Contour Comparison</th><th>Max Signed (mm)</th><th>At Y (mm)</th><th>RMS (mm)</th><th>Samples</th></tr></thead>
    <tbody>{''.join(mid_rows) if mid_rows else '<tr><td colspan="5">No middle comparison data</td></tr>'}</tbody>
  </table>
  <p style="margin-top:5px;font-size:10px;color:#475569;">{escape(nail_summary)}</p>
</div>

<div class="panel">
  <div class="panel-title">
    <span>4. Per-Digit Metrology &amp; True 3D Clearances (mm)</span>
    <span class="unit">PETG 3D min ≥ {audit.tolerances['petg_wall_min_3d_mm']:.2f} · Cover 3D min ≥ {audit.tolerances['glove_wall_min_3d_mm']:.2f}</span>
  </div>
  <table>
    <thead>
      <tr>
        <th>Digit</th><th>L3</th><th>Hard Reach (Δ)</th><th>Glove Reach (Δ)</th>
        <th>Apex Z / Bias</th><th>R_lip</th><th>3D PETG All/Roof</th><th>3D Cover Min</th><th>Status</th>
      </tr>
    </thead>
    <tbody>{''.join(digit_rows)}</tbody>
  </table>
</div>

<div class="panel">
  <div class="panel-title">
    <span>5. Other Digits — Actual Local Side Elevations (Equal 1:1 Scale)</span>
    <span class="unit">Real B-rep &amp; mesh intersections in each digit's DIP/IP frame</span>
  </div>
  <div class="grid2">{''.join(other_panels)}</div>
</div>

<div class="caveat-box">
  <strong>Engineering Caveats &amp; 3D Clearance Scope:</strong>
  <ul>{''.join(f'<li>{escape(c)}</li>' for c in all_caveats)}</ul>
</div>

<footer>
  Approved target authority: <code>{escape(audit.approved['source_label'])}</code>
  (digest verified: <strong>{audit.approved['digest_verified']}</strong>) · {digests_html}
</footer>
</body>
</html>
"""


def write_audit_outputs(audit: AuditResult, target: ApprovedTarget, out_dir: Path) -> dict[str, Path]:
    """Write audit.json and audit.html (728pt standalone) into out_dir."""
    out_dir.mkdir(parents=True, exist_ok=True)
    json_path = out_dir / "audit.json"
    html_path = out_dir / "audit.html"
    json_path.write_text(json.dumps(audit.to_json_dict(), indent=2) + "\n")
    html_path.write_text(render_html(audit, target))
    return {"json": json_path, "html": html_path}


def _compact_side_svg(
    dm: DigitMetrics,
    target: ApprovedTarget,
    blunt: DigitMetrics | None,
    *,
    width: int = 352,
    y_range: tuple[float, float] = (8.0, 27.2),
    z_range: tuple[float, float] = (-10.0, 9.2),
) -> str:
    """Compact equal-scale (1:1 mm) side elevation SVG for T3-native profile.html."""
    pad_l, pad_r, pad_t, pad_b = 30.0, 8.0, 10.0, 22.0
    y0, y1 = y_range
    z0, z1 = z_range
    scale = (width - pad_l - pad_r) / (y1 - y0)  # identical px/mm on Y and Z
    plot_h = (z1 - z0) * scale
    height = int(round(pad_t + plot_h + pad_b))
    ox = pad_l - y0 * scale
    oy = pad_t + z1 * scale

    parts: list[str] = [
        f'<svg viewBox="0 0 {width} {height}" xmlns="http://www.w3.org/2000/svg" role="img" aria-label="Side elevation equal scale">',
        f'<defs><clipPath id="cs"><rect x="{pad_l:.1f}" y="{pad_t:.1f}" width="{width - pad_l - pad_r:.1f}" height="{plot_h:.1f}"/></clipPath></defs>',
        '<g stroke="var(--grid)" stroke-width="1">',
    ]
    for yt in range(10, int(y1) + 1, 5):
        x = ox + yt * scale
        parts.append(f'<line x1="{x:.1f}" y1="{pad_t:.1f}" x2="{x:.1f}" y2="{pad_t + plot_h:.1f}"/>')
    for zt in (-5, 0, 5):
        yy = oy - zt * scale
        parts.append(f'<line x1="{pad_l:.1f}" y1="{yy:.1f}" x2="{width - pad_r:.1f}" y2="{yy:.1f}"/>')
    parts.append("</g>")
    parts.append(
        f'<line x1="{pad_l:.1f}" y1="{oy:.1f}" x2="{width - pad_r:.1f}" y2="{oy:.1f}" '
        'stroke="var(--axis)" stroke-width="0.9" stroke-dasharray="3 3"/>'
    )
    parts.append('<g clip-path="url(#cs)">')

    # 1. Previous blunt outline (thin dashed)
    if blunt is not None:
        for lp in blunt.traces.glove_exterior_yz:
            s = _poly_str(lp, scale, scale, ox, oy)
            if s:
                parts.append(
                    f'<polyline points="{s}" fill="none" stroke="var(--blunt)" stroke-width="1.25" stroke-dasharray="4 3"/>'
                )

    # 2. Approved black outer target & blue approved nail
    o_s = _envelope_poly_str(
        target.outer_y, target.outer_z_dorsal, target.outer_z_palmar, scale, scale, ox, oy
    )
    if o_s:
        parts.append(f'<polyline points="{o_s}" fill="none" stroke="var(--approved)" stroke-width="1.85"/>')
    n_ref = np.column_stack([target.nail_y, target.nail_z])
    n_ref_s = _poly_str(n_ref, scale, scale, ox, oy)
    if n_ref_s:
        parts.append(
            f'<polyline points="{n_ref_s}" fill="none" stroke="#2563EB" stroke-width="1.6" stroke-dasharray="3 2"/>'
        )

    # 3. Actual Plate cover inner cavity (faint dashed) & exterior (solid teal)
    tr = dm.traces
    for lp in tr.glove_interior_yz:
        s = _poly_str(lp, scale, scale, ox, oy)
        if s:
            parts.append(
                f'<polyline points="{s}" fill="none" stroke="#0D9488" stroke-opacity="0.35" stroke-width="1.0" stroke-dasharray="2.5 2"/>'
            )
    for lp in tr.glove_exterior_yz:
        s = _poly_str(lp, scale, scale, ox, oy)
        if s:
            parts.append(f'<polyline points="{s}" fill="none" stroke="#0D9488" stroke-width="2.1"/>')

    # 4. Actual independent Plate nail (coloured orange path + translucent cross-section)
    for lp in tr.nail_section_yz:
        s = _poly_str(lp, scale, scale, ox, oy)
        if s:
            parts.append(
                f'<polygon points="{s}" fill="#EA580C" fill-opacity="0.20" stroke="#EA580C" stroke-width="0.9"/>'
            )
    if len(tr.nail_yz) >= 2:
        ns = _poly_str(tr.nail_yz, scale, scale, ox, oy)
        parts.append(f'<polyline points="{ns}" fill="none" stroke="#EA580C" stroke-width="2.3"/>')

    parts.append("</g>")
    parts.append(f'<rect x="{pad_l:.1f}" y="{pad_t:.1f}" width="{width - pad_l - pad_r:.1f}" height="{plot_h:.1f}" fill="none" stroke="var(--border)" stroke-width="1"/>')

    # Clean non-overlapping axis ticks
    parts.append('<g font-size="9" fill="var(--muted)" font-family="ui-monospace, SFMono-Regular, Menlo, monospace">')
    for yt in (10, 15, 20, 25):
        x = ox + yt * scale
        parts.append(f'<text x="{x:.1f}" y="{pad_t + plot_h + 12:.1f}" text-anchor="middle">{yt}</text>')
    for zt in (-5, 0, 5):
        yy = oy - zt * scale + 3.0
        lbl = f"{zt:+d}" if zt != 0 else "0"
        parts.append(f'<text x="{pad_l - 5:.1f}" y="{yy:.1f}" text-anchor="end">{lbl}</text>')
    parts.append(f'<text x="{width - pad_r:.1f}" y="{height - 2:.1f}" text-anchor="end" font-size="8.5">+Y distal (mm) · +Z dorsal ↑</text>')
    parts.append("</g></svg>")
    return "\n".join(parts)


def _compact_plan_svg(
    dm: DigitMetrics,
    target: ApprovedTarget,
    blunt: DigitMetrics | None,
    *,
    width: int = 352,
    y_range: tuple[float, float] = (8.0, 27.2),
    x_range: tuple[float, float] = (-10.8, 10.8),
) -> str:
    """Compact equal-scale (1:1 mm) dorsal plan SVG for T3-native profile.html."""
    pad_l, pad_r, pad_t, pad_b = 30.0, 8.0, 10.0, 22.0
    y0, y1 = y_range
    x0, x1 = x_range
    scale = (width - pad_l - pad_r) / (y1 - y0)  # identical px/mm on Y and X
    plot_h = (x1 - x0) * scale
    height = int(round(pad_t + plot_h + pad_b))
    ox = pad_l - y0 * scale
    oy = pad_t + x1 * scale

    parts: list[str] = [
        f'<svg viewBox="0 0 {width} {height}" xmlns="http://www.w3.org/2000/svg" role="img" aria-label="Dorsal plan equal scale">',
        f'<defs><clipPath id="cp"><rect x="{pad_l:.1f}" y="{pad_t:.1f}" width="{width - pad_l - pad_r:.1f}" height="{plot_h:.1f}"/></clipPath></defs>',
        '<g stroke="var(--grid)" stroke-width="1">',
    ]
    for yt in range(10, int(y1) + 1, 5):
        x = ox + yt * scale
        parts.append(f'<line x1="{x:.1f}" y1="{pad_t:.1f}" x2="{x:.1f}" y2="{pad_t + plot_h:.1f}"/>')
    for xt in (-10, -5, 0, 5, 10):
        yy = oy - xt * scale
        parts.append(f'<line x1="{pad_l:.1f}" y1="{yy:.1f}" x2="{width - pad_r:.1f}" y2="{yy:.1f}"/>')
    parts.append("</g>")
    parts.append(
        f'<line x1="{pad_l:.1f}" y1="{oy:.1f}" x2="{width - pad_r:.1f}" y2="{oy:.1f}" '
        'stroke="var(--axis)" stroke-width="0.9" stroke-dasharray="3 3"/>'
    )
    parts.append('<g clip-path="url(#cp)">')

    # 1. Previous blunt plan outline (thin dashed)
    if blunt is not None and len(blunt.traces.plan_y) and len(blunt.traces.glove_plan_xmax):
        bp = _envelope_poly_str(
            blunt.traces.plan_y, blunt.traces.glove_plan_xmax, blunt.traces.glove_plan_xmin, scale, scale, ox, oy
        )
        if bp:
            parts.append(
                f'<polyline points="{bp}" fill="none" stroke="var(--blunt)" stroke-width="1.25" stroke-dasharray="4 3"/>'
            )

    # 2. Approved black plan & approved blue squoval nail
    ap = _envelope_poly_str(
        target.outer_y, target.outer_half_width, -target.outer_half_width, scale, scale, ox, oy
    )
    if ap:
        parts.append(f'<polyline points="{ap}" fill="none" stroke="var(--approved)" stroke-width="1.85"/>')
    np_pts = np.column_stack([target.nail_plan_y, target.nail_plan_x])
    np_s = _poly_str(np.vstack([np_pts, np_pts[:1]]), scale, scale, ox, oy)
    if np_s:
        parts.append(
            f'<polygon points="{np_s}" fill="#2563EB" fill-opacity="0.07" stroke="#2563EB" stroke-width="1.4" stroke-dasharray="3 2"/>'
        )

    # 3. Actual Plate cover plan (teal)
    tr = dm.traces
    if len(tr.plan_y) and len(tr.glove_plan_xmax):
        gp = _envelope_poly_str(tr.plan_y, tr.glove_plan_xmax, tr.glove_plan_xmin, scale, scale, ox, oy)
        if gp:
            parts.append(f'<polyline points="{gp}" fill="none" stroke="#0D9488" stroke-width="2.0"/>')

    # 4. Actual independent Plate nail plan (orange, asymmetric)
    if len(tr.nail_plan_y) and len(tr.nail_plan_xmax):
        np_act = _envelope_poly_str(
            tr.nail_plan_y, tr.nail_plan_xmax, tr.nail_plan_xmin, scale, scale, ox, oy
        )
        if np_act:
            parts.append(
                f'<polygon points="{np_act}" fill="#EA580C" fill-opacity="0.16" stroke="#EA580C" stroke-width="2.0"/>'
            )

    parts.append("</g>")
    parts.append(f'<rect x="{pad_l:.1f}" y="{pad_t:.1f}" width="{width - pad_l - pad_r:.1f}" height="{plot_h:.1f}" fill="none" stroke="var(--border)" stroke-width="1"/>')

    parts.append('<g font-size="9" fill="var(--muted)" font-family="ui-monospace, SFMono-Regular, Menlo, monospace">')
    for yt in (10, 15, 20, 25):
        x = ox + yt * scale
        parts.append(f'<text x="{x:.1f}" y="{pad_t + plot_h + 12:.1f}" text-anchor="middle">{yt}</text>')
    for xt in (-10, -5, 0, 5, 10):
        yy = oy - xt * scale + 3.0
        lbl = f"{xt:+d}" if xt != 0 else "0"
        parts.append(f'<text x="{pad_l - 5:.1f}" y="{yy:.1f}" text-anchor="end">{lbl}</text>')
    parts.append(f'<text x="{width - pad_r:.1f}" y="{height - 2:.1f}" text-anchor="end" font-size="8.5">+Y distal (mm) · ±X lateral</text>')
    parts.append("</g></svg>")
    return "\n".join(parts)


def render_compact_profile_html(
    dm: DigitMetrics,
    target: ApprovedTarget,
    blunt: DigitMetrics | None = None,
    *,
    title: str = "Middle Fingertip — Plate Outer Cover & Nail vs Approved Target",
    scope_note: str = "Evaluates Plate outer shape only (plate_middle_dip_cup + plate_middle_dip_nail, neutral); internal hard tips, seating & 3D clearance pending.",
) -> str:
    """Compact 728px transparent T3-native HTML (target height ~500-560px) with 1:1 equal-scale SVGs."""
    side_svg = _compact_side_svg(dm, target, blunt)
    plan_svg = _compact_plan_svg(dm, target, blunt)

    og = dm.metrics.get("outer_glove", {})
    nail = dm.metrics.get("nail", {})
    ova = dm.metrics.get("outer_vs_approved_middle_csv", {})
    pal = ova.get("palmar_vs_black_outer") or {}
    ndev = ova.get("nail_dorsal_vs_approved_nail") or {}
    lip = ova.get("cover_lip_distal_of_nail") or {}
    pl_cup = ova.get("plan_half_width") or {}
    pl_comp = ova.get("plan_half_width_composite") or {}

    return f"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>{escape(title)}</title>
<style>
  :root {{
    color-scheme: light dark;
    --fg: var(--text-primary, #14171A);
    --muted: var(--text-secondary, #5C6670);
    --border: var(--border-subtle, rgba(128, 128, 128, 0.24));
    --grid: var(--border-subtle, rgba(128, 128, 128, 0.13));
    --axis: var(--text-muted, rgba(128, 128, 128, 0.48));
    --approved: var(--text-primary, #111827);
    --blunt: #94A3B8;
  }}
  @media (prefers-color-scheme: dark) {{
    :root {{
      --fg: var(--text-primary, #ECEFF4);
      --muted: var(--text-secondary, #9CA3AF);
      --approved: var(--text-primary, #F3F4F6);
    }}
  }}
  * {{ box-sizing: border-box; margin: 0; padding: 0; }}
  html, body {{
    background: transparent;
    color: var(--fg);
    font-family: -apple-system, BlinkMacSystemFont, "Inter", "Segoe UI", Roboto, sans-serif;
    width: 100%;
    max-width: 728px;
    font-size: 11px;
    line-height: 1.35;
  }}
  .head {{
    display: flex;
    justify-content: space-between;
    align-items: baseline;
    gap: 8px;
    margin-bottom: 6px;
  }}
  .title {{ font-size: 13px; font-weight: 600; letter-spacing: -0.01em; }}
  .scale-tag {{ font-size: 10px; color: var(--muted); white-space: nowrap; }}
  .charts {{
    display: grid;
    grid-template-columns: 1fr 1fr;
    gap: 12px;
    align-items: start;
  }}
  @media (max-width: 540px) {{
    .charts {{ grid-template-columns: 1fr; }}
  }}
  .fig-cap {{
    font-size: 10px;
    font-weight: 600;
    color: var(--muted);
    margin-bottom: 3px;
    display: flex;
    justify-content: space-between;
  }}
  svg {{ display: block; width: 100%; height: auto; }}
  .legend {{
    display: flex;
    flex-wrap: wrap;
    gap: 6px 12px;
    font-size: 10px;
    color: var(--muted);
    margin-top: 7px;
  }}
  .leg {{ display: inline-flex; align-items: center; gap: 5px; }}
  .sw {{ display: inline-block; width: 14px; height: 2px; }}
  .sw-app {{ background: var(--approved); height: 2px; }}
  .sw-anail {{ border-top: 1.8px dashed #2563EB; }}
  .sw-blunt {{ border-top: 1.4px dashed var(--blunt); }}
  .sw-cov {{ background: #0D9488; height: 2.2px; }}
  .sw-pnail {{ background: #EA580C; height: 2.4px; }}
  .stats {{
    display: grid;
    grid-template-columns: 1fr 1fr;
    gap: 4px 14px;
    margin-top: 7px;
    padding-top: 6px;
    border-top: 1px solid var(--border);
    font-size: 10px;
    color: var(--muted);
    font-variant-numeric: tabular-nums;
  }}
  @media (max-width: 540px) {{
    .stats {{ grid-template-columns: 1fr; }}
  }}
  .stats strong {{ color: var(--fg); font-weight: 600; }}
  .scope {{
    margin-top: 5px;
    font-size: 9.5px;
    color: var(--muted);
  }}
</style>
</head>
<body>
  <div class="head">
    <div class="title">{escape(title)}</div>
    <div class="scale-tag">1:1 equal scale (mm) · DIP origin</div>
  </div>
  <div class="charts">
    <div>
      <div class="fig-cap"><span>Side Elevation (X=0)</span><span>Dorsal +Z ↑</span></div>
      {side_svg}
    </div>
    <div>
      <div class="fig-cap"><span>Dorsal Plan (±X Envelope)</span><span>Asymmetric Nail</span></div>
      {plan_svg}
    </div>
  </div>
  <div class="legend">
    <span class="leg"><i class="sw sw-app"></i>Approved target (middle.csv)</span>
    <span class="leg"><i class="sw sw-anail"></i>Approved nail (+0.14)</span>
    <span class="leg"><i class="sw sw-blunt"></i>Prior blunt (shell.py)</span>
    <span class="leg"><i class="sw sw-cov"></i>Actual Plate cover (cup)</span>
    <span class="leg"><i class="sw sw-pnail"></i>Actual Plate nail (independent)</span>
  </div>
  <div class="stats">
    <div><strong>Side:</strong> Reach {_fmt(og.get('reach_mm'), 3)} ({_fmt(og.get('reach_error_mm'), 3, signed=True)}), Apex Z {_fmt(og.get('apex_z_mm'), 3, signed=True)} (bias {_fmt(og.get('dorsal_bias_pct'), 1, '%')}), R<sub>lip</sub> {_fmt(og.get('r_lip_mm'), 2)} · Palmar max {_fmt(pal.get('max_signed_mm'), 3, signed=True)} @ Y={_fmt(pal.get('max_at_y_mm'), 2)} (RMS {_fmt(pal.get('rms_mm'), 3)})</div>
    <div><strong>Nail &amp; Plan:</strong> Nail max {_fmt(ndev.get('max_signed_mm'), 3, signed=True)} (RMS {_fmt(ndev.get('rms_mm'), 3)}, Y {_fmt(nail.get('y_min_mm'), 2)}–{_fmt(nail.get('y_max_mm'), 2)}, reveal {_fmt(nail.get('distal_reveal_mm'), 2)}), Lip max {_fmt(lip.get('max_signed_mm'), 3, signed=True)} · Plan cup max {_fmt(pl_cup.get('max_signed_mm'), 3, signed=True)} / comp {_fmt(pl_comp.get('max_signed_mm'), 3, signed=True)}, nail lean {_fmt(nail.get('lateral_lean_median_mm'), 3, signed=True)}</div>
  </div>
  <div class="scope">{escape(scope_note)}</div>
</body>
</html>
"""

