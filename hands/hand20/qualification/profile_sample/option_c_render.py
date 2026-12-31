"""Render verified true 1:1 paper template (PDF + PNG) and Kobra X plate review for Option C middle fingertip.

Guarantees exact 1:1 physical scale in exported PDF vector coordinates (1 pt = 25.4/72 mm)
and in rendered PNG at declared DPI (no auto-crop / no bbox_inches='tight'), verified by
parsing the exported PDF vector stream and rasterized pixel spans.

PASSIVE LOOK SAMPLE ONLY — no functional, kerf, safety, or product claims.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import re
import sys
import zlib
from pathlib import Path
from typing import Any

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.collections import PolyCollection
from matplotlib.patches import Rectangle
import numpy as np
import trimesh

HAND20_ROOT = Path(__file__).resolve().parents[2]
if str(HAND20_ROOT) not in sys.path:
    sys.path.insert(0, str(HAND20_ROOT))

from qualification.profile_sample.option_c_build import SPEC, build_option_c_evaluators  # noqa: E402
from qualification.profile_sample.option_c_verify import _reconstruct_anatomical_tip  # noqa: E402
from verification.fingertips.option_c import load_option_c_reference  # noqa: E402

MM_PER_INCH = 25.4
PT_PER_MM = 72.0 / MM_PER_INCH
# A4 landscape (297 x 210 mm); all drawn content kept within A4 ∩ US Letter safe area (255 x 185 mm)
PAGE_W_MM = 297.0
PAGE_H_MM = 210.0


def _add_scaled_axes(
    fig: plt.Figure,
    x0_mm: float,
    y0_mm: float,
    xlim_mm: tuple[float, float],
    ylim_mm: tuple[float, float],
    scale: float = 1.0,
) -> plt.Axes:
    """Create axes where 1.0 data unit == `scale` physical mm on the exported PDF/PNG page."""
    w_mm = (xlim_mm[1] - xlim_mm[0]) * scale
    h_mm = (ylim_mm[1] - ylim_mm[0]) * scale
    ax = fig.add_axes([x0_mm / PAGE_W_MM, y0_mm / PAGE_H_MM, w_mm / PAGE_W_MM, h_mm / PAGE_H_MM])
    ax.set_xlim(*xlim_mm)
    ax.set_ylim(*ylim_mm)
    ax.set_aspect("equal", adjustable="box")
    return ax


def _render_shaded(ax, mesh: trimesh.Trimesh, view_mat: np.ndarray, light_dir: np.ndarray, base_rgb=(0.86, 0.87, 0.89)):
    verts = mesh.vertices @ view_mat.T
    tris = verts[mesh.faces]
    normals = mesh.face_normals @ view_mat.T
    front = normals[:, 2] > -0.05
    tris, normals = tris[front], normals[front]
    order = np.argsort(tris[:, :, 2].mean(axis=1))
    tris, normals = tris[order], normals[order]
    ld = light_dir / np.linalg.norm(light_dir)
    shade = 0.28 + 0.67 * np.clip(normals @ ld, 0.0, 1.0)
    colors = np.column_stack([np.clip(base_rgb[i] * shade, 0.0, 1.0) for i in range(3)])
    ax.add_collection(PolyCollection(tris[:, :, :2], facecolors=colors, edgecolors="none", antialiased=False))
    xs, ys = tris[:, :, 0], tris[:, :, 1]
    pad = max(xs.max() - xs.min(), ys.max() - ys.min()) * 0.08
    ax.set_xlim(xs.min() - pad, xs.max() + pad)
    ax.set_ylim(ys.min() - pad, ys.max() + pad)
    ax.set_aspect("equal", adjustable="box")
    ax.grid(True, lw=0.35, color="#dddddd")
    ax.set_axisbelow(True)


def _rot_iso(azim_deg: float, elev_deg: float) -> np.ndarray:
    az, el = np.radians(azim_deg), np.radians(elev_deg)
    rz = np.array([[np.cos(az), -np.sin(az), 0], [np.sin(az), np.cos(az), 0], [0, 0, 1]])
    rx = np.array([[1, 0, 0], [0, np.cos(el), -np.sin(el)], [0, np.sin(el), np.cos(el)]])
    return rx @ rz


def _extract_pdf_streams(pdf_bytes: bytes) -> list[str]:
    """Decompress all FlateDecode streams in a matplotlib-generated PDF."""
    streams: list[str] = []
    for m in re.finditer(rb"stream\r?\n(.*?)\r?\nendstream", pdf_bytes, flags=re.S):
        raw = m.group(1)
        try:
            streams.append(zlib.decompress(raw).decode("latin-1", errors="ignore"))
        except zlib.error:
            streams.append(raw.decode("latin-1", errors="ignore"))
    return streams


def verify_pdf_and_png_1to1(
    pdf_path: Path,
    png_path: Path,
    expected_l3_mm: float,
    expected_max_w_mm: float,
    layout: dict[str, Any],
    dpi: int = 200,
) -> dict[str, Any]:
    """Independently verify true 1:1 physical units in PDF vector paths AND rendered PNG pixels."""
    pdf_bytes = pdf_path.read_bytes()
    mb = re.search(rb"/MediaBox\s*\[\s*([0-9.\-]+)\s+([0-9.\-]+)\s+([0-9.\-]+)\s+([0-9.\-]+)\s*\]", pdf_bytes)
    if not mb:
        raise RuntimeError("Could not parse PDF /MediaBox")
    mb_w_mm = (float(mb.group(3)) - float(mb.group(1))) / PT_PER_MM
    mb_h_mm = (float(mb.group(4)) - float(mb.group(2))) / PT_PER_MM

    # Parse all vector path bounding boxes (in physical mm) from decompressed PDF streams
    streams = _extract_pdf_streams(pdf_bytes)
    path_boxes_mm: list[tuple[float, float, float, float]] = []
    for txt in streams:
        # Split on path-painting operators (S, s, f, F, f*, B, B*, b, b*)
        cur_pts: list[tuple[float, float]] = []
        for line in txt.splitlines():
            toks = line.strip().split()
            if not toks:
                continue
            op = toks[-1]
            if op in ("m", "l") and len(toks) >= 3:
                try:
                    cur_pts.append((float(toks[-3]) / PT_PER_MM, float(toks[-2]) / PT_PER_MM))
                except ValueError:
                    pass
            elif op == "re" and len(toks) >= 5:
                try:
                    rx, ry, rw, rh = [float(toks[i]) / PT_PER_MM for i in (-5, -4, -3, -2)]
                    path_boxes_mm.append((min(rx, rx + rw), min(ry, ry + rh), max(rx, rx + rw), max(ry, ry + rh)))
                except ValueError:
                    pass
            elif op in ("S", "s", "f", "F", "f*", "B", "B*", "b", "b*", "n"):
                if len(cur_pts) >= 2:
                    xs = [p[0] for p in cur_pts]
                    ys = [p[1] for p in cur_pts]
                    path_boxes_mm.append((min(xs), min(ys), max(xs), max(ys)))
                cur_pts = []

    def _find_in_region(rx0: float, ry0: float, rx1: float, ry1: float, min_span: float = 5.0):
        hits = [
            b for b in path_boxes_mm
            if b[0] >= rx0 - 1.0 and b[1] >= ry0 - 1.0 and b[2] <= rx1 + 1.0 and b[3] <= ry1 + 1.0
            and max(b[2] - b[0], b[3] - b[1]) >= min_span
        ]
        if not hits:
            raise RuntimeError(f"No PDF vector paths found in region [{rx0},{ry0},{rx1},{ry1}]")
        return hits

    # 1. Measure 1:1 Side Profile vector span in PDF
    sb = layout["side_1to1_box_mm"]
    side_hits = _find_in_region(*sb, min_span=20.0)
    # Largest X-span path inside side box is the full 0..L3 silhouette outline
    side_best = max(side_hits, key=lambda b: b[2] - b[0])
    pdf_side_l3_mm = side_best[2] - side_best[0]

    # Measure 10 mm tick interval (Y=10 to Y=20) inside side box
    y10_x = layout["side_origin_mm"][0] + 10.0
    y20_x = layout["side_origin_mm"][0] + 20.0
    vert_ticks = [
        0.5 * (b[0] + b[2])
        for b in path_boxes_mm
        if sb[0] - 0.5 <= b[0] <= sb[2] + 0.5 and sb[1] - 0.5 <= b[1] <= sb[3] + 0.5
        and (b[2] - b[0]) < 0.25 and 1.2 <= (b[3] - b[1]) <= 3.5
    ]
    t10 = min(vert_ticks, key=lambda x: abs(x - y10_x))
    t20 = min(vert_ticks, key=lambda x: abs(x - y20_x))
    pdf_tick_10_to_20_mm = abs(t20 - t10)

    # 2. Measure 1:1 Plan Outline vector span (L3 & max_width) in PDF
    pb = layout["plan_1to1_box_mm"]
    plan_hits = _find_in_region(*pb, min_span=20.0)
    plan_best = max(plan_hits, key=lambda b: (b[2] - b[0]) + (b[3] - b[1]))
    pdf_plan_l3_mm = plan_best[2] - plan_best[0]
    pdf_plan_w_mm = plan_best[3] - plan_best[1]

    # 3. Measure Horizontal 50 mm bar & Vertical 50 mm bar in PDF
    hb = layout["hbar_box_mm"]
    h_hits = _find_in_region(*hb, min_span=45.0)
    pdf_hbar_mm = max(b[2] - b[0] for b in h_hits)

    vb = layout["vbar_box_mm"]
    v_hits = _find_in_region(*vb, min_span=45.0)
    pdf_vbar_mm = max(b[3] - b[1] for b in v_hits)

    # 4. Verify rendered PNG at declared DPI (pixel-level measurement of dark ink inside each region)
    img = plt.imread(str(png_path))
    img_h, img_w = img.shape[0], img.shape[1]
    px_per_mm = dpi / MM_PER_INCH
    png_w_mm = img_w / px_per_mm
    png_h_mm = img_h / px_per_mm
    gray = img[..., :3].mean(axis=2) if img.ndim == 3 else img
    ink = gray < 0.35  # dark outline / black bar pixels

    def _measure_png_ink(rx0: float, ry0: float, rx1: float, ry1: float) -> tuple[float, float]:
        c0 = max(0, int(round(rx0 * px_per_mm)))
        c1 = min(img_w, int(round(rx1 * px_per_mm)))
        # Image row 0 is top (y = PAGE_H_MM)
        r0 = max(0, int(round((PAGE_H_MM - ry1) * px_per_mm)))
        r1 = min(img_h, int(round((PAGE_H_MM - ry0) * px_per_mm)))
        sub = ink[r0:r1, c0:c1]
        ys_i, xs_i = np.where(sub)
        if len(xs_i) < 2:
            raise RuntimeError(f"No dark ink found in PNG region [{rx0},{ry0},{rx1},{ry1}]")
        # Subtract 1 px nominal stroke width when converting pixel span to centerline mm
        w_px = float(xs_i.max() - xs_i.min())
        h_px = float(ys_i.max() - ys_i.min())
        return w_px / px_per_mm, h_px / px_per_mm

    png_side_l3_mm, _ = _measure_png_ink(*sb)
    png_plan_l3_mm, png_plan_w_mm = _measure_png_ink(*pb)
    png_hbar_mm, _ = _measure_png_ink(*hb)
    _, png_vbar_mm = _measure_png_ink(*vb)

    def _chk(measured: float, expected: float, tol: float) -> dict[str, Any]:
        delta = measured - expected
        return {
            "expected_mm": round(expected, 4),
            "measured_mm": round(measured, 4),
            "delta_mm": round(delta, 4),
            "tol_mm": tol,
            "passed": abs(delta) <= tol,
        }

    checks = {
        "pdf_mediabox_w": _chk(mb_w_mm, PAGE_W_MM, 0.05),
        "pdf_mediabox_h": _chk(mb_h_mm, PAGE_H_MM, 0.05),
        "pdf_1to1_side_L3": _chk(pdf_side_l3_mm, expected_l3_mm, 0.05),
        "pdf_1to1_tick_10_to_20": _chk(pdf_tick_10_to_20_mm, 10.0, 0.05),
        "pdf_1to1_plan_L3": _chk(pdf_plan_l3_mm, expected_l3_mm, 0.05),
        "pdf_1to1_plan_width": _chk(pdf_plan_w_mm, expected_max_w_mm, 0.05),
        "pdf_50mm_hbar": _chk(pdf_hbar_mm, 50.0, 0.05),
        "pdf_50mm_vbar": _chk(pdf_vbar_mm, 50.0, 0.05),
        "png_page_w_at_dpi": _chk(png_w_mm, PAGE_W_MM, 0.25),
        "png_page_h_at_dpi": _chk(png_h_mm, PAGE_H_MM, 0.25),
        "png_1to1_side_L3": _chk(png_side_l3_mm, expected_l3_mm, 0.35),
        "png_1to1_plan_L3": _chk(png_plan_l3_mm, expected_l3_mm, 0.35),
        "png_1to1_plan_width": _chk(png_plan_w_mm, expected_max_w_mm, 0.35),
        "png_50mm_hbar": _chk(png_hbar_mm, 50.0, 0.35),
        "png_50mm_vbar": _chk(png_vbar_mm, 50.0, 0.35),
    }
    all_ok = all(v["passed"] for v in checks.values())
    return {
        "dpi": dpi,
        "all_passed": all_ok,
        "pdf_sha256": hashlib.sha256(pdf_bytes).hexdigest(),
        "png_sha256": hashlib.sha256(png_path.read_bytes()).hexdigest(),
        "checks": checks,
    }


def render_option_c_template(
    out_dir: Path,
    template_out_dir: Path | None = None,
    dpi: int = 200,
) -> dict[str, Any]:
    """Render verified true 1:1 paper template (PDF + PNG) and return verification report."""
    ref = load_option_c_reference("middle", verify_digests=True)
    eval_outer, y_cover_start, l3, apex_z = build_option_c_evaluators(ref)
    max_w_ref = float(ref.measured["max_width_mm"])

    target_dir = out_dir if template_out_dir is None else template_out_dir
    target_dir.mkdir(parents=True, exist_ok=True)

    # Exact A4 landscape figure in physical inches (no tight-bbox crop!)
    fig = plt.figure(figsize=(PAGE_W_MM / MM_PER_INCH, PAGE_H_MM / MM_PER_INCH), dpi=dpi)
    fig.patch.set_facecolor("#FFFFFF")

    # Subtle page-header text (all inside A4 ∩ Letter 255 x 185 mm safe area: x in [21, 276], y in [12.5, 197.5])
    fig.text(
        24.0 / PAGE_W_MM, 192.0 / PAGE_H_MM,
        "HAND20 Slim Option C Middle Fingertip — 1:1 Paper Template (PASSIVE LOOK SAMPLE ONLY)",
        fontsize=11.5, fontweight="bold", color="#000000", ha="left", va="top",
    )
    fig.text(
        24.0 / PAGE_W_MM, 185.5 / PAGE_H_MM,
        "Print at 100% / Actual Size (no fit-to-page). Verify both 50 mm X/Y bars before use. Safe for A4 & US Letter.",
        fontsize=8.2, color="#000000", ha="left", va="top",
    )

    ys = np.linspace(0.0, l3, 240)
    zd, zp, hw = eval_outer(ys)
    # Closed 1:1 side & plan contours
    side_x = np.r_[ys, ys[::-1], ys[0]]
    side_z = np.r_[zd, zp[::-1], zd[0]]
    plan_x = np.r_[ys, ys[::-1], ys[0]]
    plan_y = np.r_[hw, -hw[::-1], hw[0]]

    # ---- LEFT ZONE: TRUE 1:1 ACTUAL SIZE ----
    # 1. 1:1 Side Profile (exact data mm == page mm; origin at page (42, 132) mm)
    side_x0, side_y0 = 42.0, 132.0
    side_xlim = (-2.0, 32.0)   # 34 mm wide
    side_ylim = (-12.0, 11.0)  # 23 mm tall
    ax_s = _add_scaled_axes(fig, side_x0, side_y0, side_xlim, side_ylim, scale=1.0)
    ax_s.set_facecolor("#FFFFFF"); ax_s.axis("off")
    ax_s.plot(side_x, side_z, color="#000000", lw=1.0)
    # Fine 10 mm scale ticks along bottom edge of side profile (Y=0, 10, 20, L3) for 10 mm PDF check
    for yt in (0.0, 10.0, 20.0, l3):
        ax_s.plot([yt, yt], [-11.5, -9.5], color="#000000", lw=0.7)
    ax_s.plot([y_cover_start, y_cover_start], [-9.3, 8.2], color="#666666", ls=":", lw=0.6)
    fig.text(
        42.0 / PAGE_W_MM, 159.0 / PAGE_H_MM,
        f"1:1 SIDE PROFILE\nL3 = {l3:.3f} mm, apex Z = +{apex_z:.2f} mm",
        fontsize=8.2, fontweight="bold", color="#000000", ha="left", va="bottom",
    )

    # 2. 1:1 Dorsal Plan (exact data mm == page mm; aligned in X directly beneath Side Profile!)
    plan_x0, plan_y0 = 42.0, 88.0
    plan_xlim = (-2.0, 32.0)   # 34 mm wide
    plan_ylim = (-12.0, 12.0)  # 24 mm tall
    ax_p = _add_scaled_axes(fig, plan_x0, plan_y0, plan_xlim, plan_ylim, scale=1.0)
    ax_p.set_facecolor("#FFFFFF"); ax_p.axis("off")
    ax_p.plot(plan_x, plan_y, color="#000000", lw=1.0)
    ok_n = ref.nail_present & np.isfinite(ref.nail_x_min) & np.isfinite(ref.nail_x_max)
    ax_p.plot(ref.y[ok_n], ref.nail_x_max[ok_n], color="#333333", lw=0.75)
    ax_p.plot(ref.y[ok_n], ref.nail_x_min[ok_n], color="#333333", lw=0.75)
    ax_p.plot([y_cover_start, y_cover_start], [-9.6, 9.6], color="#666666", ls=":", lw=0.6)
    fig.text(
        42.0 / PAGE_W_MM, 115.5 / PAGE_H_MM,
        f"1:1 DORSAL PLAN & NAIL\nmax width = {max_w_ref:.3f} mm",
        fontsize=8.2, fontweight="bold", color="#000000", ha="left", va="bottom",
    )

    # 3. Two-Axis 50.0 mm Horizontal & Vertical Scale Verification Bars (exact 1:1!)
    # Horizontal 50 mm bar at page x in [42, 92], y in [42, 46]
    ax_h = _add_scaled_axes(fig, 40.0, 38.0, (-2.0, 54.0), (-4.0, 10.0), scale=1.0)
    ax_h.set_facecolor("#FFFFFF"); ax_h.axis("off")
    ax_h.add_patch(Rectangle((0.0, 0.0), 50.0, 4.0, facecolor="#FFFFFF", edgecolor="#000000", lw=0.9))
    for k in range(5):
        if k % 2 == 0:
            ax_h.add_patch(Rectangle((k * 10.0, 0.0), 10.0, 4.0, facecolor="#000000", edgecolor="#000000", lw=0.5))
    for mm in range(0, 51, 10):
        ax_h.text(mm, -1.2, f"{mm}", ha="center", va="top", fontsize=7.0, color="#000000")
    ax_h.text(25.0, 6.2, "X-AXIS SCALE BAR: 50.0 mm (10 mm steps)", ha="center", va="bottom", fontsize=7.5, fontweight="bold", color="#000000")

    # Vertical 50 mm bar at page x in [24, 28], y in [90, 140]
    ax_v = _add_scaled_axes(fig, 21.0, 88.0, (-3.0, 12.0), (-2.0, 54.0), scale=1.0)
    ax_v.set_facecolor("#FFFFFF"); ax_v.axis("off")
    ax_v.add_patch(Rectangle((0.0, 0.0), 4.0, 50.0, facecolor="#FFFFFF", edgecolor="#000000", lw=0.9))
    for k in range(5):
        if k % 2 == 0:
            ax_v.add_patch(Rectangle((0.0, k * 10.0), 4.0, 10.0, facecolor="#000000", edgecolor="#000000", lw=0.5))
    for mm in range(0, 51, 10):
        ax_v.text(5.4, mm, f"{mm}", ha="left", va="center", fontsize=6.8, color="#000000")
    ax_v.text(2.0, 52.0, "Y 50 mm", ha="center", va="bottom", fontsize=7.2, fontweight="bold", color="#000000")

    # ---- RIGHT ZONE: CLEARLY LABELED 3:1 ENLARGED REFERENCE VIEW (NOT 1:1) ----
    ax_e = _add_scaled_axes(fig, 144.0, 96.0, (-2.0, 34.0), (-12.0, 12.0), scale=3.0)
    ax_e.set_facecolor("#FFFFFF")
    ax_e.fill(side_x, side_z, facecolor="#EFEFEF", edgecolor="#000000", lw=1.1)
    ax_e.axvline(0.0, color="#000000", lw=0.6)
    ax_e.axvline(y_cover_start, color="#444444", ls=":", lw=0.8)
    ax_e.plot([l3], [apex_z], "o", color="#000000", ms=4.0)
    ax_e.annotate(
        f"Apex ({l3:.3f}, +{apex_z:.2f})",
        xy=(l3, apex_z), xytext=(17.0, 9.2),
        fontsize=8.0, fontweight="bold", color="#000000",
        arrowprops=dict(arrowstyle="-|>", color="#000000", lw=0.8),
    )
    ax_e.annotate(
        f"Collar Y={y_cover_start:.2f}",
        xy=(y_cover_start, 8.0), xytext=(1.0, 9.8),
        fontsize=7.5, color="#000000",
        arrowprops=dict(arrowstyle="-", color="#444444", lw=0.7),
    )
    ax_e.grid(True, lw=0.35, color="#CCCCCC")
    ax_e.set_xlabel("Y from DIP (mm)", fontsize=8.0, color="#000000")
    ax_e.set_ylabel("Z (mm)", fontsize=8.0, color="#000000")
    ax_e.tick_params(labelsize=7.5, colors="#000000")
    ax_e.set_title("3:1 ENLARGED REFERENCE VIEW (NOT TO SCALE)", fontsize=9.0, fontweight="bold", color="#000000")

    # Compact black-text dimensions & hold block (bottom right, strictly inside A4 ∩ Letter safe box)
    spec_txt = (
        "OPTION C MIDDLE PASSIVE LOOK SAMPLE (profile214 / template215)\n"
        f"Ref: verification/fingertips/option_c.py | L3={l3:.3f} | Apex=+{apex_z:.2f}\n"
        f"Max W={max_w_ref:.3f} | Nail Y={ref.measured['nail_y_range_mm'][0]:.2f}..{ref.measured['nail_y_range_mm'][1]:.2f} | Collar Y={y_cover_start:.2f} mm\n"
        "Gauges: +0.20 mm clearance, 20x10 mm tabs (Kobra X 0.4 PETG, no supports)\n"
        "HOLD: Passive visual/in-hand look sample ONLY. No kerf/safety/product claims."
    )
    fig.text(
        134.0 / PAGE_W_MM, 72.0 / PAGE_H_MM, spec_txt,
        fontsize=7.0, family="monospace", color="#000000", va="top", ha="left",
        bbox=dict(boxstyle="square,pad=0.5", facecolor="#FFFFFF", edgecolor="#000000", lw=0.7),
    )

    pdf_path = target_dir / "option_c_profile214_template_1to1.pdf"
    png_path = target_dir / "option_c_profile214_template_1to1.png"
    # CRITICAL: NEVER pass bbox_inches='tight' — preserve exact physical MediaBox!
    fig.savefig(pdf_path, dpi=dpi)
    fig.savefig(png_path, dpi=dpi)
    plt.close(fig)

    # Exact physical page boxes (mm) of the drawn 1:1 geometries for independent vector + pixel verification
    layout = {
        "side_origin_mm": [side_x0 - side_xlim[0], side_y0 - side_ylim[0]],
        "side_1to1_box_mm": [
            side_x0 - side_xlim[0] - 0.5,
            side_y0 + (-11.8 - side_ylim[0]),
            side_x0 - side_xlim[0] + l3 + 0.5,
            side_y0 + (9.5 - side_ylim[0]),
        ],
        "plan_1to1_box_mm": [
            plan_x0 - plan_xlim[0] - 0.5,
            plan_y0 + (-10.5 - plan_ylim[0]),
            plan_x0 - plan_xlim[0] + l3 + 0.5,
            plan_y0 + (10.5 - plan_ylim[0]),
        ],
        "hbar_box_mm": [42.0 - 0.5, 42.0 - 0.5, 92.0 + 0.5, 46.0 + 0.5],
        "vbar_box_mm": [24.0 - 0.5, 90.0 - 0.5, 28.0 + 0.5, 140.0 + 0.5],
    }

    scale_rep = verify_pdf_and_png_1to1(pdf_path, png_path, l3, max_w_ref, layout, dpi=dpi)
    (target_dir / "scale_verification.json").write_text(json.dumps(scale_rep, indent=2) + "\n", encoding="utf-8")
    if not scale_rep["all_passed"]:
        failed = {k: v for k, v in scale_rep["checks"].items() if not v["passed"]}
        raise RuntimeError(f"1:1 scale verification FAILED: {failed}")
    return scale_rep


def render_option_c_proofs(out_dir: Path, template_out_dir: Path | None = None) -> list[Path]:
    """Render verified 1:1 paper template (PDF + PNG) and Kobra X plate CAD review."""
    t_dir = out_dir if template_out_dir is None else template_out_dir
    render_option_c_template(out_dir, template_out_dir=t_dir)
    written = [
        t_dir / "option_c_profile214_template_1to1.pdf",
        t_dir / "option_c_profile214_template_1to1.png",
        t_dir / "scale_verification.json",
    ]

    plate_stl_p = out_dir / "option_c_plate.stl"
    if plate_stl_p.is_file():
        plate_stl = trimesh.load(str(plate_stl_p), force="mesh")
        ext = plate_stl.extents
        fig, axes = plt.subplots(1, 2, figsize=(13.2, 4.8), dpi=200)
        fig.patch.set_facecolor("white")
        fig.suptitle(
            f"Option C Middle Passive Look Sample — option_c_plate.stl ({ext[0]:.1f} x {ext[1]:.1f} x {ext[2]:.1f} mm, Kobra X 0.4 mm PETG, zero supports)",
            fontsize=10.5, fontweight="bold",
        )
        _render_shaded(axes[0], plate_stl, np.eye(3), np.array([0.2, 0.3, 0.93]))
        axes[0].set_title("Top-Down (Tip Positive | Medial Gauge | Plan Gauge)", fontsize=9.0)
        axes[0].set_xlabel("Bed X (mm)"); axes[0].set_ylabel("Bed Y (mm)")

        _render_shaded(axes[1], plate_stl, _rot_iso(-28, -55), np.array([0.35, 0.45, 0.82]))
        axes[1].set_title("Isometric Print Orientation (z_bed = 0, 8.0 mm gaps)", fontsize=9.0)
        axes[1].set_xlabel("mm"); axes[1].set_ylabel("mm")

        fig.tight_layout(rect=[0, 0, 1, 0.93])
        plate_png = t_dir / "option_c_profile214_plate.png"
        fig.savefig(plate_png, dpi=200)
        plt.close(fig)
        written.append(plate_png)

    return written


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--dir", default=str(Path(__file__).resolve().parent / "exports_option_c"))
    parser.add_argument("--template-out", default=None, help="Optional separate output directory for 1:1 template PDF/PNG.")
    args = parser.parse_args()
    for p in render_option_c_proofs(
        Path(args.dir),
        template_out_dir=Path(args.template_out) if args.template_out else None,
    ):
        print(f"Wrote {p.name} ({p.stat().st_size} bytes)")


if __name__ == "__main__":
    main()
