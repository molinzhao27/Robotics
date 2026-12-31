"""Generate true-scale 1:1 printable verification sheet (PDF/PNG) and neutral CAD review renders.

All CAD review images are rendered directly from the exported STL meshes and overlaid
against the frozen approved_curves.json arrays.
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path
from typing import Any

HAND20 = Path(__file__).resolve().parents[2]
if str(HAND20) not in sys.path:
    sys.path.insert(0, str(HAND20))

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.collections import PolyCollection
from matplotlib.patches import Rectangle
import numpy as np
import trimesh

from qualification.profile_sample.build import SPEC, load_reference, resolve_reference_path  # noqa: E402


def _add_mm_axes(fig: plt.Figure, x_mm: float, y_mm: float, w_mm: float, h_mm: float, page_w: float, page_h: float):
    """Add an Axes whose physical size on the PDF page is exactly (w_mm, h_mm)."""
    return fig.add_axes([x_mm / page_w, y_mm / page_h, w_mm / page_w, h_mm / page_h])


def render_printable_1to1_sheet(ref: dict[str, Any], out_dir: Path) -> list[Path]:
    """Create exact 1:1 US Letter (215.9 x 279.4 mm) printable check sheet + mm bars."""
    page_w, page_h = 215.9, 279.4
    fig = plt.figure(figsize=(page_w / 25.4, page_h / 25.4), dpi=300)
    fig.patch.set_facecolor("white")

    # Title block
    fig.text(
        18 / page_w, (page_h - 14) / page_h,
        "HAND20 Slim (s0.2) — 1:1 Passive Profile Check Sheet (Middle Finger)",
        fontsize=12.5, fontweight="bold", color="#111111", va="top",
    )
    fig.text(
        18 / page_w, (page_h - 21) / page_h,
        "PRINT AT 100% / ACTUAL SIZE (disable Fit-to-Page). Verify 100 mm & 50 mm bars with calipers before judging prints.",
        fontsize=8.5, color="#333333", va="top",
    )

    outer = ref["medial"]["outer"]
    y_ref = np.asarray(outer["y_mm"], dtype=float)
    zd_ref = np.asarray(outer["z_dorsal_mm"], dtype=float)
    zp_ref = np.asarray(outer["z_palmar_mm"], dtype=float)
    hw_ref = np.asarray(outer["half_width_mm"], dtype=float)
    ny_m = np.asarray(ref["medial"]["nail"]["y_mm"], dtype=float)
    nz_m = np.asarray(ref["medial"]["nail"]["z_mm"], dtype=float)
    ny_p = np.asarray(ref["plan"]["nail_squoval_loop"]["y_mm"], dtype=float)
    nx_p = np.asarray(ref["plan"]["nail_squoval_loop"]["x_mm"], dtype=float)
    t17x = np.asarray(ref["transverse"]["y_17p5_outer"]["x_mm"], dtype=float)
    t17z = np.asarray(ref["transverse"]["y_17p5_outer"]["z_mm"], dtype=float)
    t23x = np.asarray(ref["transverse"]["y_23p5_outer"]["x_mm"], dtype=float)
    t23z = np.asarray(ref["transverse"]["y_23p5_outer"]["z_mm"], dtype=float)
    nw17x = np.asarray(ref["transverse"]["y_17p5_nail_wrap"]["x_mm"], dtype=float)
    nw17z = np.asarray(ref["transverse"]["y_17p5_nail_wrap"]["z_mm"], dtype=float)
    l3 = float(ref["constants"]["L3_mm"])
    apex_z = float(ref["constants"]["outer_apex_mm"][1])

    # ---- Panel A: True 1:1 Medial Elevation (Y-Z), 50 x 36 mm box ----
    ax_a = _add_mm_axes(fig, 22, 188, 50, 36, page_w, page_h)
    ax_a.set_xlim(-6, 44)
    ax_a.set_ylim(-18, 18)
    ax_a.set_aspect("equal", adjustable="box")
    ax_a.grid(True, which="major", linewidth=0.35, color="#cccccc")
    ax_a.set_xticks(np.arange(-5, 45, 5))
    ax_a.set_yticks(np.arange(-15, 20, 5))
    ax_a.tick_params(labelsize=6.5)
    ax_a.plot(y_ref, zd_ref, color="#111111", lw=1.1, label="Approved outer (black)")
    ax_a.plot(y_ref, zp_ref, color="#111111", lw=1.1)
    ax_a.plot([0, 0], [zp_ref[0], zd_ref[0]], color="#111111", lw=0.8, ls="--")
    ax_a.plot(ny_m, nz_m, color="#1a73e8", lw=1.6, label="Approved nail (+0.14)")
    ax_a.plot([0, l3], [0, 0], color="#888888", lw=0.4, ls=":")
    ax_a.plot([l3], [apex_z], marker="+", ms=5, color="#d93025")
    ax_a.set_title("A. Medial Side Elevation (1:1, mm)", fontsize=8.5, fontweight="bold", pad=4)
    ax_a.set_xlabel("+Y distal from DIP (mm)", fontsize=7)
    ax_a.set_ylabel("+Z dorsal / -Z palmar (mm)", fontsize=7)
    ax_a.text(14.5, 11.8, f"Apex ({l3:.3f}, +{apex_z:.1f})", fontsize=5.8, color="#222222")
    ax_a.text(1.5, -15.5, "Nail y=9.80..25.50 (reveal 0.687)", fontsize=5.8, color="#1a73e8")

    # ---- Panel B: True 1:1 Dorsal Plan (X-Y), 50 x 36 mm box ----
    ax_b = _add_mm_axes(fig, 90, 188, 50, 36, page_w, page_h)
    ax_b.set_xlim(-6, 44)
    ax_b.set_ylim(-18, 18)
    ax_b.set_aspect("equal", adjustable="box")
    ax_b.grid(True, which="major", linewidth=0.35, color="#cccccc")
    ax_b.set_xticks(np.arange(-5, 45, 5))
    ax_b.set_yticks(np.arange(-15, 20, 5))
    ax_b.tick_params(labelsize=6.5)
    ax_b.plot(y_ref, hw_ref, color="#111111", lw=1.1)
    ax_b.plot(y_ref, -hw_ref, color="#111111", lw=1.1)
    ax_b.plot([0, 0], [-hw_ref[0], hw_ref[0]], color="#111111", lw=0.8, ls="--")
    ax_b.plot(np.r_[ny_p, ny_p[0]], np.r_[nx_p, nx_p[0]], color="#1a73e8", lw=1.3)
    ax_b.set_title("B. Dorsal Plan Silhouette (1:1, mm)", fontsize=8.5, fontweight="bold", pad=4)
    ax_b.set_xlabel("+Y distal from DIP (mm)", fontsize=7)
    ax_b.set_ylabel("Lateral X (mm)", fontsize=7)
    ax_b.text(27.0, 0.5, f"L3={l3:.3f}", fontsize=6, color="#222222")

    # ---- Panel C: True 1:1 Transverse Sections (X-Z), 36 x 36 mm box ----
    ax_c = _add_mm_axes(fig, 158, 188, 36, 36, page_w, page_h)
    ax_c.set_xlim(-18, 18)
    ax_c.set_ylim(-18, 18)
    ax_c.set_aspect("equal", adjustable="box")
    ax_c.grid(True, which="major", linewidth=0.35, color="#cccccc")
    ax_c.set_xticks(np.arange(-15, 20, 5))
    ax_c.set_yticks(np.arange(-15, 20, 5))
    ax_c.tick_params(labelsize=6.5)
    ax_c.plot(np.r_[t17x, t17x[0]], np.r_[t17z, t17z[0]], color="#111111", lw=1.1, label="y=17.5")
    ax_c.plot(np.r_[t23x, t23x[0]], np.r_[t23z, t23z[0]], color="#666666", lw=0.9, ls="--", label="y=23.5")
    ax_c.plot(nw17x, nw17z, color="#1a73e8", lw=1.5, label="Nail wrap")
    ax_c.set_title("C. Transverse (1:1, mm)", fontsize=8.5, fontweight="bold", pad=4)
    ax_c.set_xlabel("Lateral X (mm)", fontsize=7)
    ax_c.set_ylabel("Z (mm)", fontsize=7)
    ax_c.legend(fontsize=5.5, loc="lower right", frameon=True)

    # ---- 20.00 x 10.00 mm Shrinkage Check Pad (true 1:1) ----
    ax_tab = _add_mm_axes(fig, 22, 128, 36, 26, page_w, page_h)
    ax_tab.set_xlim(0, 36)
    ax_tab.set_ylim(0, 26)
    ax_tab.set_aspect("equal", adjustable="box")
    ax_tab.axis("off")
    ax_tab.add_patch(Rectangle((4, 6), 20.0, 10.0, fill=False, edgecolor="#111111", lw=1.0))
    ax_tab.text(14, 11, "20.00 x 10.00 mm", ha="center", va="center", fontsize=5.2)
    ax_tab.text(0, 22, "Calibration Tab Match (1:1)", fontsize=8, fontweight="bold")
    ax_tab.text(0, 1, "Place printed plan_silhouette_gauge\ntab here to spot XY scale error.", fontsize=6.5, color="#444444")

    # ---- Vertical 50.0 mm Calibration Bar (true 1:1) ----
    ax_vbar = _add_mm_axes(fig, 168, 92, 24, 62, page_w, page_h)
    ax_vbar.set_xlim(0, 24)
    ax_vbar.set_ylim(-6, 56)
    ax_vbar.set_aspect("equal", adjustable="box")
    ax_vbar.axis("off")
    ax_vbar.plot([6, 6], [0, 50], color="#111111", lw=1.2)
    for mm in range(0, 51):
        tick_len = 6.0 if mm % 10 == 0 else (4.0 if mm % 5 == 0 else 2.2)
        ax_vbar.plot([6, 6 + tick_len], [mm, mm], color="#111111", lw=0.9 if mm % 10 == 0 else 0.5)
        if mm % 10 == 0:
            ax_vbar.text(13.5, mm, f"{mm}", va="center", fontsize=6.5)
    ax_vbar.text(0, 53.5, "Y Scale Bar (50.0 mm)", fontsize=7.5, fontweight="bold")

    # ---- Horizontal 100.0 mm Millimeter Calibration Bar (true 1:1) ----
    ax_hbar = _add_mm_axes(fig, 22, 92, 116, 22, page_w, page_h)
    ax_hbar.set_xlim(-6, 110)
    ax_hbar.set_ylim(0, 22)
    ax_hbar.set_aspect("equal", adjustable="box")
    ax_hbar.axis("off")
    ax_hbar.plot([0, 100], [10, 10], color="#111111", lw=1.2)
    for mm in range(0, 101):
        tick_h = 6.0 if mm % 10 == 0 else (4.0 if mm % 5 == 0 else 2.2)
        ax_hbar.plot([mm, mm], [10, 10 + tick_h], color="#111111", lw=0.9 if mm % 10 == 0 else 0.5)
        if mm % 10 == 0:
            ax_hbar.text(mm, 4.5, f"{mm}", ha="center", fontsize=6.5)
    ax_hbar.text(0, 18.5, "X Millimeter Calibration Bar (0 to 100.0 mm — exact 1:1)", fontsize=8, fontweight="bold")

    # ---- Manufacturing & Inspection Notes Block ----
    notes = (
        "KIT SUMMARY & FABRICATION NOTES (Kobra X, 0.40 mm nozzle, 0.12-0.16 mm PETG white, NO supports):\n"
        f"  - tip_positive: 1:1 solid middle fingertip (L3 = {l3:.3f} mm from DIP y=0, apex z = +{apex_z:.2f} mm, R_lip = 1.484 mm).\n"
        f"    Nail sulcus groove (R={SPEC['nail_groove_radius_mm']} mm, depth {SPEC['nail_groove_depth_mm']} mm) follows exact frozen squoval plan ending y=25.50 mm.\n"
        f"    Stands upright on flat DIP face (y=0 on bed) with {SPEC['elephant_foot_chamfer_tip_mm']} mm x 45 deg elephant-foot chamfer.\n"
        f"  - medial_silhouette_gauge: 4.0 mm thick stand-up Y-Z negative template (+{SPEC['gauge_radial_clearance_mm']:.2f} mm radial clearance).\n"
        "    Notches: top edge y = 9.80, 17.50, 25.50, 26.187 mm; distal edge z = 0.00, +4.00 mm.\n"
        f"  - plan_silhouette_gauge: 3.2 mm thick flat X-Y negative template (+{SPEC['gauge_radial_clearance_mm']:.2f} mm radial clearance) + 20.00 x 10.00 mm shrinkage tab.\n"
        "  - Interpolated surfaces: 3D lateral skin between x=0 and z=z_c lofted from frozen asymmetric superellipse\n"
        f"    (exp_dorsal={SPEC['sec_exp_dorsal']}, exp_palmar={SPEC['sec_exp_palmar']}), verified at y=17.5 & y=23.5 mm. Passive appearance check only; no glove material claims."
    )
    fig.text(
        18 / page_w, 72 / page_h,
        notes,
        fontsize=7.0, family="monospace", color="#222222", va="top", linespacing=1.45,
        bbox=dict(boxstyle="round,pad=0.6", facecolor="#f8f9fa", edgecolor="#cccccc", lw=0.7),
    )

    pdf_path = out_dir / "printable_1to1_sheet.pdf"
    png_path = out_dir / "printable_1to1_sheet.png"
    fig.savefig(pdf_path, dpi=300)
    fig.savefig(png_path, dpi=300)
    plt.close(fig)
    return [pdf_path, png_path]


def _render_shaded_mesh(ax, mesh: trimesh.Trimesh, view_mat: np.ndarray, light_dir: np.ndarray, base_rgb=(0.86, 0.87, 0.89)):
    """Painter's-algorithm flat-shaded neutral CAD render of a trimesh onto a 2D matplotlib axis."""
    verts = mesh.vertices @ view_mat.T
    tris = verts[mesh.faces]
    normals = mesh.face_normals @ view_mat.T
    # Back-face culling (+Z toward camera)
    front = normals[:, 2] > -0.05
    tris = tris[front]
    normals = normals[front]
    # Painter's sort back-to-front by centroid z
    order = np.argsort(tris[:, :, 2].mean(axis=1))
    tris = tris[order]
    normals = normals[order]

    ld = light_dir / np.linalg.norm(light_dir)
    diff = np.clip(normals @ ld, 0.0, 1.0)
    shade = 0.30 + 0.65 * diff
    colors = np.column_stack([
        np.clip(base_rgb[0] * shade, 0.0, 1.0),
        np.clip(base_rgb[1] * shade, 0.0, 1.0),
        np.clip(base_rgb[2] * shade, 0.0, 1.0),
    ])
    poly = PolyCollection(tris[:, :, :2], facecolors=colors, edgecolors="none", antialiased=False)
    ax.add_collection(poly)
    xs, ys = tris[:, :, 0], tris[:, :, 1]
    pad = max(xs.max() - xs.min(), ys.max() - ys.min()) * 0.08
    ax.set_xlim(xs.min() - pad, xs.max() + pad)
    ax.set_ylim(ys.min() - pad, ys.max() + pad)
    ax.set_aspect("equal", adjustable="box")
    ax.grid(True, lw=0.35, color="#dddddd")
    ax.set_axisbelow(True)


def _rot_mat_iso(azim_deg: float, elev_deg: float) -> np.ndarray:
    az, el = np.radians(azim_deg), np.radians(elev_deg)
    rz = np.array([[np.cos(az), -np.sin(az), 0], [np.sin(az), np.cos(az), 0], [0, 0, 1]])
    rx = np.array([[1, 0, 0], [0, np.cos(el), -np.sin(el)], [0, np.sin(el), np.cos(el)]])
    return rx @ rz


def render_cad_reviews(ref: dict[str, Any], out_dir: Path) -> list[Path]:
    """Render neutral true-scale CAD review PNGs from the actual exported STLs."""
    tip_mesh = trimesh.load(str(out_dir / "tip_positive.stl"), force="mesh")
    mg_mesh = trimesh.load(str(out_dir / "medial_silhouette_gauge.stl"), force="mesh")
    pg_mesh = trimesh.load(str(out_dir / "plan_silhouette_gauge.stl"), force="mesh")
    plate_mesh = trimesh.load(str(out_dir / "plate.stl"), force="mesh")

    # Reconstruct anatomical-frame copy of tip_positive for clean orthographic labels
    # Print bed: x_bed = -x_anat + x_mid, y_bed = z_anat - z_min, z_bed = y_anat
    x_mid = 0.5 * (tip_mesh.bounds[0, 0] + tip_mesh.bounds[1, 0])
    outer = ref["medial"]["outer"]
    y_ref = np.asarray(outer["y_mm"], dtype=float)
    zd_ref = np.asarray(outer["z_dorsal_mm"], dtype=float)
    zp_ref = np.asarray(outer["z_palmar_mm"], dtype=float)
    hw_ref = np.asarray(outer["half_width_mm"], dtype=float)
    ny_p = np.asarray(ref["plan"]["nail_squoval_loop"]["y_mm"], dtype=float)
    nx_p = np.asarray(ref["plan"]["nail_squoval_loop"]["x_mm"], dtype=float)

    # Calibrate z_shift using medial section on palmar band y in [2, 8]
    sec_m = tip_mesh.section(plane_origin=[x_mid, 0.0, 0.0], plane_normal=[1.0, 0.0, 0.0])
    my_m = sec_m.vertices[:, 2] - tip_mesh.bounds[0, 2]
    mz_raw = sec_m.vertices[:, 1] - tip_mesh.bounds[0, 1]
    pband = (my_m >= 2.0) & (my_m <= 8.0) & (mz_raw < 5.0)
    z_shift = float(np.median(np.interp(my_m[pband], y_ref, zp_ref) - mz_raw[pband]))

    v_anat = np.column_stack([
        -(tip_mesh.vertices[:, 0] - x_mid),
        tip_mesh.vertices[:, 2] - tip_mesh.bounds[0, 2],
        (tip_mesh.vertices[:, 1] - tip_mesh.bounds[0, 1]) + z_shift,
    ])
    tip_anat = trimesh.Trimesh(vertices=v_anat, faces=tip_mesh.faces, process=False)

    light = np.array([0.35, 0.45, 0.82])

    # ---- 1. Neutral True-Scale CAD Orthographic Review (tip_positive) ----
    fig, axes = plt.subplots(2, 2, figsize=(11.5, 9.2), dpi=200)
    fig.patch.set_facecolor("white")
    fig.suptitle("Neutral True-Scale CAD Review — tip_positive.stl (Actual Exported Mesh, mm)", fontsize=12, fontweight="bold")

    # Side (Y-Z): camera looking from +X toward -X -> horizontal=+Y, vertical=+Z, depth=+X
    m_side = np.array([[0, 1, 0], [0, 0, 1], [1, 0, 0]], dtype=float)
    _render_shaded_mesh(axes[0, 0], tip_anat, m_side, light)
    axes[0, 0].set_title("Side Elevation (+Y distal, +Z dorsal)", fontsize=9.5)
    axes[0, 0].set_xlabel("Y (mm)")
    axes[0, 0].set_ylabel("Z (mm)")

    # Dorsal Plan (Y-X): camera looking from +Z down -> horizontal=+Y, vertical=-X (or +X), depth=+Z
    m_plan = np.array([[0, 1, 0], [-1, 0, 0], [0, 0, 1]], dtype=float)
    _render_shaded_mesh(axes[0, 1], tip_anat, m_plan, light)
    axes[0, 1].set_title("Dorsal Plan (Nail Sulcus Groove Visible, ending y=25.5)", fontsize=9.5)
    axes[0, 1].set_xlabel("Y (mm)")
    axes[0, 1].set_ylabel("-X (mm)")

    # Distal Front View (X-Z): camera from +Y -> horizontal=-X, vertical=+Z, depth=+Y
    m_front = np.array([[-1, 0, 0], [0, 0, 1], [0, 1, 0]], dtype=float)
    _render_shaded_mesh(axes[1, 0], tip_anat, m_front, light)
    axes[1, 0].set_title("Distal End View (+Y toward viewer)", fontsize=9.5)
    axes[1, 0].set_xlabel("-X (mm)")
    axes[1, 0].set_ylabel("Z (mm)")

    # 3/4 Dorsal-Lateral Isometric
    m_iso = _rot_mat_iso(-52, 62)
    _render_shaded_mesh(axes[1, 1], tip_anat, m_iso, light)
    axes[1, 1].set_title("3/4 Dorsal-Lateral Isometric (Nail Sulcus & Lip)", fontsize=9.5)
    axes[1, 1].set_xlabel("mm")
    axes[1, 1].set_ylabel("mm")

    fig.tight_layout(rect=[0, 0, 1, 0.96])
    ortho_path = out_dir / "cad_review_orthographic.png"
    fig.savefig(ortho_path, dpi=200)
    plt.close(fig)

    # ---- 2. Section Overlay Review (Exported STL slices vs Frozen Curves) ----
    vrep_path = out_dir / "verification_report.json"
    vrep = json.loads(vrep_path.read_text(encoding="utf-8")) if vrep_path.is_file() else {}

    fig, axes = plt.subplots(1, 3, figsize=(14.5, 4.8), dpi=200)
    fig.patch.set_facecolor("white")
    fig.suptitle("CAD/Mesh Section Verification Against Frozen Approved Curves (mm)", fontsize=12, fontweight="bold")

    # Panel 1: Medial section (tip_positive + medial_silhouette_gauge vs frozen outer)
    ax = axes[0]
    ax.plot(y_ref, zd_ref, color="#111111", lw=1.6, label="Frozen outer (black)")
    ax.plot(y_ref, zp_ref, color="#111111", lw=1.6)
    ax.scatter(my_m, mz_raw + z_shift, s=4, color="#1a73e8", alpha=0.85, label="tip_positive.stl slice")
    mg_sec = mg_mesh.section(plane_origin=[0, 0, 2.0], plane_normal=[0, 0, 1])
    mg_v = mg_sec.vertices
    ax.scatter(mg_v[:, 0], mg_v[:, 1] - 16.0, s=2, color="#d93025", alpha=0.65, label="medial_gauge (+0.20 mm)")
    ax.set_aspect("equal", adjustable="box")
    ax.grid(True, lw=0.35, color="#dddddd")
    ax.set_title("Medial Y-Z Section (x = 0)", fontsize=9.5)
    ax.set_xlabel("+Y (mm)")
    ax.set_ylabel("+Z (mm)")
    ax.legend(fontsize=7, loc="lower left")

    # Panel 2: Plan section (plan_silhouette_gauge + nail_squoval_loop vs frozen plan)
    ax = axes[1]
    ax.plot(y_ref, hw_ref, color="#111111", lw=1.6, label="Frozen plan half-width")
    ax.plot(y_ref, -hw_ref, color="#111111", lw=1.6)
    ax.plot(np.r_[ny_p, ny_p[0]], np.r_[nx_p, nx_p[0]], color="#1a73e8", lw=1.2, label="Frozen nail squoval")
    pg_sec = pg_mesh.section(plane_origin=[0, 0, 1.6], plane_normal=[0, 0, 1])
    pg_v = pg_sec.vertices
    ax.scatter(pg_v[:, 0], pg_v[:, 1] - 17.5, s=2, color="#d93025", alpha=0.65, label="plan_gauge (+0.20 mm)")
    ax.set_aspect("equal", adjustable="box")
    ax.grid(True, lw=0.35, color="#dddddd")
    ax.set_title("Dorsal Plan X-Y + Calibration Tab", fontsize=9.5)
    ax.set_xlabel("+Y (mm)")
    ax.set_ylabel("X (mm)")
    ax.legend(fontsize=7, loc="lower right")

    # Panel 3: Transverse sections at y=17.5 & y=23.5 mm
    ax = axes[2]
    for y_st, key, col in [(17.5, "y_17p5_outer", "#111111"), (23.5, "y_23p5_outer", "#555555")]:
        tx_r = np.asarray(ref["transverse"][key]["x_mm"], dtype=float)
        tz_r = np.asarray(ref["transverse"][key]["z_mm"], dtype=float)
        ax.plot(np.r_[tx_r, tx_r[0]], np.r_[tz_r, tz_r[0]], color=col, lw=1.5, label=f"Frozen y={y_st}")
        t_sec = tip_anat.section(plane_origin=[0, y_st, 0], plane_normal=[0, 1, 0])
        ax.scatter(t_sec.vertices[:, 0], t_sec.vertices[:, 2], s=5, alpha=0.8, label=f"STL slice y={y_st}")
    ax.set_aspect("equal", adjustable="box")
    ax.grid(True, lw=0.35, color="#dddddd")
    ax.set_title("Transverse Sections (y=17.5 & 23.5 mm)", fontsize=9.5)
    ax.set_xlabel("X (mm)")
    ax.set_ylabel("Z (mm)")
    ax.legend(fontsize=7, loc="lower right")

    if vrep and "checks" in vrep:
        c = vrep["checks"]
        m_err = c.get("tip_step_medial_section", {}).get("max_err_mm", "?")
        t17_err = c.get("tip_step_transverse_y17p5", {}).get("max_err_mm", "?")
        t23_err = c.get("tip_step_transverse_y23p5", {}).get("max_err_mm", "?")
        fig.text(
            0.5, 0.015,
            f"Independent STEP readback max error (outside sulcus/chamfer): medial={m_err} mm | y=17.5: {t17_err} mm | y=23.5: {t23_err} mm (limit <= 0.15 mm)",
            ha="center", fontsize=8.5, color="#222222",
        )

    fig.tight_layout(rect=[0, 0.07, 1, 0.93])
    sec_path = out_dir / "cad_review_sections.png"
    fig.savefig(sec_path, dpi=200)
    plt.close(fig)

    # ---- 3. Compact Print Plate Review (plate.stl in Kobra X orientation) ----
    fig, axes = plt.subplots(1, 2, figsize=(13.0, 5.2), dpi=200)
    fig.patch.set_facecolor("white")
    ext = plate_mesh.extents
    fig.suptitle(
        f"Kobra X Print Plate Review — plate.stl ({ext[0]:.1f} x {ext[1]:.1f} x {ext[2]:.1f} mm, 0.4 mm nozzle, 0.12-0.16 mm PETG white)",
        fontsize=11.5, fontweight="bold",
    )

    m_top = np.eye(3)
    _render_shaded_mesh(axes[0], plate_mesh, m_top, np.array([0.2, 0.3, 0.93]))
    axes[0].set_title("Top-Down Build Plate View (z_bed = 0, 8.0 mm gaps)", fontsize=9.5)
    axes[0].set_xlabel("Bed X (mm)")
    axes[0].set_ylabel("Bed Y (mm)")

    m_piso = _rot_mat_iso(-28, -58)
    _render_shaded_mesh(axes[1], plate_mesh, m_piso, np.array([0.35, 0.45, 0.82]))
    axes[1].set_title("Isometric Print Orientation (Zero Supports)", fontsize=9.5)
    axes[1].set_xlabel("mm")
    axes[1].set_ylabel("mm")

    fig.tight_layout(rect=[0, 0, 1, 0.93])
    plate_path = out_dir / "cad_review_plate.png"
    fig.savefig(plate_path, dpi=200)
    plt.close(fig)

    return [ortho_path, sec_path, plate_path]


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--reference", help="Path to approved_curves.json or its containing directory")
    parser.add_argument(
        "--dir",
        default=str(Path(__file__).resolve().parent / "exports"),
        help="Directory containing exported STL files and where images/PDF will be written",
    )
    args = parser.parse_args()
    ref_path = resolve_reference_path(args.reference)
    ref = load_reference(ref_path)
    out_dir = Path(args.dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    sheet_files = render_printable_1to1_sheet(ref, out_dir)
    cad_files = render_cad_reviews(ref, out_dir)
    for p in sheet_files + cad_files:
        print(f"Wrote {p.name} ({p.stat().st_size} bytes)")


if __name__ == "__main__":
    main()
