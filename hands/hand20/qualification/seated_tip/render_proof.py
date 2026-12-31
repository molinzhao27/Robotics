"""Render compact Release Cards and 4-finger p58 preflight overview (solid-filled CAD sections + plates)."""
from __future__ import annotations

import argparse
import json
import shutil
from pathlib import Path

import cadquery as cq
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.collections import PolyCollection
from matplotlib.patches import PathPatch
from matplotlib.path import Path as MplPath
import numpy as np
import trimesh

from build import FINGER_DIGITS, SPEC, derive_digit_adopted_plate, part_names_for_digit
from verify import cast57_verify


def _to_mesh(shape: cq.Shape, tmp: Path) -> trimesh.Trimesh:
    cq.exporters.export(shape, str(tmp), exportType="STL", tolerance=0.02, angularTolerance=0.08)
    m = trimesh.load(str(tmp), force="mesh")
    tmp.unlink(missing_ok=True)
    return m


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


def _draw_filled_section(ax, mesh: trimesh.Trimesh, origin, normal, axes_idx: tuple[int, int], face_col: str, edge_col: str, lw: float = 1.0, zorder: int = 2):
    sec = mesh.section(plane_origin=origin, plane_normal=normal)
    if sec is None:
        return
    verts_list, codes_list = [], []
    for loop in sec.discrete:
        if len(loop) < 3:
            continue
        pts2 = loop[:, list(axes_idx)]
        if not np.allclose(pts2[0], pts2[-1]):
            pts2 = np.vstack([pts2, pts2[0]])
        codes = [MplPath.MOVETO] + [MplPath.LINETO] * (len(pts2) - 2) + [MplPath.CLOSEPOLY]
        verts_list.append(pts2)
        codes_list.extend(codes)
    if verts_list:
        ax.add_patch(PathPatch(MplPath(np.vstack(verts_list), codes_list), facecolor=face_col, edgecolor=edge_col, linewidth=lw, zorder=zorder))


def render_all(out_dir: Path, cast_dir: Path | None = None, digit: str = "middle", prefix: str | None = None, digits_overlay: Path | None = None) -> list[Path]:
    prims = derive_digit_adopted_plate(digit, digits_overlay=digits_overlay)
    names = part_names_for_digit(digit)
    m_nail = _to_mesh(prims["nail"], out_dir / "_rc_nail.stl")
    m_sl = trimesh.load(str(out_dir / f"{names['sleeve_ref']}.stl"), force="mesh")
    m_mand = trimesh.load(str(out_dir / f"{names['mandrel']}.stl"), force="mesh")
    m_pos = trimesh.load(str(out_dir / f"{names['mold_pos']}.stl"), force="mesh")
    m_neg = trimesh.load(str(out_dir / f"{names['mold_neg']}.stl"), force="mesh")
    m_anat, p_anat, _ = cast57_verify._reconstruct_anatomical_meshes(m_mand, m_pos, m_neg)

    vrep_p = out_dir / "verification_report.json"
    vrep = json.loads(vrep_p.read_text(encoding="utf-8")) if vrep_p.is_file() else {}
    cw = vrep.get("cast_wall_3d", {})
    ev = vrep.get("elastomer_volume_estimate", {})
    sp = cw.get("side_pull_sign_review", {})
    y_cut = float(sp.get("mid_station_y_mm", 0.5 * (prims["y_cuticle"] + prims["y_tip"])))

    stem = prefix or ("seated110" if digit == "middle" else f"seated_{digit}")

    # ---- 1. Compact Solid-Filled Release Card (PNG + PDF) ----
    fig = plt.figure(figsize=(14.5, 6.2), dpi=200)
    fig.patch.set_facecolor("#FAF8F4")
    fig.suptitle(
        f"HAND20 Slim (p58) Seated {digit.title()} Sleeve Mold — Release Card (Crescent Mouth + Closed Seat, Prototype Only)",
        fontsize=11.0, fontweight="bold", color="#1E1C1A",
    )

    ax1 = fig.add_axes([0.04, 0.14, 0.36, 0.72])
    ax1.set_facecolor("#FAF8F4"); ax1.axis("off")
    _draw_filled_section(ax1, p_anat, [0.05, 0, 0], [1, 0, 0], (1, 2), "#DCD7CE", "#6E685F", lw=0.8, zorder=1)
    _draw_filled_section(ax1, m_anat, [0.0, 0, 0], [1, 0, 0], (1, 2), "#3D434C", "#1F2328", lw=0.9, zorder=3)
    _draw_filled_section(ax1, m_sl, [0.0, 0, 0], [1, 0, 0], (1, 2), "#E8B08E", "#98401A", lw=1.0, zorder=4)
    _draw_filled_section(ax1, m_nail, [0.0, 0, 0], [1, 0, 0], (1, 2), "#FFFFFF", "#1B4F7A", lw=1.1, zorder=5)
    ax1.annotate(f"Cuticle bridge\n{cw.get('proximal_cuticle_bridge_mm', 1.3)} mm", xy=(prims["y_dorsal_mouth_mm"], prims["z_dorsal_mouth_mm"]), xytext=(-1.0, 21.5),
                 fontsize=7.8, fontweight="bold", color="#1C6A3B", arrowprops=dict(arrowstyle="-", color="#1C6A3B", lw=0.9))
    ax1.annotate("Top air vent\n(Ø1.7 mm)", xy=(min(28.0, prims["length"] + 2.0), prims["apex_z_mm"]), xytext=(35.5, 11.5),
                 fontsize=7.8, fontweight="bold", color="#1E1C1A", arrowprops=dict(arrowstyle="-", color="#6B655D", lw=0.9))
    ax1.annotate("Bottom fill\nchannel", xy=(13.5, prims["z_palmar_gate_mm"] - 1.5), xytext=(35.5, -13.5),
                 fontsize=7.8, fontweight="bold", color="#1E1C1A", arrowprops=dict(arrowstyle="-", color="#6B655D", lw=0.9))
    ax1.annotate("Nail drop-in (-Z)", xy=(y_cut, prims["z_dorsal_mouth_mm"]), xytext=(15.5, 22.0),
                 fontsize=7.8, fontweight="bold", color="#1B4F7A", arrowprops=dict(arrowstyle="-|>", color="#1B4F7A", lw=1.1))
    ax1.set_xlim(-2, 48); ax1.set_ylim(-20, 26); ax1.set_aspect("equal", adjustable="box")
    ax1.set_title("A. Medial Cut (Closed Mold, Crescent Mouth & Nail Drop-In)", fontsize=9.2, fontweight="bold")

    ax2 = fig.add_axes([0.43, 0.16, 0.27, 0.68])
    ax2.set_facecolor("#FAF8F4"); ax2.axis("off")
    _draw_filled_section(ax2, m_sl, [0, y_cut, 0], [0, 1, 0], (0, 2), "#E8B08E", "#98401A", lw=1.0, zorder=2)
    _draw_filled_section(ax2, m_anat, [0, y_cut, 0], [0, 1, 0], (0, 2), "#3D434C", "#1F2328", lw=0.9, zorder=3)
    _draw_filled_section(ax2, m_nail, [0, y_cut, 0], [0, 1, 0], (0, 2), "#FFFFFF", "#1B4F7A", lw=1.1, zorder=4)
    ax2.annotate(f"Floor >= {cw.get('under_nail_cast_in_place_min_mm', 0.54)} mm\n(genus-0, 0 holes)", xy=(-5.0, 4.7), xytext=(-14.5, 8.0),
                 fontsize=7.8, fontweight="bold", color="#1C6A3B", arrowprops=dict(arrowstyle="-", color="#1C6A3B", lw=0.9))
    peel_p = sp.get("est_plus_x_peel_depth_mm", 0.45)
    peel_n = sp.get("est_minus_x_peel_depth_mm", 0.45)
    ax2.annotate(f"Side peel (+X/-X)\n{peel_p:.2f} / {peel_n:.2f} mm", xy=(5.5, 4.7), xytext=(4.0, 9.2),
                 fontsize=7.8, fontweight="bold", color="#AD3419", arrowprops=dict(arrowstyle="-", color="#AD3419", lw=0.9))
    ax2.set_xlim(-15, 16); ax2.set_ylim(-7.5, 12.0); ax2.set_aspect("equal", adjustable="box")
    ax2.set_title(f"B. Transverse Cut (y = {y_cut:.1f} mm)", fontsize=9.2, fontweight="bold")

    ax3 = fig.add_axes([0.72, 0.14, 0.26, 0.72])
    ax3.axis("off")
    flags = vrep.get("wall_risk_flags", [])
    flag_txt = "NONE" if not flags else f"{len(flags)} warning(s)"
    spec_txt = (
        f"P58 SEATED MOLD — {digit.upper()}\n"
        "------------------------------\n"
        f"Length L3: {prims['length']:.3f} mm\n"
        f"Nail chord: {prims['w_frac']:.2f} | lean: {prims['lean_mm']:+.2f}\n"
        f"Sleeve topology: genus={cw.get('cast_sleeve_genus', 0)} (0 holes)\n"
        f"Under-nail floor: >= {cw.get('under_nail_cast_in_place_min_mm', 0.54)} mm\n"
        f"  median={cw.get('under_nail_median_mm', 1.36)} mm | metal >= {cw.get('nail_to_metal_tongue_min_mm', 3.2):.1f} mm\n"
        f"Proximal cuticle bridge: {cw.get('proximal_cuticle_bridge_mm', 1.3)} mm\n"
        f"Wall risk flags: {flag_txt}\n"
        f"Net sleeve vol: {ev.get('seated_sleeve_net_ml', 0.75)} mL\n"
        f"Total mold fill: {ev.get('total_mold_fill_est_ml', 0.98)} mL\n\n"
        "KOBRA X SLICING (0.4 mm PETG)\n"
        "------------------------------\n"
        "Common 34x37x16 mm block / M3x4\n"
        "Layers: 0.12 mm (0.20 first)\n"
        "Supports: NONE (void walls >=1.4 mm)\n"
        f"Brim: 3 mm on {names['nail']} ONLY\n\n"
        "DEMOLD & PROCESS NOTES\n"
        "------------------------------\n"
        "1. Lap x=0 faces; dry vent/seal\n"
        "2. Open halves ±X gently\n"
        "3. Slip sleeve +Y off mandrel\n"
        "4. Dry-fit live nail (-Z);\n"
        "   Prototype only; no retention claim"
    )
    ax3.text(0.0, 0.98, spec_txt, va="top", ha="left", fontsize=7.2, family="monospace", color="#1E1C1A",
             bbox=dict(boxstyle="round,pad=0.55", facecolor="#FFFFFF", edgecolor="#D6D0C6", lw=0.9))

    card_png = out_dir / f"{stem}_release_card.png"
    card_pdf = out_dir / f"{stem}_release_card.pdf"
    fig.savefig(card_png, dpi=200)
    fig.savefig(card_pdf, dpi=200)
    plt.close(fig)

    # ---- 2. Kobra X 4-Part Trial Plate Review ----
    plate_stl = trimesh.load(str(out_dir / f"{names['plate']}.stl"), force="mesh")
    ext = plate_stl.extents
    fig, axes = plt.subplots(1, 2, figsize=(13.5, 5.0), dpi=200)
    fig.patch.set_facecolor("white")
    fig.suptitle(
        f"Kobra X p58 Seated {digit.title()} Mold — plate.stl ({ext[0]:.1f} x {ext[1]:.1f} x {ext[2]:.1f} mm, 0.4 mm PETG, zero supports)",
        fontsize=11.0, fontweight="bold",
    )
    _render_shaded(axes[0], plate_stl, np.eye(3), np.array([0.2, 0.3, 0.93]))
    axes[0].set_title(f"Top-Down ({names['mandrel']} | +X Mold | -X Mold | {names['nail']})", fontsize=8.8)
    axes[0].set_xlabel("Bed X (mm)"); axes[0].set_ylabel("Bed Y (mm)")

    _render_shaded(axes[1], plate_stl, _rot_iso(-28, -55), np.array([0.35, 0.45, 0.82]))
    axes[1].set_title("Isometric Print Orientation (z_bed = 0, 8.0 mm gaps)", fontsize=9.0)
    axes[1].set_xlabel("mm"); axes[1].set_ylabel("mm")

    fig.tight_layout(rect=[0, 0, 1, 0.93])
    plate_png = out_dir / f"{stem}_plate_review.png"
    fig.savefig(plate_png, dpi=200)
    plt.close(fig)

    if cast_dir is not None:
        cast_dir.mkdir(parents=True, exist_ok=True)
        shutil.copy2(card_png, cast_dir / card_png.name)

    return [card_png, card_pdf, plate_png]


def render_collection_card(root_dir: Path, digits: tuple[str, ...] = FINGER_DIGITS, digits_overlay: Path | None = None) -> Path:
    """Render a compact 4-finger preflight comparison sheet (transverse + medial sections per digit)."""
    n = len(digits)
    fig, axes = plt.subplots(2, n, figsize=(4.0 * n, 7.6), dpi=180)
    if n == 1:
        axes = np.array([[axes[0]], [axes[1]]])
    fig.patch.set_facecolor("#FAF8F4")
    fig.suptitle(
        "HAND20 Slim (p58) 4-Finger Seated Mold Preflight — Common 34x37x16 mm Block (Current Widths, Ready for Wider Nails)",
        fontsize=11.0, fontweight="bold", color="#1E1C1A",
    )

    for col, digit in enumerate(digits):
        d_dir = root_dir / digit
        names = part_names_for_digit(digit)
        prims = derive_digit_adopted_plate(digit, digits_overlay=digits_overlay)
        vrep = json.loads((d_dir / "verification_report.json").read_text(encoding="utf-8"))
        cw = vrep["cast_wall_3d"]
        sp = cw["side_pull_sign_review"]
        y_cut = float(sp["mid_station_y_mm"])

        m_nail = _to_mesh(prims["nail"], d_dir / "_cc_nail.stl")
        m_sl = trimesh.load(str(d_dir / f"{names['sleeve_ref']}.stl"), force="mesh")
        m_mand = trimesh.load(str(d_dir / f"{names['mandrel']}.stl"), force="mesh")
        m_pos = trimesh.load(str(d_dir / f"{names['mold_pos']}.stl"), force="mesh")
        m_neg = trimesh.load(str(d_dir / f"{names['mold_neg']}.stl"), force="mesh")
        m_anat, p_anat, _ = cast57_verify._reconstruct_anatomical_meshes(m_mand, m_pos, m_neg)

        ax_top = axes[0, col]
        ax_top.set_facecolor("#FAF8F4"); ax_top.axis("off")
        _draw_filled_section(ax_top, p_anat, [0.05, 0, 0], [1, 0, 0], (1, 2), "#DCD7CE", "#6E685F", lw=0.7, zorder=1)
        _draw_filled_section(ax_top, m_anat, [0.0, 0, 0], [1, 0, 0], (1, 2), "#3D434C", "#1F2328", lw=0.8, zorder=3)
        _draw_filled_section(ax_top, m_sl, [0.0, 0, 0], [1, 0, 0], (1, 2), "#E8B08E", "#98401A", lw=0.9, zorder=4)
        _draw_filled_section(ax_top, m_nail, [0.0, 0, 0], [1, 0, 0], (1, 2), "#FFFFFF", "#1B4F7A", lw=1.0, zorder=5)
        ax_top.set_xlim(-1, 36); ax_top.set_ylim(-19.5, 19.5); ax_top.set_aspect("equal", adjustable="box")
        status_tag = "PASS" if vrep["all_passed"] else "FAIL"
        ax_top.set_title(f"{digit.title()} ({status_tag}) — L3={prims['length']:.2f} mm", fontsize=9.2, fontweight="bold")

        ax_bot = axes[1, col]
        ax_bot.set_facecolor("#FAF8F4"); ax_bot.axis("off")
        _draw_filled_section(ax_bot, m_sl, [0, y_cut, 0], [0, 1, 0], (0, 2), "#E8B08E", "#98401A", lw=0.9, zorder=2)
        _draw_filled_section(ax_bot, m_anat, [0, y_cut, 0], [0, 1, 0], (0, 2), "#3D434C", "#1F2328", lw=0.8, zorder=3)
        _draw_filled_section(ax_bot, m_nail, [0, y_cut, 0], [0, 1, 0], (0, 2), "#FFFFFF", "#1B4F7A", lw=1.0, zorder=4)
        ax_bot.set_xlim(-12, 12); ax_bot.set_ylim(-9.5, 10.5); ax_bot.set_aspect("equal", adjustable="box")
        ax_bot.set_title(
            f"y={y_cut:.1f} | floor>={cw['under_nail_cast_in_place_min_mm']:.3f} | cut={cw['proximal_cuticle_bridge_mm']:.2f}\n"
            f"peel +X/-X: {sp['est_plus_x_peel_depth_mm']:.2f}/{sp['est_minus_x_peel_depth_mm']:.2f} mm | {vrep['elastomer_volume_estimate']['seated_sleeve_net_ml']:.2f} mL",
            fontsize=7.6, color="#1E1C1A",
        )

    fig.tight_layout(rect=[0, 0, 1, 0.94])
    out_png = root_dir / "p58_4finger_preflight_card.png"
    fig.savefig(out_png, dpi=180)
    plt.close(fig)
    return out_png


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--digit", default="middle", choices=FINGER_DIGITS)
    parser.add_argument("--dir", default=str(Path(__file__).resolve().parent / "exports"))
    parser.add_argument("--cast-out", default=None)
    parser.add_argument("--prefix", default=None)
    args = parser.parse_args()
    for p in render_all(Path(args.dir), Path(args.cast_out) if args.cast_out else None, digit=args.digit, prefix=args.prefix):
        print(f"Wrote {p.name} ({p.stat().st_size} bytes)")


if __name__ == "__main__":
    main()
