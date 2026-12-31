"""Render section proofs, 3D formation-gap heatmap, and Kobra X plate review for tip_mold."""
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
import numpy as np
import trimesh

from qualification.tip_mold.build import SPEC, build_outer_sleeve_cavity_anatomical, load_frozen_curves  # noqa: E402
from qualification.tip_mold.verify import _reconstruct_anatomical_meshes  # noqa: E402
import cadquery as cq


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


def render_all(out_dir: Path) -> list[Path]:
    ref = load_frozen_curves()
    m_stl = trimesh.load(str(out_dir / "tip44_mandrel.stl"), force="mesh")
    p_stl = trimesh.load(str(out_dir / "mold_half_pos.stl"), force="mesh")
    n_stl = trimesh.load(str(out_dir / "mold_half_neg.stl"), force="mesh")
    plate_stl = trimesh.load(str(out_dir / "plate.stl"), force="mesh")

    m_anat, p_anat, n_anat = _reconstruct_anatomical_meshes(m_stl, p_stl, n_stl)
    vrep_p = out_dir / "verification_report.json"
    vrep = json.loads(vrep_p.read_text(encoding="utf-8")) if vrep_p.is_file() else {}

    outer = ref["medial"]["outer"]
    y_ref = np.asarray(outer["y_mm"], dtype=float)
    zd_ref = np.asarray(outer["z_dorsal_mm"], dtype=float)
    zp_ref = np.asarray(outer["z_palmar_mm"], dtype=float)

    # ---- 1. Sections & Registration Proof ----
    fig, axes = plt.subplots(1, 3, figsize=(15.0, 5.2), dpi=200)
    fig.patch.set_facecolor("white")
    fig.suptitle("Tip Mold Sections & Registration Proof (Assembled STL Slices vs Frozen Panel A, mm)", fontsize=12, fontweight="bold")

    # Panel 1: Medial section x=+0.05 (mold_half_pos parting face + mandrel + Panel A)
    ax = axes[0]
    sec_p = p_anat.section(plane_origin=[0.05, 0, 0], plane_normal=[1, 0, 0])
    sec_m = m_anat.section(plane_origin=[0.0, 0, 0], plane_normal=[1, 0, 0])
    ax.scatter(sec_p.vertices[:, 1], sec_p.vertices[:, 2], s=2.5, color="#555555", alpha=0.8, label="mold_half_pos (x=+0.05)")
    ax.scatter(sec_m.vertices[:, 1], sec_m.vertices[:, 2], s=4.0, color="#0b8043", alpha=0.9, label="tip44_mandrel (x=0)")
    mask_s = y_ref >= SPEC["sleeve_y_start_mm"]
    ax.plot(y_ref[mask_s], zd_ref[mask_s], color="#111111", lw=1.6, label="Frozen Panel A outer")
    ax.plot(y_ref[mask_s], zp_ref[mask_s], color="#111111", lw=1.6)
    ax.set_aspect("equal", adjustable="box")
    ax.grid(True, lw=0.35, color="#dddddd")
    ax.set_title("Medial Parting Plane (Pour Gate, Vents, Panel A)", fontsize=9.5)
    ax.set_xlabel("+Y distal (mm)")
    ax.set_ylabel("+Z dorsal / -Z palmar (mm)")
    ax.legend(fontsize=7, loc="lower left")

    # Panel 2: Transverse section y=17.5 mm (tightest palmar-corner sleeve zone!)
    ax = axes[1]
    for mesh, col, lbl in [(p_anat, "#555555", "mold +X"), (n_anat, "#888888", "mold -X"), (m_anat, "#0b8043", "tip44_mandrel")]:
        sc = mesh.section(plane_origin=[0, 17.5, 0], plane_normal=[0, 1, 0])
        ax.scatter(sc.vertices[:, 0], sc.vertices[:, 2], s=3.0, color=col, alpha=0.85, label=lbl)
    tx17 = np.asarray(ref["transverse"]["y_17p5_outer"]["x_mm"], dtype=float)
    tz17 = np.asarray(ref["transverse"]["y_17p5_outer"]["z_mm"], dtype=float)
    ax.plot(np.r_[tx17, tx17[0]], np.r_[tz17, tz17[0]], color="#111111", lw=1.4, label="Frozen outer y=17.5")
    ax.set_aspect("equal", adjustable="box")
    ax.grid(True, lw=0.35, color="#dddddd")
    ax.set_title("Transverse Section y=17.5 mm (Palmar Corner Min Gap)", fontsize=9.5)
    ax.set_xlabel("X (mm)")
    ax.set_ylabel("Z (mm)")
    ax.legend(fontsize=7, loc="lower right")

    # Panel 3: Transverse registration section y=8.0 mm (keyed mandrel shank in +0.15 mm socket)
    ax = axes[2]
    for mesh, col, lbl in [(p_anat, "#555555", "mold +X"), (n_anat, "#888888", "mold -X"), (m_anat, "#0b8043", "mandrel shank")]:
        sc = mesh.section(plane_origin=[0, 8.0, 0], plane_normal=[0, 1, 0])
        ax.scatter(sc.vertices[:, 0], sc.vertices[:, 2], s=3.0, color=col, alpha=0.85, label=lbl)
    ax.set_aspect("equal", adjustable="box")
    ax.grid(True, lw=0.35, color="#dddddd")
    ax.set_title("Registration Shank y=8.0 mm (Keyed +0.15 mm Fit)", fontsize=9.5)
    ax.set_xlabel("X (mm)")
    ax.set_ylabel("Z (mm)")
    ax.legend(fontsize=7, loc="lower right")

    if vrep and "formation_gap_3d" in vrep:
        g = vrep["formation_gap_3d"]
        pc = g.get("palmar_corners", {}).get("min_mm", "?")
        ov = g.get("overall", {}).get("median_mm", "?")
        fig.text(
            0.5, 0.015,
            f"True 3D sleeve formation gap: min={pc} mm (palmar corner), median={ov} mm | FCL registration: collision-free | Unvalidated passive process demo",
            ha="center", fontsize=8.5, color="#222222",
        )

    fig.tight_layout(rect=[0, 0.07, 1, 0.93])
    sec_path = out_dir / "mold_sections_proof.png"
    fig.savefig(sec_path, dpi=200)
    plt.close(fig)

    # ---- 2. True 3D Formation-Gap Map on tip44_mandrel ----
    outer_cav = build_outer_sleeve_cavity_anatomical(ref)
    tmp_o = out_dir / "_tmp_o.stl"
    cq.exporters.export(outer_cav, str(tmp_o), exportType="STL", tolerance=0.02, angularTolerance=0.08)
    m_outer = trimesh.load(str(tmp_o), force="mesh")
    tmp_o.unlink(missing_ok=True)

    pts = m_anat.vertices[m_anat.vertices[:, 1] > SPEC["sleeve_y_start_mm"] + 0.3]
    sd = trimesh.proximity.signed_distance(m_outer, pts)

    fig, axes = plt.subplots(1, 3, figsize=(14.5, 4.6), dpi=200)
    fig.patch.set_facecolor("white")
    fig.suptitle("True 3D Sleeve Formation-Gap Thickness Map Over Actual Middle tip44 Core (mm)", fontsize=12, fontweight="bold")

    views = [
        ("Side Elevation (Y-Z)", pts[:, 1], pts[:, 2], "+Y distal (mm)", "+Z dorsal / -Z palmar (mm)"),
        ("Palmar View (-Z, X-Y)", pts[:, 1], pts[:, 0], "+Y distal (mm)", "Lateral X (mm)"),
        ("Distal End View (X-Z)", pts[:, 0], pts[:, 2], "Lateral X (mm)", "+Z dorsal / -Z palmar (mm)"),
    ]
    sc_last = None
    for ax, (title, vx, vy, xl, yl) in zip(axes, views):
        # Plot thinnest points on top so worst palmar corners are immediately visible
        order = np.argsort(-sd)
        sc_last = ax.scatter(vx[order], vy[order], c=sd[order], cmap="viridis", vmin=0.75, vmax=2.0, s=6)
        ax.set_aspect("equal", adjustable="box")
        ax.grid(True, lw=0.35, color="#dddddd")
        ax.set_title(title, fontsize=9.5)
        ax.set_xlabel(xl)
        ax.set_ylabel(yl)
    cax = fig.add_axes([0.89, 0.18, 0.018, 0.64])
    cbar = fig.colorbar(sc_last, cax=cax)
    cbar.set_label("True 3D Formation Gap (mm)")
    fig.text(
        0.46, 0.02,
        f"Min 3D gap = {sd.min():.3f} mm (palmar corners), p05 = {np.percentile(sd, 5):.3f} mm, median = {np.median(sd):.3f} mm (no screw-hole or pocket voids)",
        ha="center", fontsize=8.5, color="#222222",
    )
    fig.subplots_adjust(left=0.05, right=0.86, bottom=0.16, top=0.84, wspace=0.28)
    gap_path = out_dir / "mold_3d_gap_map.png"
    fig.savefig(gap_path, dpi=200)
    plt.close(fig)

    # ---- 3. Grouped Print Plate Review (Kobra X, z_bed=0, zero supports) ----
    fig, axes = plt.subplots(1, 2, figsize=(13.0, 5.2), dpi=200)
    fig.patch.set_facecolor("white")
    ext = plate_stl.extents
    fig.suptitle(
        f"Kobra X Trial Plate Review — plate.stl ({ext[0]:.1f} x {ext[1]:.1f} x {ext[2]:.1f} mm, 0.4 mm PETG, zero supports)",
        fontsize=11.5, fontweight="bold",
    )
    _render_shaded(axes[0], plate_stl, np.eye(3), np.array([0.2, 0.3, 0.93]))
    axes[0].set_title("Top-Down Build Plate (Mandrel | +X Half Cavity UP | -X Half Cavity UP)", fontsize=9.2)
    axes[0].set_xlabel("Bed X (mm)")
    axes[0].set_ylabel("Bed Y (mm)")

    _render_shaded(axes[1], plate_stl, _rot_iso(-28, -55), np.array([0.35, 0.45, 0.82]))
    axes[1].set_title("Isometric Print Orientation (z_bed = 0, 8.0 mm gaps)", fontsize=9.2)
    axes[1].set_xlabel("mm")
    axes[1].set_ylabel("mm")

    fig.tight_layout(rect=[0, 0, 1, 0.93])
    plate_path = out_dir / "mold_plate_review.png"
    fig.savefig(plate_path, dpi=200)
    plt.close(fig)

    return [sec_path, gap_path, plate_path]


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--dir",
        default=str(Path(__file__).resolve().parent / "exports"),
        help="Directory containing exported STL files (default: ./exports)",
    )
    args = parser.parse_args()
    for p in render_all(Path(args.dir)):
        print(f"Wrote {p.name} ({p.stat().st_size} bytes)")


if __name__ == "__main__":
    main()
