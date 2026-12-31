"""Diagnostic cross-section and indentation figures for the pad_contact study."""

from __future__ import annotations

from pathlib import Path
from typing import Any

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from .study import load_distal_meshes

ROLE_STYLE = {
    "soft_pad": ("#2A9D8F", "Soft pad (elastomer/TPU)", 2.2, 0.25),
    "backing_core": ("#457B9D", "Hard PETG backing / shell", 1.8, 0.20),
    "nail_rim": ("#E63946", "Hard nail / rim (PETG)", 2.2, 0.30),
    "metal_structure": ("#264653", "Metal root / screws", 1.6, 0.25),
}


def _plot_slice(ax, parts_by_role, plane_origin, plane_normal, u_axis, v_axis, title, xlabel, ylabel):
    for role in ("metal_structure", "backing_core", "soft_pad", "nail_rim"):
        color, label, lw, _alpha = ROLE_STYLE[role]
        labeled = False
        for _, mesh in parts_by_role[role]:
            sec = mesh.section(plane_origin=plane_origin, plane_normal=plane_normal)
            if sec is None:
                continue
            for entity in sec.entities:
                pts = sec.vertices[entity.points]
                xs = pts @ u_axis
                ys = pts @ v_axis
                ax.plot(xs, ys, color=color, linewidth=lw, label=label if not labeled else None)
                labeled = True
    ax.set_aspect("equal", adjustable="box")
    ax.grid(True, alpha=0.25)
    ax.set_title(title, fontsize=10, fontweight="bold")
    ax.set_xlabel(xlabel, fontsize=9)
    ax.set_ylabel(ylabel, fontsize=9)


def render_figures(export_dir: str | Path, out_dir: str | Path, summary: dict[str, Any]) -> list[Path]:
    """Generate sagittal/transverse section plots and indentation curves."""
    export_dir = Path(export_dir).resolve()
    out_dir = Path(out_dir).resolve()
    out_dir.mkdir(parents=True, exist_ok=True)
    written: list[Path] = []

    # 1. Cross-sections of middle_dip and thumb_ip (sagittal Y-Z at midline X=0 + transverse X-Z at mid-pad belly)
    fig, axes = plt.subplots(2, 2, figsize=(12.8, 9.6), dpi=160)
    slice_cfg = {
        "middle": (0.0, 18.0),
        "thumb": (0.0, 18.0),
    }
    for row_idx, digit in enumerate(("middle", "thumb")):
        data = load_distal_meshes(export_dir, digit)
        dres = summary["digits"][digit]
        crest = dres["locations"]["palmar_pad_first"]["crest_point_mm"]
        x_mid, y_belly = slice_cfg[digit]
        z_pad_min = crest[2]

        # Sagittal Y-Z at midline X = 0
        ax_s = axes[row_idx, 0]
        _plot_slice(
            ax_s,
            data["parts_by_role"],
            plane_origin=np.array([x_mid, 0.0, 0.0]),
            plane_normal=np.array([1.0, 0.0, 0.0]),
            u_axis=np.array([0.0, 1.0, 0.0]),
            v_axis=np.array([0.0, 0.0, 1.0]),
            title=f"{digit.title()} ({data['link']}) — Sagittal Y-Z slice at X={x_mid:.1f} mm",
            xlabel="Y distal (mm)",
            ylabel="Z dorsal (+) / palmar (-) (mm)",
        )
        for d, ls in ((0.0, "--"), (0.5, "-."), (1.0, ":")):
            ax_s.axhline(z_pad_min + d, color="#F4A261", linestyle=ls, linewidth=1.2, label=f"Palmar platen δ={d:g} mm" if row_idx == 0 else None)
        ax_s.axvline(y_belly, color="#888888", linestyle=":", linewidth=0.9)

        # Transverse X-Z at mid-pad belly Y
        ax_t = axes[row_idx, 1]
        _plot_slice(
            ax_t,
            data["parts_by_role"],
            plane_origin=np.array([0.0, y_belly, 0.0]),
            plane_normal=np.array([0.0, 1.0, 0.0]),
            u_axis=np.array([1.0, 0.0, 0.0]),
            v_axis=np.array([0.0, 0.0, 1.0]),
            title=f"{digit.title()} ({data['link']}) — Transverse X-Z slice at Y={y_belly:.1f} mm",
            xlabel="X radial (-) / rotor (+) (mm)",
            ylabel="Z dorsal (+) / palmar (-) (mm)",
        )
        for d, ls in ((0.0, "--"), (0.5, "-."), (1.0, ":")):
            ax_t.axhline(z_pad_min + d, color="#F4A261", linestyle=ls, linewidth=1.2)

    handles, labels = axes[0, 0].get_legend_handles_labels()
    fig.suptitle("HAND20 Slim Mechanical Distal Pad Stacks (Validated STL Sections, Units: mm)", fontsize=12, fontweight="bold", y=0.985)
    fig.legend(handles, labels, loc="upper center", bbox_to_anchor=(0.5, 0.95), ncol=4, fontsize=8.5, frameon=True)
    fig.tight_layout(rect=[0, 0, 1, 0.89])
    p1 = out_dir / "middle_thumb_sections.png"
    fig.savefig(p1)
    plt.close(fig)
    written.append(p1)

    # 2. Indentation area curves & rigid onset markers for middle + thumb across 3 primary use locations
    fig, axes = plt.subplots(2, 3, figsize=(13.5, 7.6), dpi=160, sharex=True)
    dirs = ("palmar_pad_first", "tip_edge", "lateral_pinch_radial_neg_x")
    dir_titles = {
        "palmar_pad_first": "Palmar Pad-First (-Z)",
        "tip_edge": "Tip Edge (+Y)",
        "lateral_pinch_radial_neg_x": "Lateral Pinch Radial (-X)",
    }
    for r, digit in enumerate(("middle", "thumb")):
        for c, dname in enumerate(dirs):
            ax = axes[r, c]
            loc = summary["digits"][digit]["locations"][dname]
            xs = [s["indent_mm"] for s in loc["sweep"]]
            ys_outer = [s["soft_outer_footprint_area_mm2"] for s in loc["sweep"]]
            ys_solid = [s["soft_slice_solid_area_mm2"] for s in loc["sweep"]]
            ax.plot(xs, ys_outer, "o-", color="#2A9D8F", linewidth=2.0, markersize=4, label="Outer footprint area")
            ax.plot(xs, ys_solid, "s--", color="#1D3557", linewidth=1.3, markersize=3, alpha=0.8, label="Solid wall slice area")

            st = loc["crest_stack"]
            if 0.0 < st["fifty_pct_strain_mm"] <= 2.1:
                ax.axvline(st["fifty_pct_strain_mm"], color="#E9C46A", linestyle="--", linewidth=1.5, label=f"50% wall ({st['fifty_pct_strain_mm']:.2f} mm)")
            if 0.0 < st["conservative_hard_stop_mm"] <= 2.1:
                ax.axvline(st["conservative_hard_stop_mm"], color="#F4A261", linestyle="-", linewidth=1.5, label=f"Soft wall ({st['conservative_hard_stop_mm']:.2f} mm)")
            d_nail = loc["rigid_onset_mm"]["nail_rim"]["delta_mm"]
            if d_nail is not None and 0.0 <= d_nail <= 2.1:
                ax.axvline(d_nail, color="#E63946", linestyle="-.", linewidth=1.6, label=f"Nail onset ({d_nail:.2f} mm)")
            elif d_nail is not None and d_nail < 0:
                ax.text(0.04, 0.86, f"NAIL OVERHANG ({d_nail:.2f} mm)", transform=ax.transAxes, color="#E63946", fontsize=8, fontweight="bold")
            d_back = loc["rigid_onset_mm"]["backing_core"]["delta_mm"]
            if d_back is not None and d_back < 0:
                ax.text(0.04, 0.74, f"SHELL OVERHANG ({d_back:.2f} mm)", transform=ax.transAxes, color="#457B9D", fontsize=8, fontweight="bold")
            d_md = loc["rigid_onset_mm"]["metal_structure_distal"]["delta_mm"]
            if d_md is not None and 0.0 <= d_md <= 2.1:
                ax.axvline(d_md, color="#264653", linestyle=":", linewidth=1.6, label=f"Distal metal ({d_md:.2f} mm)")
            ax.set_xlim(-0.05, 2.15)

            ax.grid(True, alpha=0.25)
            if r == 0:
                ax.set_title(dir_titles[dname], fontsize=10, fontweight="bold")
            if c == 0:
                ax.set_ylabel(f"{digit.title()} area (mm²)", fontsize=9, fontweight="bold")
            if r == 1:
                ax.set_xlabel("Geometric platen indent δ (mm)", fontsize=9)
            ax.legend(fontsize=7.2, loc="lower right")

    fig.suptitle("Geometric Platen Contact Area vs Rigid Onset (Purely Geometric — No Assumed Modulus/Force)", fontsize=11.5, fontweight="bold")
    fig.tight_layout(rect=[0, 0, 1, 0.95])
    p2 = out_dir / "indentation_contact_curves.png"
    fig.savefig(p2)
    plt.close(fig)
    written.append(p2)

    return written
