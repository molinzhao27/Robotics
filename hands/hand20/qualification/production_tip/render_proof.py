"""Render solid-filled 4-finger Option-C production-cup tooling proof card."""
from __future__ import annotations

from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import PathPatch
from matplotlib.path import Path as MplPath
import numpy as np
import trimesh

from build import FINGER_DIGITS, checked_nominal, derive_digit_option_c, part_names_for_digit
from verify import _to_trimesh, reconstruct_anatomical_meshes


def _draw_sec(ax, mesh: trimesh.Trimesh, origin, normal, axes_idx: tuple[int, int], fc: str, ec: str, lw: float = 0.85, z: int = 2) -> None:
    sec = mesh.section(plane_origin=origin, plane_normal=normal)
    if sec is None:
        return
    vs, cs = [], []
    for loop in sec.discrete:
        if len(loop) < 3:
            continue
        p2 = loop[:, list(axes_idx)]
        if not np.allclose(p2[0], p2[-1]):
            p2 = np.vstack([p2, p2[0]])
        vs.append(p2)
        cs.extend([MplPath.MOVETO] + [MplPath.LINETO] * (len(p2) - 2) + [MplPath.CLOSEPOLY])
    if vs:
        ax.add_patch(PathPatch(MplPath(np.vstack(vs), cs), facecolor=fc, edgecolor=ec, linewidth=lw, zorder=z))


def render_collection_card(root_dir: Path, digits: tuple[str, ...] = FINGER_DIGITS) -> Path:
    n = len(digits)
    fig, axes = plt.subplots(2, n, figsize=(4.2 * n, 7.8), dpi=180)
    if n == 1:
        axes = np.array([[axes[0]], [axes[1]]])
    fig.patch.set_facecolor("#FAF8F4")
    fig.suptitle(
        "HAND20 Slim Option-C Exact Production-Cup Split-Mold Tooling (Unpowered Trial Only)",
        fontsize=11.0, fontweight="bold", color="#1E1C1A",
    )

    for col, digit in enumerate(digits):
        d_dir = root_dir / digit
        names = part_names_for_digit(digit)
        _, vrep = checked_nominal(d_dir, digit)
        prims = derive_digit_option_c(digit)
        env = prims["envelope"]
        bp = vrep["brep_parity"]
        ew = vrep["extraction_and_walls"]

        m_nail = _to_trimesh(prims["nail"], d_dir / "_cc_nail.stl")
        m_void = trimesh.load(str(d_dir / f"{names['cup_void_ref']}.stl"), force="mesh")
        m_mand = trimesh.load(str(d_dir / f"{names['mandrel']}.stl"), force="mesh")
        m_pos = trimesh.load(str(d_dir / f"{names['mold_pos']}.stl"), force="mesh")
        m_neg = trimesh.load(str(d_dir / f"{names['mold_neg']}.stl"), force="mesh")
        m_anat, p_anat, _ = reconstruct_anatomical_meshes(m_mand, m_pos, m_neg, env)

        ax_top = axes[0, col]
        ax_top.set_facecolor("#FAF8F4"); ax_top.axis("off")
        _draw_sec(ax_top, p_anat, [0.05, 0, 0], [1, 0, 0], (1, 2), "#DCD7CE", "#6E685F", 0.7, 1)
        _draw_sec(ax_top, m_void, [0.0, 0, 0], [1, 0, 0], (1, 2), "#E8B08E", "#98401A", 0.9, 2)
        _draw_sec(ax_top, m_anat, [0.0, 0, 0], [1, 0, 0], (1, 2), "#3D434C", "#1F2328", 0.9, 3)
        _draw_sec(ax_top, m_nail, [0.0, 0, 0], [1, 0, 0], (1, 2), "#FFFFFF", "#1B4F7A", 1.0, 4)
        ax_top.set_xlim(-1, env.mold_y_range_mm[1] + 1.5)
        ax_top.set_ylim(env.mold_z_range_mm[0] - 0.8, env.mold_z_range_mm[1] + 0.8)
        ax_top.set_aspect("equal", adjustable="box")
        tag = "PASS" if vrep["all_passed"] else "FAIL"
        ax_top.set_title(
            f"{digit.title()} L3={prims['length']:.3f} ({tag}) — dVol={bp['vol_diff_pct']:.2f}%",
            fontsize=8.8, fontweight="bold",
        )

        ax_bot = axes[1, col]
        ax_bot.set_facecolor("#FAF8F4"); ax_bot.axis("off")
        _draw_sec(ax_bot, m_void, [0.0, 0, 0], [1, 0, 0], (1, 2), "#E8B08E", "#98401A", 1.0, 2)
        _draw_sec(ax_bot, m_anat, [0.0, 0, 0], [1, 0, 0], (1, 2), "#3D434C", "#1F2328", 1.0, 3)
        _draw_sec(ax_bot, m_nail, [0.0, 0, 0], [1, 0, 0], (1, 2), "#FFFFFF", "#1B4F7A", 1.0, 4)
        ax_bot.set_xlim(6.5, 16.5); ax_bot.set_ylim(-9.8, 9.5); ax_bot.set_aspect("equal", adjustable="box")
        ax_bot.set_title(
            f"p99={bp['mesh_sym_p99_mm']:.4f} mm | floor_pow={ew['projected_powered_seat_floor_min_mm']:.3f}\n"
            f"peel +X/-X={ew['lateral_peel_pos_neg_mm'][0]:.2f}/{ew['lateral_peel_pos_neg_mm'][1]:.2f} | "
            f"{vrep['elastomer_volume_estimate']['exact_cup_net_ml']:.2f} mL",
            fontsize=7.6, color="#1E1C1A",
        )

    fig.tight_layout(rect=[0, 0, 1, 0.94])
    out_png = root_dir / f"production_tip_{n}finger_card.png"
    fig.savefig(out_png, dpi=180)
    plt.close(fig)
    return out_png
