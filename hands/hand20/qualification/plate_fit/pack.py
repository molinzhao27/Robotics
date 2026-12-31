"""Kobra X (250 x 250 mm) multi-plate shelf packer, visual plate maps, and outline gallery."""
from __future__ import annotations

from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Any

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon, Rectangle
import numpy as np

from . import NON_POWERED_LAB_LABEL
from .analyze import STOCK_PROFILES, PartQualification

BED_W_MM = 250.0
BED_D_MM = 250.0
MARGIN_MM = 15.0
GAP_MM = 10.0  # >= 8 mm inter-part clearance incl. 3-5 mm brim room

VERDICT_COLORS = {
    "RESLICE_PALM_COVER": "#1B5E20",
    "SEND_LINUX_NEW_PANEL_TRIAL": "#1565C0",
    "SEND_LINUX_NEW_NAIL_TRIAL": "#00838F",
    "SUPPLEMENTAL_EXTERNAL_TPU95A_TRIAL": "#6A1B9A",
    "HOLD_CAST_MOLD": "#AD1457",
    "SEND_LINUX_PILOT": "#2E7D32",
    "SEND_LINUX_PILOT_ARACHNE65": "#00838F",
    "LAB_FIT_PILOT_PSA_HOLD": "#EF6C00",
    "HOLD_RETENTION_AIRBORNE_PSA": "#C62828",
    "HOLD_EXTERNAL_TPU": "#6A1B9A",
}


@dataclass
class Placement:
    name: str
    stock_group: str
    verdict: str
    bed_xy_mm: list[float]
    size_mm: list[float]
    orientation: str
    bed_adhesion: str
    support_strategy: str


@dataclass
class PlateLayout:
    plate_id: str
    title: str
    stock_group: str
    ace_pro_compatible: bool
    send_to_linux_now: bool
    bed_mm: list[float]
    gap_mm: float
    margin_mm: float
    stock_profile: dict[str, Any]
    placements: list[Placement]
    min_clearance_verified_mm: float

    def to_dict(self) -> dict[str, Any]:
        d = asdict(self)
        d["placements"] = [asdict(p) for p in self.placements]
        return d


def pack_plate(
    plate_id: str,
    title: str,
    stock_group: str,
    parts: list[PartQualification],
    *,
    send_to_linux_now: bool,
    gap_mm: float = GAP_MM,
    margin_mm: float = MARGIN_MM,
) -> PlateLayout:
    """Deterministic shelf-packer onto Kobra X 250x250 mm bed with >= gap_mm clearance."""
    # Sort tallest Y first for clean compact rows
    ordered = sorted(parts, key=lambda p: (-p.selected_orientation["size_mm"][1], p.name))
    cursor_x = margin_mm
    cursor_y = margin_mm
    row_h = 0.0
    placements: list[Placement] = []

    for p in ordered:
        sx, sy, sz = p.selected_orientation["size_mm"]
        if cursor_x + sx > BED_W_MM - margin_mm and cursor_x > margin_mm:
            cursor_x = margin_mm
            cursor_y += row_h + gap_mm
            row_h = 0.0
        if cursor_y + sy > BED_D_MM - margin_mm:
            raise ValueError(f"Plate {plate_id} exceeded 250x250 mm Kobra X bed at part {p.name}")
        cx = cursor_x + 0.5 * sx
        cy = cursor_y + 0.5 * sy
        placements.append(
            Placement(
                name=p.name,
                stock_group=p.stock_group,
                verdict=p.verdict,
                bed_xy_mm=[round(cx, 2), round(cy, 2)],
                size_mm=[round(sx, 2), round(sy, 2), round(sz, 2)],
                orientation=p.selected_orientation["name"],
                bed_adhesion=p.bed_adhesion,
                support_strategy=p.support_strategy,
            )
        )
        cursor_x += sx + gap_mm
        row_h = max(row_h, sy)

    # Verify pairwise axis-aligned XY clearance
    min_clr = float("inf")
    for i in range(len(placements)):
        a = placements[i]
        ax0, ax1 = a.bed_xy_mm[0] - 0.5 * a.size_mm[0], a.bed_xy_mm[0] + 0.5 * a.size_mm[0]
        ay0, ay1 = a.bed_xy_mm[1] - 0.5 * a.size_mm[1], a.bed_xy_mm[1] + 0.5 * a.size_mm[1]
        for j in range(i + 1, len(placements)):
            b = placements[j]
            bx0, bx1 = b.bed_xy_mm[0] - 0.5 * b.size_mm[0], b.bed_xy_mm[0] + 0.5 * b.size_mm[0]
            by0, by1 = b.bed_xy_mm[1] - 0.5 * b.size_mm[1], b.bed_xy_mm[1] + 0.5 * b.size_mm[1]
            dx = max(0.0, max(ax0 - bx1, bx0 - ax1))
            dy = max(0.0, max(ay0 - by1, by0 - ay1))
            d = float(np.hypot(dx, dy))
            if d < min_clr:
                min_clr = d
    if min_clr == float("inf"):
        min_clr = gap_mm

    stock = STOCK_PROFILES[stock_group]
    return PlateLayout(
        plate_id=plate_id,
        title=title,
        stock_group=stock_group,
        ace_pro_compatible=bool(stock["ace_pro_compatible"]),
        send_to_linux_now=send_to_linux_now,
        bed_mm=[BED_W_MM, BED_D_MM],
        gap_mm=gap_mm,
        margin_mm=margin_mm,
        stock_profile=stock,
        placements=placements,
        min_clearance_verified_mm=round(min_clr, 2),
    )


def render_plate_map(plate: PlateLayout, parts_by_name: dict[str, PartQualification], out_png: Path) -> None:
    """Render a 250x250 mm Kobra X bed plate map with part outlines, labels, and stock badges."""
    fig, ax = plt.subplots(figsize=(8.2, 8.6), dpi=160)
    ax.add_patch(Rectangle((0, 0), BED_W_MM, BED_D_MM, fill=True, facecolor="#FAFAFA", edgecolor="#222222", lw=1.8))
    ax.add_patch(
        Rectangle(
            (plate.margin_mm, plate.margin_mm),
            BED_W_MM - 2 * plate.margin_mm,
            BED_D_MM - 2 * plate.margin_mm,
            fill=False,
            edgecolor="#90A4AE",
            ls="--",
            lw=0.9,
        )
    )

    for pl in plate.placements:
        pq = parts_by_name[pl.name]
        cx, cy = pl.bed_xy_mm
        sx, sy, sz = pl.size_mm
        col = VERDICT_COLORS.get(pl.verdict, "#37474F")

        # Bounding clearance box + actual XY convex outline
        ax.add_patch(
            Rectangle((cx - 0.5 * sx, cy - 0.5 * sy), sx, sy, fill=False, edgecolor=col, ls=":", lw=0.8, alpha=0.7)
        )
        if pq.xy_outline_mm:
            poly_pts = np.array(pq.xy_outline_mm, dtype=np.float64) + np.array([cx, cy])
            ax.add_patch(Polygon(poly_pts, closed=True, facecolor=col, edgecolor="#111111", alpha=0.28, lw=1.1))
        short_lbl = pl.name.replace("plate_", "")
        ax.text(cx, cy, f"{short_lbl}\n{sx:.0f}x{sy:.0f}x{sz:.0f}", ha="center", va="center", fontsize=6.5, fontweight="bold")

    ace_badge = "ACE PRO: YES" if plate.ace_pro_compatible else "ACE PRO: NO (EXTERNAL/MOLD ONLY)"
    send_badge = "SEND TO LINUX NOW" if plate.send_to_linux_now else "HOLD — DO NOT SEND TO FDM ACE"
    ax.set_xlim(-5, BED_W_MM + 5)
    ax.set_ylim(-5, BED_D_MM + 5)
    ax.set_aspect("equal")
    ax.set_xlabel("Kobra X Bed X (mm)", fontsize=9)
    ax.set_ylabel("Kobra X Bed Y (mm)", fontsize=9)
    ax.grid(True, ls=":", alpha=0.35)
    ax.set_title(
        f"{plate.title} ({len(plate.placements)} parts, min gap={plate.min_clearance_verified_mm:.1f} mm)\n"
        f"{ace_badge}  |  {send_badge}\n"
        f"{NON_POWERED_LAB_LABEL}",
        fontsize=8.5,
    )
    out_png.parent.mkdir(parents=True, exist_ok=True)
    fig.tight_layout()
    fig.savefig(out_png, dpi=160)
    plt.close(fig)


def render_outline_gallery(parts: list[PartQualification], out_png: Path) -> None:
    """Render individual XY footprint outlines of all parts color-coded by verdict."""
    n = len(parts)
    cols = 6
    rows = max(1, (n + cols - 1) // cols)
    fig, axes = plt.subplots(rows, cols, figsize=(15.5, 2.5 * rows + 0.9), dpi=150)
    axes_flat = np.atleast_1d(axes).ravel()

    for idx, ax in enumerate(axes_flat):
        if idx >= n:
            ax.axis("off")
            continue
        p = parts[idx]
        col = VERDICT_COLORS.get(p.verdict, "#37474F")
        if p.xy_outline_mm:
            pts = np.array(p.xy_outline_mm, dtype=np.float64)
            ax.add_patch(Polygon(pts, closed=True, facecolor=col, edgecolor="#111111", alpha=0.35, lw=1.1))
            pad = max(3.0, 0.18 * max(p.selected_orientation["size_mm"][:2]))
            ax.set_xlim(pts[:, 0].min() - pad, pts[:, 0].max() + pad)
            ax.set_ylim(pts[:, 1].min() - pad, pts[:, 1].max() + pad)
        ax.set_aspect("equal")
        ax.grid(True, ls=":", alpha=0.3)
        ax.tick_params(labelsize=6)
        sx, sy, sz = p.selected_orientation["size_mm"]
        short = p.name.replace("plate_", "")
        ax.set_title(f"{short}\n{p.verdict}\n{sx:.1f}x{sy:.1f}x{sz:.1f} | p02={p.wall_3d_mm['p02']:.2f}", fontsize=6.5, color=col)

    fig.suptitle(f"HAND20 Slim Plate — Individual Oriented Footprints & Verdicts ({n} parts) | {NON_POWERED_LAB_LABEL}", fontsize=10)
    out_png.parent.mkdir(parents=True, exist_ok=True)
    fig.tight_layout(rect=[0, 0, 1, 0.96])
    fig.savefig(out_png, dpi=150)
    plt.close(fig)
