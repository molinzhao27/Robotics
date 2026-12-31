"""1:1 vector SVG, calibrated A4 / US Letter tiled PDF, standalone middle-finger
trial PDF with clocking/tip-closure diagrams, and software PNG proof renderer
for the HAND20 A Seam textile kit.
"""
from __future__ import annotations

import math
from pathlib import Path
from typing import Any

from .measure import CAP_RINGS, RELEASE, TOLERANCE_MM, Piece

PAPERS: dict[str, tuple[float, float]] = {
    "a4": (210.0, 297.0),
    "letter": (215.9, 279.4),
}

SAFE_MARGIN_MM = 12.0     # print-safe margin on all 4 edges of every tiled sheet
OVERLAP_MM = 15.0         # tile overlap strip for crosshair alignment & taping
HEADER_BAND_MM = 10.0     # reserved strip inside printable area for tile header
PT_PER_MM = 72.0 / 25.4

HEX_CUT = "#181818"
HEX_STITCH = "#1D5FA7"
HEX_CUFF = "#B83A2D"
HEX_FOLD = "#0F766E"
HEX_REF = "#6B7280"
HEX_FILL = "#F8F8F6"
HEX_GRID = "#CBD5E1"
HEX_TEXT = "#111827"
HEX_MUTED = "#4B5563"


def _require_reportlab():
    """Lazily import optional ReportLab PDF backend (requirements-drawings.txt)."""
    try:
        from reportlab.lib.colors import HexColor
        from reportlab.pdfgen import canvas as rl_canvas
    except ModuleNotFoundError as exc:
        raise RuntimeError(
            "PDF export requires optional 'reportlab' (see requirements-drawings.txt). "
            "Install with `pip install -r requirements-drawings.txt` (or `pip install reportlab`), "
            "or run with `--papers none` to emit SVG and JSON without PDF."
        ) from exc
    palette = {
        "cut": HexColor(HEX_CUT),
        "stitch": HexColor(HEX_STITCH),
        "cuff": HexColor(HEX_CUFF),
        "fold": HexColor(HEX_FOLD),
        "ref": HexColor(HEX_REF),
        "fill": HexColor(HEX_FILL),
        "grid": HexColor(HEX_GRID),
        "text": HexColor(HEX_TEXT),
        "muted": HexColor(HEX_MUTED),
        "white": HexColor("#FFFFFF"),
        "subtle": HexColor("#E5E7EB"),
    }
    return rl_canvas, palette


def layout_master(kit: dict[str, Any], margin: float = 10.0, gap: float = 10.0) -> dict[str, Any]:
    """Arrange all full-kit pieces on a compact 2-row master sheet with zero overlap or clipping."""
    pieces: list[Piece] = kit["pieces"]
    by_id = {p.piece_id: p for p in pieces}

    row1_ids = ["DIGIT_INDEX", "DIGIT_MIDDLE", "DIGIT_RING", "DIGIT_LITTLE", "DIGIT_THUMB"]
    row2_ids = ["PALM_PALMAR", "PALM_DORSAL"]
    web_ids = ["WEB_IM", "WEB_MR", "WEB_RL"]

    placements: list[dict[str, Any]] = []

    def place_piece(p: Piece, ox: float, oy: float):
        x0, y0, x1, y1 = p.bbox()
        dx, dy = ox - x0, oy - y0
        placements.append({
            "piece": p,
            "dx": round(dx, 3),
            "dy": round(dy, 3),
            "bbox": [round(ox, 3), round(oy, 3), round(ox + (x1 - x0), 3), round(oy + (y1 - y0), 3)],
        })
        return ox + (x1 - x0), oy + (y1 - y0)

    # Row 2 (bottom): PALM_PALMAR, PALM_DORSAL, then 3 web gussets + CUFF_BAND_REF
    cur_x = margin
    row2_y = margin + 9.0
    row2_max_y = row2_y
    for pid in row2_ids:
        p = by_id[pid]
        nx, ny = place_piece(p, cur_x, row2_y)
        row2_max_y = max(row2_max_y, ny)
        cur_x = nx + gap + 2.0

    web_x = cur_x
    web_y = row2_y + 30.0
    web_max_y = web_y
    for wid in web_ids:
        p = by_id[wid]
        nx, ny = place_piece(p, web_x, web_y)
        web_max_y = max(web_max_y, ny)
        web_x = nx + gap
    row2_max_y = max(row2_max_y, web_max_y)

    cuff_p = by_id["CUFF_BAND_REF"]
    cuff_x1, _ = place_piece(cuff_p, cur_x, row2_y + 2.0)
    row2_right = max(web_x - gap, cuff_x1)

    # Row 1 (top): 5 Finger Tubes
    row1_y = row2_max_y + gap + 9.0
    cur_x = margin
    row1_max_y = row1_y
    for pid in row1_ids:
        p = by_id[pid]
        nx, ny = place_piece(p, cur_x, row1_y)
        row1_max_y = max(row1_max_y, ny)
        cur_x = nx + gap

    total_w = max(cur_x - gap, row2_right) + margin
    total_h = row1_max_y + margin + 6.0

    return {
        "width_mm": round(total_w, 2),
        "height_mm": round(total_h, 2),
        "margin_mm": margin,
        "placements": placements,
        "scale_box": [round(total_w - margin - 100.0, 2), round(total_h - margin - 16.0, 2), 100.0, 16.0],
    }


def _svg_pts(pts: list[tuple[float, float]], dx: float, dy: float, H: float) -> str:
    return " ".join(f"{x + dx:.2f},{H - (y + dy):.2f}" for x, y in pts)


def write_master_svg(kit: dict[str, Any], out_path: Path, layout: dict[str, Any] | None = None) -> dict[str, Any]:
    """Write a complete, zero-clipping 1:1 millimetre SVG of the full right-hand kit."""
    if layout is None:
        layout = layout_master(kit)
    W = layout["width_mm"]
    svg_header = 24.0
    H = round(layout["height_mm"] + svg_header, 2)
    margin = layout["margin_mm"]
    rel = kit.get("release", RELEASE)

    lines = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{W:.2f}mm" height="{H:.2f}mm" '
        f'viewBox="0 0 {W:.2f} {H:.2f}">',
        "<style>"
        "text{font-family:Helvetica,Arial,sans-serif;fill:#111827}"
        ".cut{fill:#f8f8f6;stroke:#181818;stroke-width:0.35}"
        ".stitch{fill:none;stroke:#1d5fa7;stroke-width:0.25;stroke-dasharray:2.2,1.4}"
        ".cutout{fill:#ffffff;stroke:#181818;stroke-width:0.35}"
        ".cuff{fill:none;stroke:#b83a2d;stroke-width:0.28;stroke-dasharray:1.5,1.0}"
        ".fold{fill:none;stroke:#0f766e;stroke-width:0.26;stroke-dasharray:3.0,1.2}"
        ".ref{fill:none;stroke:#6b7280;stroke-width:0.22;stroke-dasharray:1.2,1.2}"
        ".notch{stroke:#181818;stroke-width:0.30}"
        ".grain{stroke:#374151;stroke-width:0.25}"
        "</style>",
        f'<rect x="0" y="0" width="{W:.2f}" height="{H:.2f}" fill="#ffffff"/>',
        f'<text x="{margin:.1f}" y="{margin + 4.5:.1f}" font-size="5.0" font-weight="bold">'
        f'HAND20 A Seam ({kit["profile"]}, {rel}, right hand) — 1:1 parametric cutting pattern (mm)</text>',
        f'<text x="{margin:.1f}" y="{margin + 9.5:.1f}" font-size="3.0" fill="#4b5563">'
        f'Ease: -{(1 - kit["ease_circumferential"]) * 100:.1f}% circ / -{(1 - kit["ease_axial"]) * 100:.1f}% axial. '
        f'Solid black = cut line, dashed blue = stitch/bond line ({kit["seam_allowance_mm"]:.1f} mm lap), teal = 3h ulnar fold, red = cuff_tongue. '
        'Untested prototype; never heat-press on PETG.</text>',
    ]

    sb_x = W - margin - 100.0
    sb_y = margin + 1.0
    lines.append(f'<rect x="{sb_x:.2f}" y="{sb_y:.2f}" width="100.00" height="15.00" fill="none" stroke="#181818" stroke-width="0.4"/>')
    for tick in range(10, 100, 10):
        th = 4.0 if tick == 50 else 2.5
        lines.append(f'<line x1="{sb_x + tick:.2f}" y1="{sb_y:.2f}" x2="{sb_x + tick:.2f}" y2="{sb_y + th:.2f}" stroke="#181818" stroke-width="0.25"/>')
    lines.append(f'<text x="{sb_x + 50:.2f}" y="{sb_y + 11.0:.2f}" font-size="3.0" text-anchor="middle" font-weight="bold">'
                 '100.0 mm scale check (10 mm ticks) — print at 100%</text>')

    for pl in layout["placements"]:
        p: Piece = pl["piece"]
        dx, dy = pl["dx"], pl["dy"]
        x0, y0, x1, _ = pl["bbox"]
        lines.append(f'<g id="{p.piece_id}">')
        lines.append(f'  <polygon class="cut" points="{_svg_pts(p.cut_poly, dx, dy, H)}"/>')
        lines.append(f'  <polygon class="stitch" points="{_svg_pts(p.stitch_poly, dx, dy, H)}"/>')
        for co in p.cutouts:
            lines.append(f'  <polygon class="cutout" points="{_svg_pts(co["points"], dx, dy, H)}"/>')
            cx, cy = co["center_mm"]
            lines.append(f'  <text x="{cx + dx:.2f}" y="{H - (cy + dy) - 1.5:.2f}" font-size="2.4" text-anchor="middle" font-weight="bold" fill="#b83a2d">Thumb aperture</text>')
            lines.append(f'  <text x="{cx + dx:.2f}" y="{H - (cy + dy) + 2.2:.2f}" font-size="2.3" text-anchor="middle" fill="#b83a2d">{co["perimeter_mm"]:.1f} mm</text>')
        for rl in p.ref_lines:
            cls = "cuff" if rl["style"] == "cuff" else ("fold" if rl["style"] == "fold" else "ref")
            if rl["style"] == "bolt":
                bx, by = rl["points"][0]
                lines.append(f'  <circle cx="{bx + dx:.2f}" cy="{H - (by + dy):.2f}" r="1.2" fill="none" stroke="#b83a2d" stroke-width="0.3"/>')
            elif rl.get("closed"):
                lines.append(f'  <polygon class="{cls}" points="{_svg_pts(rl["points"], dx, dy, H)}"/>')
            else:
                lines.append(f'  <polyline class="{cls}" points="{_svg_pts(rl["points"], dx, dy, H)}"/>')
        for n in p.notches:
            nx, ny = n["x"] + dx, H - (n["y"] + dy)
            side = n["side"]
            tx = -2.2 if side == "left" else (2.2 if side == "right" else 0.0)
            ty = 2.2 if side == "bottom" else (-2.2 if side == "top" else 0.0)
            if side == "aperture":
                lines.append(f'  <circle cx="{nx:.2f}" cy="{ny:.2f}" r="0.8" fill="#b83a2d"/>')
                lines.append(f'  <text x="{nx + 1.4:.2f}" y="{ny - 1.0:.2f}" font-size="2.0" fill="#b83a2d">{n["label"]}</text>')
            else:
                lines.append(f'  <line class="notch" x1="{nx:.2f}" y1="{ny:.2f}" x2="{nx + tx:.2f}" y2="{ny + ty:.2f}"/>')
                lx = nx + tx * 1.4
                ly = ny + (4.2 if side == "top" else ty * 1.4 + 0.8)
                anc = "end" if side == "left" else ("start" if side == "right" else "middle")
                lines.append(f'  <text x="{lx:.2f}" y="{ly:.2f}" font-size="2.0" text-anchor="{anc}" fill="#374151">{n["label"]}</text>')
        if p.grain_arrow:
            g = p.grain_arrow
            gx, gy = g["x"] + dx, H - (g["y"] + dy)
            wl, cl = 0.5 * g["wale_len"], 0.5 * g["course_len"]
            if wl > 0:
                lines.append(f'  <line class="grain" x1="{gx:.2f}" y1="{gy - wl:.2f}" x2="{gx:.2f}" y2="{gy + wl:.2f}"/>')
            if cl > 0:
                lines.append(f'  <line class="grain" x1="{gx - cl:.2f}" y1="{gy:.2f}" x2="{gx + cl:.2f}" y2="{gy:.2f}"/>')
            if g.get("label_course"):
                lines.append(f'  <text x="{gx:.2f}" y="{gy - 1.2:.2f}" font-size="2.0" text-anchor="middle" fill="#4b5563">{g["label_course"]}</text>')

        lcx = 0.5 * (x0 + x1)
        lby = H - y0 + 4.0
        lines.append(f'  <text x="{lcx:.2f}" y="{lby:.2f}" font-size="2.9" font-weight="bold" text-anchor="middle">{p.title}</text>')
        lines.append(f'  <text x="{lcx:.2f}" y="{lby + 3.4:.2f}" font-size="2.2" text-anchor="middle" fill="#4b5563">{p.subtitle}</text>')
        lines.append("</g>")

    lines.append("</svg>")
    out_path.write_text("\n".join(lines) + "\n")
    return layout


def write_middle_trial_svg(trial: dict[str, Any], out_path: Path) -> None:
    """Write a standalone 1:1 SVG for the single-finger middle trial."""
    p: Piece = trial["pieces"][0]
    x0, y0, x1, y1 = p.bbox()
    margin = 14.0
    W = max(180.0, (x1 - x0) + 2.0 * margin + 75.0)
    H = max(145.0, (y1 - y0) + 2.0 * margin + 20.0)
    dx, dy = margin - x0, margin + 10.0 - y0
    layout = {
        "width_mm": round(W, 2),
        "height_mm": round(H, 2),
        "margin_mm": margin,
        "placements": [{"piece": p, "dx": dx, "dy": dy, "bbox": [margin, margin + 10.0, margin + (x1 - x0), margin + 10.0 + (y1 - y0)]}],
    }
    write_master_svg(
        {
            "profile": trial["profile"],
            "release": trial.get("release", RELEASE),
            "ease_circumferential": trial["ease_circumferential"],
            "ease_axial": trial["ease_axial"],
            "seam_allowance_mm": trial["seam_allowance_mm"],
            "pieces": [p],
        },
        out_path,
        layout=layout,
    )


def _draw_piece_pdf(c, pal: dict[str, Any], p: Piece, dx: float, dy: float) -> None:
    def path_poly(pts, closed=True):
        path = c.beginPath()
        path.moveTo((pts[0][0] + dx) * PT_PER_MM, (pts[0][1] + dy) * PT_PER_MM)
        for px, py in pts[1:]:
            path.lineTo((px + dx) * PT_PER_MM, (py + dy) * PT_PER_MM)
        if closed:
            path.close()
        return path

    c.saveState()
    c.setFillColor(pal["fill"])
    c.setStrokeColor(pal["cut"])
    c.setLineWidth(0.35 * PT_PER_MM)
    c.drawPath(path_poly(p.cut_poly, True), stroke=1, fill=1)

    c.setStrokeColor(pal["stitch"])
    c.setLineWidth(0.25 * PT_PER_MM)
    c.setDash([2.2 * PT_PER_MM, 1.4 * PT_PER_MM])
    c.drawPath(path_poly(p.stitch_poly, True), stroke=1, fill=0)
    c.setDash([])

    for co in p.cutouts:
        c.setFillColor(pal["white"])
        c.setStrokeColor(pal["cut"])
        c.setLineWidth(0.35 * PT_PER_MM)
        c.drawPath(path_poly(co["points"], True), stroke=1, fill=1)
        cx, cy = co["center_mm"]
        c.setFillColor(pal["cuff"])
        c.setFont("Helvetica-Bold", 6.2)
        c.drawCentredString((cx + dx) * PT_PER_MM, (cy + dy + 2.0) * PT_PER_MM, "Thumb aperture")
        c.setFont("Helvetica", 6.0)
        c.drawCentredString((cx + dx) * PT_PER_MM, (cy + dy - 2.2) * PT_PER_MM, f"{co['perimeter_mm']:.1f} mm")

    for rl in p.ref_lines:
        if rl["style"] == "bolt":
            bx, by = rl["points"][0]
            c.setStrokeColor(pal["cuff"])
            c.setLineWidth(0.30 * PT_PER_MM)
            c.circle((bx + dx) * PT_PER_MM, (by + dy) * PT_PER_MM, 1.2 * PT_PER_MM, stroke=1, fill=0)
            continue
        if rl["style"] == "cuff":
            c.setStrokeColor(pal["cuff"])
            c.setDash([1.5 * PT_PER_MM, 1.0 * PT_PER_MM])
        elif rl["style"] == "fold":
            c.setStrokeColor(pal["fold"])
            c.setDash([3.0 * PT_PER_MM, 1.2 * PT_PER_MM])
        else:
            c.setStrokeColor(pal["ref"])
            c.setDash([1.2 * PT_PER_MM, 1.2 * PT_PER_MM])
        c.setLineWidth(0.25 * PT_PER_MM)
        c.drawPath(path_poly(rl["points"], bool(rl.get("closed"))), stroke=1, fill=0)
        c.setDash([])

    c.setFont("Helvetica", 6.8)
    for n in p.notches:
        nx, ny = (n["x"] + dx) * PT_PER_MM, (n["y"] + dy) * PT_PER_MM
        side = n["side"]
        if side == "aperture":
            c.setFillColor(pal["cuff"])
            c.circle(nx, ny, 0.8 * PT_PER_MM, stroke=0, fill=1)
            c.drawString(nx + 1.4 * PT_PER_MM, ny + 0.8 * PT_PER_MM, n["label"])
        else:
            tx = (-2.4 if side == "left" else (2.4 if side == "right" else 0.0)) * PT_PER_MM
            ty = (-2.4 if side == "bottom" else (2.4 if side == "top" else 0.0)) * PT_PER_MM
            c.setStrokeColor(pal["cut"])
            c.setLineWidth(0.30 * PT_PER_MM)
            c.line(nx, ny, nx + tx, ny + ty)
            c.setFillColor(pal["text"])
            if side == "left":
                c.drawRightString(nx + tx - 1.1 * PT_PER_MM, ny - 2.0, n["label"])
            elif side == "right":
                c.drawString(nx + tx + 1.1 * PT_PER_MM, ny - 2.0, n["label"])
            elif side == "top":
                c.drawCentredString(nx, ny + ty + 1.4 * PT_PER_MM, n["label"])
            else:
                c.drawCentredString(nx, ny + ty - 6.4, n["label"])

    if p.grain_arrow:
        g = p.grain_arrow
        gx, gy = (g["x"] + dx) * PT_PER_MM, (g["y"] + dy) * PT_PER_MM
        wl, cl = 0.5 * g["wale_len"] * PT_PER_MM, 0.5 * g["course_len"] * PT_PER_MM
        c.setStrokeColor(pal["muted"])
        c.setLineWidth(0.28 * PT_PER_MM)
        if wl > 0:
            c.line(gx, gy - wl, gx, gy + wl)
            c.line(gx, gy + wl, gx - 1.1 * PT_PER_MM, gy + wl - 1.9 * PT_PER_MM)
            c.line(gx, gy + wl, gx + 1.1 * PT_PER_MM, gy + wl - 1.9 * PT_PER_MM)
        if cl > 0:
            c.line(gx - cl, gy, gx + cl, gy)
            c.line(gx - cl, gy, gx - cl + 1.9 * PT_PER_MM, gy + 1.1 * PT_PER_MM)
            c.line(gx - cl, gy, gx - cl + 1.9 * PT_PER_MM, gy - 1.1 * PT_PER_MM)
            c.line(gx + cl, gy, gx + cl - 1.9 * PT_PER_MM, gy + 1.1 * PT_PER_MM)
            c.line(gx + cl, gy, gx + cl - 1.9 * PT_PER_MM, gy - 1.1 * PT_PER_MM)
        c.setFillColor(pal["text"])
        c.setFont("Helvetica", 6.6)
        if g.get("label_course"):
            c.drawCentredString(gx, gy + 1.8 * PT_PER_MM, g["label_course"])

    x0, y0, x1, _ = p.bbox()
    lcx = (0.5 * (x0 + x1) + dx) * PT_PER_MM
    lby = (y0 + dy - 4.4) * PT_PER_MM
    c.setFillColor(pal["text"])
    c.setFont("Helvetica-Bold", 8.2)
    c.drawCentredString(lcx, lby, p.title)
    c.setFillColor(pal["muted"])
    c.setFont("Helvetica", 6.8)
    c.drawCentredString(lcx, lby - 3.6 * PT_PER_MM, p.subtitle)
    c.restoreState()


def _draw_scale_box(c, pal: dict[str, Any], x_mm: float, y_mm: float, w_mm: float = 100.0, h_mm: float = 50.0) -> None:
    c.saveState()
    c.setStrokeColor(pal["cut"])
    c.setLineWidth(0.40 * PT_PER_MM)
    c.rect(x_mm * PT_PER_MM, y_mm * PT_PER_MM, w_mm * PT_PER_MM, h_mm * PT_PER_MM, stroke=1, fill=0)
    c.setLineWidth(0.22 * PT_PER_MM)
    for t in range(10, int(w_mm), 10):
        th = 4.5 if t == 50 else 2.5
        c.line((x_mm + t) * PT_PER_MM, y_mm * PT_PER_MM, (x_mm + t) * PT_PER_MM, (y_mm + th) * PT_PER_MM)
    for t in range(10, int(h_mm), 10):
        tw = 4.5 if t == 25 else 2.5
        c.line(x_mm * PT_PER_MM, (y_mm + t) * PT_PER_MM, (x_mm + tw) * PT_PER_MM, (y_mm + t) * PT_PER_MM)
    c.setFillColor(pal["text"])
    c.setFont("Helvetica-Bold", 8.0)
    c.drawCentredString((x_mm + 0.5 * w_mm) * PT_PER_MM, (y_mm + 0.58 * h_mm) * PT_PER_MM,
                        f"{w_mm:.0f} x {h_mm:.0f} mm scale check")
    c.setFillColor(pal["muted"])
    c.setFont("Helvetica", 6.8)
    c.drawCentredString((x_mm + 0.5 * w_mm) * PT_PER_MM, (y_mm + 0.36 * h_mm) * PT_PER_MM,
                        "Print at 100% / Actual Size (disable Fit-to-Page).")
    c.drawCentredString((x_mm + 0.5 * w_mm) * PT_PER_MM, (y_mm + 0.18 * h_mm) * PT_PER_MM,
                        "Check both axes with a steel ruler before cutting.")
    c.restoreState()


def _draw_clocking_and_tip_diagram(c, pal: dict[str, Any], x_mm: float, y_mm: float, w_mm: float) -> None:
    """Draw a clear, labeled cross-section clocking diagram + asymmetric tip-closure diagram."""
    c.saveState()
    h_mm = 42.0
    c.setStrokeColor(pal["grid"])
    c.setLineWidth(0.25 * PT_PER_MM)
    c.rect(x_mm * PT_PER_MM, y_mm * PT_PER_MM, w_mm * PT_PER_MM, h_mm * PT_PER_MM)

    c.setFillColor(pal["text"])
    c.setFont("Helvetica-Bold", 6.6)
    c.drawString((x_mm + 2.5) * PT_PER_MM, (y_mm + h_mm - 4.5) * PT_PER_MM, "Tube clocking (right)")

    cx = (x_mm + 23.0) * PT_PER_MM
    cy = (y_mm + 19.5) * PT_PER_MM
    rx, ry = 8.2 * PT_PER_MM, 6.8 * PT_PER_MM
    c.setStrokeColor(pal["cut"])
    c.setLineWidth(0.35 * PT_PER_MM)
    c.ellipse(cx - rx, cy - ry, cx + rx, cy + ry, stroke=1, fill=0)
    c.setStrokeColor(pal["stitch"])
    c.setLineWidth(0.65 * PT_PER_MM)
    c.line(cx - 4.8 * PT_PER_MM, cy + ry + 0.8 * PT_PER_MM, cx + 4.8 * PT_PER_MM, cy + ry + 0.8 * PT_PER_MM)
    c.setStrokeColor(pal["cuff"])
    c.setLineWidth(0.55 * PT_PER_MM)
    c.line(cx - rx - 2.0 * PT_PER_MM, cy, cx - rx + 1.0 * PT_PER_MM, cy)
    c.setFillColor(pal["fold"])
    c.circle(cx + rx, cy, 1.0 * PT_PER_MM, stroke=0, fill=1)

    c.setFont("Helvetica", 6.2)
    c.setFillColor(pal["stitch"])
    c.drawCentredString(cx, cy + ry + 2.8 * PT_PER_MM, "12h Dorsal (nail)")
    c.setFillColor(pal["muted"])
    c.drawCentredString(cx, cy - ry - 3.9 * PT_PER_MM, "6h Palmar pulp")
    c.setFillColor(pal["cuff"])
    c.drawRightString(cx - rx - 2.4 * PT_PER_MM, cy - 1.8, "9h Seam")
    c.setFillColor(pal["fold"])
    c.drawString(cx + rx + 1.6 * PT_PER_MM, cy - 1.8, "3h Fold")

    tx = x_mm + 0.56 * w_mm
    c.setFillColor(pal["text"])
    c.setFont("Helvetica-Bold", 7.2)
    c.drawString(tx * PT_PER_MM, (y_mm + h_mm - 4.5) * PT_PER_MM, "Closed tip (side)")
    bx0, by0 = (tx + 1.5) * PT_PER_MM, (y_mm + 16.5) * PT_PER_MM
    p = c.beginPath()
    p.moveTo(bx0, by0 + 7.2 * PT_PER_MM)
    p.lineTo(bx0 + 16.5 * PT_PER_MM, by0 + 6.7 * PT_PER_MM)
    p.curveTo(bx0 + 19.5 * PT_PER_MM, by0 + 6.2 * PT_PER_MM,
              bx0 + 18.5 * PT_PER_MM, by0 + 2.0 * PT_PER_MM,
              bx0 + 11.0 * PT_PER_MM, by0 - 2.0 * PT_PER_MM)
    p.lineTo(bx0, by0 - 2.8 * PT_PER_MM)
    c.setStrokeColor(pal["cut"])
    c.setLineWidth(0.35 * PT_PER_MM)
    c.drawPath(p, stroke=1, fill=0)
    c.setFillColor(pal["cuff"])
    c.circle(bx0 + 18.2 * PT_PER_MM, by0 + 5.3 * PT_PER_MM, 0.9 * PT_PER_MM, stroke=0, fill=1)
    c.setFont("Helvetica", 6.0)
    c.drawString(bx0 + 19.4 * PT_PER_MM, by0 + 4.6 * PT_PER_MM, "D/P-lip")
    c.setFillColor(pal["muted"])
    c.drawString(tx * PT_PER_MM, (y_mm + 7.8) * PT_PER_MM, "1. Fold on 3h; match N1-N3.")
    c.drawString(tx * PT_PER_MM, (y_mm + 3.4) * PT_PER_MM, "2. Ease P-lip to D-lip; trim 1.5 mm.")
    c.restoreState()


def _draw_reg_target(c, pal: dict[str, Any], x_mm: float, y_mm: float, label: str = "", align: str = "left") -> None:
    x, y = x_mm * PT_PER_MM, y_mm * PT_PER_MM
    r = 3.0 * PT_PER_MM
    c.saveState()
    c.setStrokeColor(pal["cuff"])
    c.setLineWidth(0.28 * PT_PER_MM)
    c.line(x - r, y, x + r, y)
    c.line(x, y - r, x, y + r)
    p = c.beginPath()
    p.moveTo(x, y + 0.65 * r)
    p.lineTo(x + 0.65 * r, y)
    p.lineTo(x, y - 0.65 * r)
    p.lineTo(x - 0.65 * r, y)
    p.close()
    c.drawPath(p, stroke=1, fill=0)
    if label:
        c.setFillColor(pal["cuff"])
        c.setFont("Helvetica-Bold", 5.5)
        if align == "right":
            c.drawRightString(x - 3.5 * PT_PER_MM, y - 1.5, label)
        else:
            c.drawString(x + 3.5 * PT_PER_MM, y - 1.5, label)
    c.restoreState()


def write_middle_trial_pdf(trial: dict[str, Any], paper: str, out_path: Path) -> dict[str, Any]:
    """Single-page calibrated A4 or US Letter PDF for the standalone middle-finger trial."""
    rl_canvas, pal = _require_reportlab()
    pw, ph = PAPERS[paper]
    c = rl_canvas.Canvas(str(out_path), pagesize=(pw * PT_PER_MM, ph * PT_PER_MM))
    rel = trial.get("release", RELEASE)
    c.setTitle(f"HAND20 A Seam ({rel}) — 1:1 Middle-finger trial ({paper.upper()})")

    c.setStrokeColor(pal["grid"])
    c.setLineWidth(0.20 * PT_PER_MM)
    c.rect(SAFE_MARGIN_MM * PT_PER_MM, SAFE_MARGIN_MM * PT_PER_MM,
           (pw - 2 * SAFE_MARGIN_MM) * PT_PER_MM, (ph - 2 * SAFE_MARGIN_MM) * PT_PER_MM)

    is_passive = trial.get("kit_type") == "passive_middle_trial"
    top_y = ph - SAFE_MARGIN_MM - 6.0
    c.setFillColor(pal["text"])
    c.setFont("Helvetica-Bold", 11.0)
    hdr = (
        f"HAND20 passive hand ({rel}) — 1:1 middle sleeve ({paper.upper()})"
        if is_passive else
        f"HAND20 A Seam ({trial['profile']}, {rel}) — 1:1 Middle-finger trial ({paper.upper()})"
    )
    c.drawString((SAFE_MARGIN_MM + 3) * PT_PER_MM, top_y * PT_PER_MM, hdr)
    c.setFillColor(pal["cuff"] if is_passive else pal["muted"])
    c.setFont("Helvetica-Bold" if is_passive else "Helvetica", 7.8)
    sub = (
        "UNPOWERED passive hand ONLY, not the printed form or a powered finger. Spread the fingers to pull it on. Untested."
        if is_passive else
        f"For the printed dressing form of the current hand, {100 * (trial['ease_circumferential'] - 1):+.1f}% round. Not part of the full glove. Untested."
    )
    c.drawString((SAFE_MARGIN_MM + 3) * PT_PER_MM, (top_y - 5.2) * PT_PER_MM, sub)

    sb_x = SAFE_MARGIN_MM + 4.0
    sb_y = top_y - 59.0
    _draw_scale_box(c, pal, sb_x, sb_y, 100.0, 50.0)

    p: Piece = trial["pieces"][0]
    x0, y0, x1, y1 = p.bbox()
    px_origin = SAFE_MARGIN_MM + 13.0
    py_origin = SAFE_MARGIN_MM + 20.0
    _draw_piece_pdf(c, pal, p, px_origin - x0, py_origin - y0)

    rx = SAFE_MARGIN_MM + 107.0
    rw = pw - SAFE_MARGIN_MM - 3.0 - rx
    _draw_clocking_and_tip_diagram(c, pal, rx, top_y - 51.0, rw)

    ry = top_y - 57.5
    c.setFillColor(pal["text"])
    c.setFont("Helvetica-Bold", 8.4)
    c.drawString(rx * PT_PER_MM, ry * PT_PER_MM, "Bench steps, caveats & provenances")
    mr = trial["digit"]["motor_roll"]
    tuck = p.meta.get("palmar_eased_tuck_pct", 0.0)
    kink = p.meta.get("max_cap_kink_deg", 0.0)
    cap = trial["digit"]["stations"][CAP_RINGS[1]]
    last = trial["digit"]["y_form_apex_mm"] - cap["y_mcp_mm"]
    bullets = [
        "1. Check 100 x 50 mm box with a steel ruler.",
        "   Reprint at 100% if off by > 0.5 mm.",
        "2. Screen uncoated white nylon/elastane knit",
        "   (e.g. Eurojersey Sensitive Classic/Fit):",
        "   compressed wall <= 0.50 mm (0.40 mm side).",
        "3. Cut solid black line; course = horizontal.",
        "4. Fold on teal 3h ulnar line (12h dorsal",
        "   nail = 25%, 6h seamless pulp = 75%).",
        f"5. Overlap {trial['seam_allowance_mm']:.1f} mm on 9h seam (N1-N3).",
        "   Never overlock (ridge clashes in web).",
        "6. Close G1 smooth cap (D-lip <-> P-lip):",
        f"   D={p.meta['tip_dors_mm']:.1f} / P={p.meta['tip_palm_mm']:.1f} mm (+{tuck:.1f}% palmar",
        f"   eased tuck, max kink {kink:.1f} deg); trim 1.5 mm.",
        f"7. Last {last:.1f} mm of the tip: +-{TOLERANCE_MM} mm",
        f"   cut/bond tolerance = +-{100 * TOLERANCE_MM / cap['knit_circ_mm']:.0f}% of the girth.",
        "8. Bond off-hand only (never on PETG):",
        "   - Bemis 3415 [S14]: 120-130 C, 20-30 s",
        "     on metal/wood mandrel (PETG HDT 69 C).",
        "   - Cold trial: Sil-Poxy [S07] on parchment",
        "     (trial pending ASTM D3330 peel).",
        "9. Donning stretch (stocking-roll from tip):",
        f"   Min {mr['min_shaft_knit_circ_mm']:.1f} mm -> {mr['j1506_barrel_perim_mm']:.1f} mm ({mr['required_roll_stretch_pct']:+.1f}%).",
        "   Untested; deburr PETG & log snagging.",
    ]
    for i, line in enumerate(bullets):
        if line.startswith(("8.", "   - Bemis")):
            c.setFillColor(pal["cuff"])
            c.setFont("Helvetica-Bold" if line.startswith("8.") else "Helvetica", 7.1)
        elif line.startswith(("6.", "7.", "9.")):
            c.setFillColor(pal["text"])
            c.setFont("Helvetica-Bold", 7.1)
        else:
            c.setFillColor(pal["muted"])
            c.setFont("Helvetica", 7.1)
        c.drawString(rx * PT_PER_MM, (ry - 5.0 - i * 4.15) * PT_PER_MM, line)

    c.showPage()
    c.save()
    return {
        "paper": paper,
        "page_size_mm": [pw, ph],
        "pages": 1,
        "scale_box_mm": [sb_x, sb_y, 100.0, 50.0],
        "piece_bbox_mm": [
            round(px_origin, 2), round(py_origin, 2),
            round(px_origin + (x1 - x0), 2), round(py_origin + (y1 - y0), 2),
        ],
    }


def write_tiled_pdf(kit: dict[str, Any], paper: str, out_path: Path, layout: dict[str, Any] | None = None) -> dict[str, Any]:
    """Calibrated multi-page tiled 1:1 vector PDF (A4 or US Letter) with Cover + Diagrams + Tiles."""
    rl_canvas, pal = _require_reportlab()
    if layout is None:
        layout = layout_master(kit)
    pw, ph = PAPERS[paper]
    W, H = layout["width_mm"], layout["height_mm"]
    rel = kit.get("release", RELEASE)

    usable_w = pw - 2.0 * SAFE_MARGIN_MM
    usable_h = ph - 2.0 * SAFE_MARGIN_MM - HEADER_BAND_MM
    step_x = usable_w - OVERLAP_MM
    step_y = usable_h - OVERLAP_MM
    n_cols = max(1, math.ceil((W - OVERLAP_MM) / step_x))
    n_rows = max(1, math.ceil((H - OVERLAP_MM) / step_y))

    c = rl_canvas.Canvas(str(out_path), pagesize=(pw * PT_PER_MM, ph * PT_PER_MM))
    c.setTitle(f"HAND20 A Seam ({rel}) — 1:1 Tiled cutting kit ({paper.upper()})")

    c.setStrokeColor(pal["grid"])
    c.setLineWidth(0.20 * PT_PER_MM)
    c.rect(SAFE_MARGIN_MM * PT_PER_MM, SAFE_MARGIN_MM * PT_PER_MM,
           (pw - 2 * SAFE_MARGIN_MM) * PT_PER_MM, (ph - 2 * SAFE_MARGIN_MM) * PT_PER_MM)

    y = ph - SAFE_MARGIN_MM - 6.5
    c.setFillColor(pal["text"])
    c.setFont("Helvetica-Bold", 11.5)
    c.drawString((SAFE_MARGIN_MM + 3) * PT_PER_MM, y * PT_PER_MM,
                 f"HAND20 A Seam ({kit['profile']}, {rel}, right hand) — 1:1 Tiled kit ({paper.upper()})")
    y -= 5.0
    c.setFillColor(pal["muted"])
    c.setFont("Helvetica", 7.4)
    ea = kit["edge_audit"]
    c.drawString((SAFE_MARGIN_MM + 3) * PT_PER_MM, y * PT_PER_MM,
                 f"Master: {W:.1f} x {H:.1f} mm | Grid: {n_rows}x{n_cols} ({n_rows*n_cols} tiles) | "
                 f"Edge audit: {ea['mated_pairs']} mated pairs, {len(ea['open_edges'])} open/slit edges, {len(ea['unmatched_edges'])} unmatched")

    _draw_scale_box(c, pal, SAFE_MARGIN_MM + 4.0, y - 54.0, 100.0, 50.0)

    map_x = SAFE_MARGIN_MM + 112.0
    map_w = pw - SAFE_MARGIN_MM - 4.0 - map_x
    map_s = min(map_w / W, 44.0 / H)
    map_y = y - 50.0
    c.setStrokeColor(pal["cut"])
    c.setLineWidth(0.30 * PT_PER_MM)
    c.rect(map_x * PT_PER_MM, map_y * PT_PER_MM, W * map_s * PT_PER_MM, H * map_s * PT_PER_MM)
    c.setFont("Helvetica-Bold", 6.2)
    for r in range(n_rows):
        for col in range(n_cols):
            tx0, ty0 = col * step_x, r * step_y
            tw, th = min(usable_w, W - tx0), min(usable_h, H - ty0)
            c.setStrokeColor(pal["stitch"])
            c.setLineWidth(0.22 * PT_PER_MM)
            c.rect((map_x + tx0 * map_s) * PT_PER_MM, (map_y + ty0 * map_s) * PT_PER_MM,
                   tw * map_s * PT_PER_MM, th * map_s * PT_PER_MM)
            c.setFillColor(pal["text"])
            c.drawCentredString((map_x + (tx0 + 0.5 * tw) * map_s) * PT_PER_MM,
                                (map_y + (ty0 + 0.5 * th) * map_s) * PT_PER_MM - 2.0, f"R{r+1}C{col+1}")
    c.setFillColor(pal["muted"])
    c.setFont("Helvetica", 6.0)
    c.drawString(map_x * PT_PER_MM, (map_y + H * map_s + 2.2) * PT_PER_MM, "Tile assembly map (bottom-to-top)")

    ty = y - 61.0
    c.setFillColor(pal["text"])
    c.setFont("Helvetica-Bold", 8.0)
    c.drawString((SAFE_MARGIN_MM + 4) * PT_PER_MM, ty * PT_PER_MM,
                 "1. Seam-line match table (measured on stitch line after removing 3 mm lap)")
    ty -= 4.2
    c.setFont("Helvetica-Bold", 6.0)
    c.drawString((SAFE_MARGIN_MM + 4) * PT_PER_MM, ty * PT_PER_MM, "Mated join")
    c.drawRightString((SAFE_MARGIN_MM + 114) * PT_PER_MM, ty * PT_PER_MM, "Len A")
    c.drawRightString((SAFE_MARGIN_MM + 132) * PT_PER_MM, ty * PT_PER_MM, "Len B")
    c.drawRightString((SAFE_MARGIN_MM + 148) * PT_PER_MM, ty * PT_PER_MM, "Delta")
    c.drawRightString((SAFE_MARGIN_MM + 165) * PT_PER_MM, ty * PT_PER_MM, "Gather")
    c.drawRightString((pw - SAFE_MARGIN_MM - 4) * PT_PER_MM, ty * PT_PER_MM, "Status")
    ty -= 1.0
    c.setStrokeColor(pal["grid"])
    c.line((SAFE_MARGIN_MM + 4) * PT_PER_MM, ty * PT_PER_MM, (pw - SAFE_MARGIN_MM - 4) * PT_PER_MM, ty * PT_PER_MM)
    c.setFont("Helvetica", 5.5)
    for sm in kit["seam_matches"]:
        ty -= 2.80
        c.setFillColor(pal["text"])
        c.drawString((SAFE_MARGIN_MM + 4) * PT_PER_MM, ty * PT_PER_MM, sm["pair"])
        c.drawRightString((SAFE_MARGIN_MM + 114) * PT_PER_MM, ty * PT_PER_MM, f"{sm['len_a_mm']:.2f}")
        c.drawRightString((SAFE_MARGIN_MM + 132) * PT_PER_MM, ty * PT_PER_MM, f"{sm['len_b_mm']:.2f}")
        c.drawRightString((SAFE_MARGIN_MM + 148) * PT_PER_MM, ty * PT_PER_MM, f"{sm['delta_mm']:.2f}")
        c.drawRightString((SAFE_MARGIN_MM + 165) * PT_PER_MM, ty * PT_PER_MM,
                          f"{sm['gather_pct']:.1f}%" if sm.get("allow_ease_gather") else "0.0%")
        c.setFillColor(pal["stitch"] if sm["pass"] else pal["cuff"])
        c.drawRightString((pw - SAFE_MARGIN_MM - 4) * PT_PER_MM, ty * PT_PER_MM, "PASS" if sm["pass"] else "CHECK")

    ty -= 5.2
    wc = kit["wrist_cold_fit"]
    bp = kit["digits"]["middle"]["motor_roll"]["j1506_barrel_perim_mm"]
    c.setFillColor(pal["text"])
    c.setFont("Helvetica-Bold", 7.0)
    c.drawString((SAFE_MARGIN_MM + 4) * PT_PER_MM, ty * PT_PER_MM,
                 f"2. Cold-fit wrist opening & J1506 motor roll-over (barrel {bp:.1f} mm)")
    ty -= 3.8
    c.setFont("Helvetica", 6.2)
    c.setFillColor(pal["muted"])
    c.drawString((SAFE_MARGIN_MM + 4) * PT_PER_MM, ty * PT_PER_MM,
                 f"Wrist cold-fit slit ({wc['ulnar_slit_len_mm']:.0f} mm ulnar opening + {wc['placket_tab_mm']:.0f} mm tab): "
                 f"donning opening {wc['open_slit_donning_perim_mm']:.1f} mm vs palm max {wc['palm_max_outer_circ_mm']:.1f} mm -> "
                 f"{wc['open_slit_stretch_pct']:.1f}% stretch (vs +{wc['closed_hem_stretch_pct']:.1f}% closed hem).")
    ty -= 3.6
    rolls = ", ".join(
        f"{d} {kit['digits'][d]['motor_roll']['required_roll_stretch_pct']:+.1f}%"
        for d in ("index", "middle", "ring", "little", "thumb")
    )
    c.drawString((SAFE_MARGIN_MM + 4) * PT_PER_MM, ty * PT_PER_MM, f"Finger roll-over stretch around J1506 barrel: {rolls}.")

    diag_y = SAFE_MARGIN_MM + 4.0
    _draw_clocking_and_tip_diagram(c, pal, SAFE_MARGIN_MM + 4.0, diag_y, 92.0)

    ax = SAFE_MARGIN_MM + 99.0
    c.setFillColor(pal["text"])
    c.setFont("Helvetica-Bold", 6.8)
    c.drawString(ax * PT_PER_MM, (diag_y + 37.5) * PT_PER_MM, "3. Joining, adhesives & honest limits")
    notes = [
        "Bemis 3415 [glove.md S14]: 120-130 C, 20-30 s,",
        "  2.8-4.2 bar off-hand mandrel only; never on PETG.",
        "Sil-Poxy [S07]: RT cure (24 h) for cuff_tongue &",
        "  cold lap; trial pending ASTM D3330 peel.",
        "3M 9731 [S12]: 0.14 mm nail tape; trial pending",
        "  peel/residue; never span flexing joints.",
        "Order: tack 5 tubes (9h seam + D/P-lip) -> set",
        "  thumb T0-T3 -> tack W1-W3 webs -> close palm",
        "  P1-P3 leaving ulnar slit open below S0.",
        "Limits: untested prototype; -6%/-3% ease nominal;",
        "  no drape sim; 2-passive-hand lacks cuff groove.",
    ]
    c.setFont("Helvetica", 5.7)
    for i, line in enumerate(notes):
        c.setFillColor(pal["cuff"] if "never on PETG" in line else pal["muted"])
        c.drawString(ax * PT_PER_MM, (diag_y + 33.2 - i * 3.15) * PT_PER_MM, line)

    c.showPage()

    tile_records = []
    for r in range(n_rows):
        for col in range(n_cols):
            tx0, ty0 = col * step_x, r * step_y
            tx1, ty1 = tx0 + usable_w, ty0 + usable_h

            c.setStrokeColor(pal["grid"])
            c.setLineWidth(0.20 * PT_PER_MM)
            c.rect(SAFE_MARGIN_MM * PT_PER_MM, SAFE_MARGIN_MM * PT_PER_MM,
                   (pw - 2 * SAFE_MARGIN_MM) * PT_PER_MM, (ph - 2 * SAFE_MARGIN_MM) * PT_PER_MM)

            hy = ph - SAFE_MARGIN_MM - 6.0
            c.setFillColor(pal["text"])
            c.setFont("Helvetica-Bold", 8.0)
            c.drawString((SAFE_MARGIN_MM + 2) * PT_PER_MM, hy * PT_PER_MM,
                         f"HAND20 A Seam 1:1 ({rel}, {paper.upper()}) — Tile R{r+1}C{col+1} of {n_rows}x{n_cols}")
            c.setFillColor(pal["muted"])
            c.setFont("Helvetica", 6.6)
            c.drawRightString((pw - SAFE_MARGIN_MM - 2) * PT_PER_MM, hy * PT_PER_MM,
                              f"Window X=[{tx0:.0f}..{tx1:.0f}] Y=[{ty0:.0f}..{ty1:.0f}] mm | Overlap {OVERLAP_MM:.0f} mm")

            c.saveState()
            clip = c.beginPath()
            clip.rect(SAFE_MARGIN_MM * PT_PER_MM, SAFE_MARGIN_MM * PT_PER_MM,
                      usable_w * PT_PER_MM, usable_h * PT_PER_MM)
            c.clipPath(clip, stroke=0, fill=0)

            shift_x = SAFE_MARGIN_MM - tx0
            shift_y = SAFE_MARGIN_MM - ty0

            c.setStrokeColor(pal["subtle"])
            c.setLineWidth(0.15 * PT_PER_MM)
            for gx in range(int(tx0 // 50) * 50, int(tx1) + 50, 50):
                c.line((gx + shift_x) * PT_PER_MM, SAFE_MARGIN_MM * PT_PER_MM,
                       (gx + shift_x) * PT_PER_MM, (SAFE_MARGIN_MM + usable_h) * PT_PER_MM)
            for gy in range(int(ty0 // 50) * 50, int(ty1) + 50, 50):
                c.line(SAFE_MARGIN_MM * PT_PER_MM, (gy + shift_y) * PT_PER_MM,
                       (SAFE_MARGIN_MM + usable_w) * PT_PER_MM, (gy + shift_y) * PT_PER_MM)

            hit_ids = []
            for pl in layout["placements"]:
                bx0, by0, bx1, by1 = pl["bbox"]
                if bx1 >= tx0 - 5.0 and bx0 <= tx1 + 5.0 and by1 >= ty0 - 5.0 and by0 <= ty1 + 5.0:
                    _draw_piece_pdf(c, pal, pl["piece"], pl["dx"] + shift_x, pl["dy"] + shift_y)
                    hit_ids.append(pl["piece"].piece_id)

            if col > 0:
                _draw_reg_target(c, pal, SAFE_MARGIN_MM + 0.5 * OVERLAP_MM, SAFE_MARGIN_MM + 12.0, f"L-R{r+1}C{col+1}")
                _draw_reg_target(c, pal, SAFE_MARGIN_MM + 0.5 * OVERLAP_MM, SAFE_MARGIN_MM + usable_h - 12.0, f"L-R{r+1}C{col+1}")
            if col < n_cols - 1:
                _draw_reg_target(c, pal, SAFE_MARGIN_MM + usable_w - 0.5 * OVERLAP_MM, SAFE_MARGIN_MM + 12.0, f"R-R{r+1}C{col+1}", align="right")
                _draw_reg_target(c, pal, SAFE_MARGIN_MM + usable_w - 0.5 * OVERLAP_MM, SAFE_MARGIN_MM + usable_h - 12.0, f"R-R{r+1}C{col+1}", align="right")
            if r > 0:
                _draw_reg_target(c, pal, SAFE_MARGIN_MM + 0.5 * usable_w, SAFE_MARGIN_MM + 0.5 * OVERLAP_MM, f"B-R{r+1}C{col+1}")
            if r < n_rows - 1:
                _draw_reg_target(c, pal, SAFE_MARGIN_MM + 0.5 * usable_w, SAFE_MARGIN_MM + usable_h - 0.5 * OVERLAP_MM, f"T-R{r+1}C{col+1}")

            c.restoreState()

            if r == 0 and col == 0:
                rx0 = pw - SAFE_MARGIN_MM - 102.0
                ry0 = SAFE_MARGIN_MM + 2.0
                c.setStrokeColor(pal["cut"])
                c.setLineWidth(0.35 * PT_PER_MM)
                c.line(rx0 * PT_PER_MM, ry0 * PT_PER_MM, (rx0 + 100.0) * PT_PER_MM, ry0 * PT_PER_MM)
                for t in range(0, 101, 10):
                    c.line((rx0 + t) * PT_PER_MM, ry0 * PT_PER_MM, (rx0 + t) * PT_PER_MM, (ry0 + (3.5 if t % 50 == 0 else 2.0)) * PT_PER_MM)
                c.setFillColor(pal["text"])
                c.setFont("Helvetica-Bold", 6.0)
                c.drawCentredString((rx0 + 50.0) * PT_PER_MM, (ry0 + 4.5) * PT_PER_MM, "100.0 mm scale check (Tile R1C1)")

            tile_records.append({
                "tile": f"R{r+1}C{col+1}",
                "window_mm": [round(tx0, 2), round(ty0, 2), round(tx1, 2), round(ty1, 2)],
                "pieces": hit_ids,
            })
            c.showPage()

    c.save()
    return {
        "paper": paper,
        "page_size_mm": [pw, ph],
        "n_rows": n_rows,
        "n_cols": n_cols,
        "pages": 1 + n_rows * n_cols,
        "safe_margin_mm": SAFE_MARGIN_MM,
        "overlap_mm": OVERLAP_MM,
        "tiles": tile_records,
    }


def render_pdf_proofs(pdf_path: Path, out_dir: Path, dpi: int = 140) -> list[Path]:
    """Software-render every page of a PDF to PNG proofs via optional PyMuPDF."""
    try:
        import pymupdf
    except ModuleNotFoundError as exc:
        raise RuntimeError(
            "PNG proof rendering requires optional 'pymupdf' (see requirements-drawings.txt). "
            "Install with `pip install -r requirements-drawings.txt` or omit `--proofs`."
        ) from exc

    out_dir.mkdir(parents=True, exist_ok=True)
    doc = pymupdf.open(str(pdf_path))
    written = []
    mat = pymupdf.Matrix(dpi / 72.0, dpi / 72.0)
    for i, page in enumerate(doc, 1):
        pix = page.get_pixmap(matrix=mat, alpha=False)
        out = out_dir / f"{pdf_path.stem}_p{i:02d}.png"
        pix.save(str(out))
        written.append(out)
    doc.close()
    return written
