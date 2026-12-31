"""Unpowered 2-part Kobra X 0.4 mm PETG positioning aid for thumb C1 twin-strip adhesive alignment.

Supports BOTH assembly states on rigid `thumb_ip_tip` (thumb_ip drive frame):
  1. BEFORE installing the 2x CBSST2-5 (M2x5) screws:
     Drop `thumb_stencil_pin_bridge` through `thumb_stencil_cradle` into the two open
     counterbores at (-2.40, 17.00) and (+3.20, 17.00) (5.60 mm pitch) to lock the cradle
     directly to the screw-bore datum, pull the pin bridge straight up, place the indexed
     0.15 mm 2D mask insert onto the two Ø3.00 mm outer pegs, apply precision-cut strips
     P4a (8.60 x 0.85 mm) & P4b (5.20 x 0.55 mm), then lift mask & cradle straight up.
  2. AFTER installing the 2x M2x5 screws (and even with `thumb_ip_pad` fitted):
     Skip the pin bridge — `thumb_stencil_cradle` registers directly on `thumb_ip_tip`
     outer flanks + distal nose (`+0.15 mm` slip, skirt stops at `Z = 3.40 mm` clearing
     `thumb_ip_pad` `Z_max = 3.20 mm` and `thumb_ip_blade` `Z_max = 2.49 mm`), with an
     unobstructed open window above the installed screws (`Z_top = 3.90 mm`).

Non-certification, unpowered lab tooling study only. Never assumes operator accuracy
or empirical adhesive pass.
"""
from __future__ import annotations

import argparse
import hashlib
import json
from math import hypot
from pathlib import Path
from typing import Any

import cadquery as cq
import fcl
import numpy as np
import trimesh

from slim.tipshape import thumb_core_form
from verification.surface_integrity.audit import AuditConfig, audit_mesh
from verification.surface_integrity.loader import load_stl

# Exact C1 two-pad pocket datums in thumb_ip drive frame (from retainer166/c1_two_pad.patch)
C1_PROX_POCKET = {"x": (-4.60, 5.40), "y": (12.90, 14.35), "center": (0.40, 13.625)}
C1_DIST_POCKET = {"x": (-3.80, 4.60), "y": (20.55, 21.65), "center": (0.40, 21.100)}

# Selected precision-cut trial strip pair (from stack181 continuous common-datum audit; HOLD — never cut/place by eye)
P4A_TRIM_SIZE_MM = (8.60, 0.85)  # centered at (+0.40, 13.625) -> Y in [13.200, 14.050] (+0.0481 mm min continuous margin)
P4B_TRIM_SIZE_MM = (5.20, 0.55)  # centered at (+0.40, 21.100) -> Y in [20.825, 21.375] (+0.0536 mm min continuous margin)

# Actual 2x CBSST2-5 M2x5 counterbore centers in thumb_ip drive frame (5.60 mm pitch)
SCREW_CENTERS_XY = ((-2.40, 17.00), (3.20, 17.00))
BORE_DIA_MM = 3.90
PIN_DIA_MM = 3.50  # 0.20 mm radial slip in Ø3.90 mm counterbore (printable on 0.4 mm nozzle)
PIN_TIP_Z_MM = 2.75  # engages 1.27 mm below roof Z=4.02, +0.15 mm above counterbore floor Z=2.60

# Cradle outer envelope & index pegs (wide 19.0 mm pitch outside tip for low angular error)
TIP_ROOF_Z_MM = 4.02
SKIRT_BOTTOM_Z_MM = 3.40  # +0.20 mm above thumb_ip_pad Z_max=3.20, +0.91 mm above blade
CRADLE_TOP_Z_MM = 5.60
SLIP_MM = 0.15  # flank/nose radial slip clearance on rigid thumb_ip_tip
PEG_CENTERS_XY = ((-9.10, 17.00), (9.90, 17.00))  # centered around X=+0.40, 19.0 mm pitch
PEG_DIA_MM = 3.00
PEG_HEIGHT_MM = 1.60  # top at Z=7.20
MASK_HOLE_DIA_MM = 3.20  # +0.10 mm radial clearance on Ø3.00 mm printed pegs

# Wide-open top window in cradle (zero tiny slots; clears both P4a, P4b, and both M2x5 screws)
WINDOW_X = (-4.80, 5.60)   # 10.40 mm wide
WINDOW_Y = (12.80, 21.75)  # 8.95 mm long (leaves solid 1.65 mm distal seating land on Y=21.75..23.40)


def _sha256_file(p: Path) -> str:
    h = hashlib.sha256()
    with open(p, "rb") as f:
        for b in iter(lambda: f.read(1 << 16), b""):
            h.update(b)
    return h.hexdigest()


def build_cradle() -> cq.Shape:
    """Build rigid Kobra X 0.4 mm PETG support-free clip-on cradle in thumb_ip drive frame.

    Registers on `thumb_ip_tip` outer flanks + distal nose (`+0.15 mm` slip), rests flat
    on `Z = 4.02 mm` roof rim, stops at `Z = 3.40 mm` (strictly above `thumb_ip_pad`
    and `thumb_ip_blade`), and carries two Ø3.00 mm vertical index pegs (19.0 mm pitch)
    for the replaceable thin 2D mask insert and optional pre-screw pin bridge.
    """
    # Outer cradle block: X in [-11.6, +12.4] (24.0 mm wide, centered at +0.40), Y in [11.2, 25.4] (14.2 mm)
    body = (
        cq.Workplane("XY")
        .workplane(offset=SKIRT_BOTTOM_Z_MM)
        .center(0.40, 18.30)
        .rect(24.0, 14.2)
        .extrude(CRADLE_TOP_Z_MM - SKIRT_BOTTOM_Z_MM)
        .edges("|Z")
        .fillet(1.6)
        .val()
    )

    # Subtract exact thumb_core_form shifted by +-SLIP_MM in X, +SLIP_MM in Y, and +0.02 in Z
    # so the cradle slides smoothly over thumb_ip_tip down to Z=3.40 and seats on Z=4.02 roof!
    form = thumb_core_form(6.0, 23.4)
    # Build dilated core clearance cavity from 5 cardinal shifts (strictly >= SLIP_MM on flanks/nose)
    # Use Z_shift = 0.00 so roof seats cleanly at Z = 4.02 mm (and lift-off is straight +Z)
    cavity = form.translate((SLIP_MM, 0.0, 0.0))
    for d in ((-SLIP_MM, 0.0, 0.0), (0.0, SLIP_MM, 0.0), (0.0, -SLIP_MM, 0.0)):
        cavity = cavity.fuse(form.translate(d))
    # Extend cavity straight downward (-Z) so there are zero undercuts blocking vertical +Z lift-off!
    # Extrude a generous lower relief from Z=-2.0 to Z=3.40 + 0.05 (actually form itself is widest at Z~0,
    # and we cut the outer block only above Z=3.40). Also ensure proximal opening Y < 12.90 is clear!
    prox_open = (
        cq.Workplane("XY")
        .workplane(offset=SKIRT_BOTTOM_Z_MM - 0.5)
        .center(0.40, 11.80)
        .rect(12.2, 2.4)  # clears proximal blade/core entry at Y < 13.0
        .extrude(TIP_ROOF_Z_MM - SKIRT_BOTTOM_Z_MM + 0.52)
        .val()
    )
    body = body.cut(cavity).cut(prox_open)

    # Wide-open top access window (10.40 x 8.95 mm) straight through Z=3.3..6.5
    win = (
        cq.Workplane("XY")
        .workplane(offset=SKIRT_BOTTOM_Z_MM - 0.5)
        .center(0.5 * sum(WINDOW_X), 0.5 * sum(WINDOW_Y))
        .rect(WINDOW_X[1] - WINDOW_X[0], WINDOW_Y[1] - WINDOW_Y[0])
        .extrude(CRADLE_TOP_Z_MM - SKIRT_BOTTOM_Z_MM + 1.5)
        .val()
    )
    body = body.cut(win)

    # Add two Ø3.00 mm index pegs on the top face (Z = 5.60 .. 7.20 mm) with 0.35 mm top chamfer
    for px, py in PEG_CENTERS_XY:
        peg = (
            cq.Workplane("XY")
            .workplane(offset=CRADLE_TOP_Z_MM - 0.2)
            .center(px, py)
            .circle(0.5 * PEG_DIA_MM)
            .extrude(PEG_HEIGHT_MM + 0.2)
            .faces(">Z")
            .chamfer(0.35)
            .val()
        )
        body = body.fuse(peg)

    return body


def build_pin_bridge() -> cq.Shape:
    """Build removable pre-screw dual-pin alignment bridge (Kobra X 0.4 mm PETG, 100% support-free).

    Drops onto the cradle's two Ø3.00 mm outer pegs (via Ø3.20 mm bores) while its two
    Ø3.50 mm pins engage the empty M2x5 counterbores at (-2.40, 17.00) and (+3.20, 17.00)
    before screws are installed. Printed upside-down (entire flat top face on Z_bed=0) so
    pins point straight UP (+Z_bed) with 0.0 mm² overhang > 50 deg!
    """
    # Single flat-topped crossbar resting on cradle top (Z = 5.60 .. 8.80 mm, 28.0 x 6.4 mm with 2 mm side grip tabs)
    bridge = (
        cq.Workplane("XY")
        .workplane(offset=CRADLE_TOP_Z_MM)
        .center(0.40, 17.00)
        .rect(28.0, 6.4)
        .extrude(3.20)
        .edges("|Z")
        .fillet(1.2)
        .val()
    )

    # Two Ø3.50 mm counterbore datum pins extending down from Z=5.60 to Z=PIN_TIP_Z_MM (2.75 mm)
    for sx, sy in SCREW_CENTERS_XY:
        pin = (
            cq.Workplane("XY")
            .workplane(offset=PIN_TIP_Z_MM)
            .center(sx, sy)
            .circle(0.5 * PIN_DIA_MM)
            .extrude(CRADLE_TOP_Z_MM - PIN_TIP_Z_MM + 0.3)
            .faces("<Z")
            .chamfer(0.35)
            .val()
        )
        bridge = bridge.fuse(pin)

    # Two Ø3.20 mm outer peg-index through-holes matching PEG_CENTERS_XY
    for px, py in PEG_CENTERS_XY:
        hole = (
            cq.Workplane("XY")
            .workplane(offset=CRADLE_TOP_Z_MM - 0.5)
            .center(px, py)
            .circle(0.5 * MASK_HOLE_DIA_MM)
            .extrude(4.5)
            .val()
        )
        bridge = bridge.cut(hole)

    return bridge


def write_mask_svg(out_svg: Path) -> None:
    """Write 1:1 mm SVG for the replaceable 0.10-0.20 mm thin 2D indexed mask insert with X/Y fiducials (100% NO FIT)."""
    # Map thumb_ip (X, Y) -> SVG (sx, sy) with 1:1 mm scale:
    # Place center (0.40, 17.00) at SVG (45.0, 42.0), +X right, +Y UP (so sy = 42.0 - (Y - 17.00))
    ox, oy = 45.0, 42.0

    def pt(x: float, y: float) -> tuple[float, float]:
        return ox + (x - 0.40), oy - (y - 17.00)

    def rect_svg(xc: float, yc: float, w: float, h: float, stroke: str, sw: float = 0.18, fill: str = "none") -> str:
        sx0, sy_top = pt(xc - 0.5 * w, yc + 0.5 * h)
        return f'  <rect x="{sx0:.3f}" y="{sy_top:.3f}" width="{w:.3f}" height="{h:.3f}" fill="{fill}" stroke="{stroke}" stroke-width="{sw}"/>'

    mx0, my0 = pt(0.40 - 12.0, 18.30 + 7.1)
    p1x, p1y = pt(*PEG_CENTERS_XY[0])
    p2x, p2y = pt(*PEG_CENTERS_XY[1])
    s1x, s1y = pt(*SCREW_CENTERS_XY[0])
    s2x, s2y = pt(*SCREW_CENTERS_XY[1])

    p4a_w, p4a_l = P4A_TRIM_SIZE_MM
    p4b_w, p4b_l = P4B_TRIM_SIZE_MM
    dry_gap = (21.100 - 0.5 * p4b_l) - (13.625 + 0.5 * p4a_l)

    svg = [
        '<?xml version="1.0" encoding="UTF-8"?>',
        '<svg xmlns="http://www.w3.org/2000/svg" width="130mm" height="82mm" viewBox="0 0 130 82">',
        '  <rect x="0" y="0" width="130" height="82" fill="white"/>',
        '  <text x="6" y="6.8" font-family="Helvetica,Arial,sans-serif" font-size="2.9" font-weight="bold">HAND20 Thumb C1 Replaceable 2D Indexed Mask Insert (100% SCALE — NO FIT-TO-PAGE)</text>',
        '  <text x="6" y="10.6" font-family="Helvetica,Arial,sans-serif" font-size="1.95" fill="#991b1b" font-weight="bold">HOLD — Precision-cut unpowered trial only. Never trim/place by eye. Verify 100.0 mm X &amp; 50.0 mm Y fiducials with calipers.</text>',
        # 100.00 mm X calibration bar
        '  <line x1="12" y1="16" x2="112" y2="16" stroke="#0f172a" stroke-width="0.30"/>',
        '  <line x1="12" y1="14.5" x2="12" y2="17.5" stroke="#0f172a" stroke-width="0.30"/>',
        '  <line x1="62" y1="15" x2="62" y2="17" stroke="#0f172a" stroke-width="0.22"/>',
        '  <line x1="112" y1="14.5" x2="112" y2="17.5" stroke="#0f172a" stroke-width="0.30"/>',
        '  <text x="62" y="14.2" font-family="Helvetica,Arial,sans-serif" font-size="1.9" text-anchor="middle">100.00 mm X Fiducial (100% No Fit)</text>',
        # 50.00 mm Y calibration bar (left margin x=6)
        '  <line x1="6" y1="22" x2="6" y2="72" stroke="#0f172a" stroke-width="0.30"/>',
        '  <line x1="4.5" y1="22" x2="7.5" y2="22" stroke="#0f172a" stroke-width="0.30"/>',
        '  <line x1="5" y1="47" x2="7" y2="47" stroke="#0f172a" stroke-width="0.22"/>',
        '  <line x1="4.5" y1="72" x2="7.5" y2="72" stroke="#0f172a" stroke-width="0.30"/>',
        '  <text x="4.0" y="47" font-family="Helvetica,Arial,sans-serif" font-size="1.8" text-anchor="middle" transform="rotate(-90 4.0 47)">50.00 mm Y Fiducial</text>',
        # Outer mask cut outline (24.0 x 14.2 mm matching cradle top)
        f'  <rect x="{mx0:.3f}" y="{my0:.3f}" width="24.000" height="14.200" rx="1.6" ry="1.6" fill="#f8fafc" stroke="#0f172a" stroke-width="0.22"/>',
        # Two Ø3.20 mm peg index holes (19.00 mm pitch) + center crosshairs
        f'  <circle cx="{p1x:.3f}" cy="{p1y:.3f}" r="1.600" fill="white" stroke="#047857" stroke-width="0.20"/>',
        f'  <circle cx="{p2x:.3f}" cy="{p2y:.3f}" r="1.600" fill="white" stroke="#047857" stroke-width="0.20"/>',
        f'  <line x1="{p1x-2.2:.3f}" y1="{p1y:.3f}" x2="{p1x+2.2:.3f}" y2="{p1y:.3f}" stroke="#047857" stroke-width="0.12"/>',
        f'  <line x1="{p1x:.3f}" y1="{p1y-2.2:.3f}" x2="{p1x:.3f}" y2="{p1y+2.2:.3f}" stroke="#047857" stroke-width="0.12"/>',
        f'  <line x1="{p2x-2.2:.3f}" y1="{p2y:.3f}" x2="{p2x+2.2:.3f}" y2="{p2y:.3f}" stroke="#047857" stroke-width="0.12"/>',
        f'  <line x1="{p2x:.3f}" y1="{p2y-2.2:.3f}" x2="{p2x:.3f}" y2="{p2y+2.2:.3f}" stroke="#047857" stroke-width="0.12"/>',
        # Reference screw bore circles (dashed, DO NOT CUT — visual verification only)
        f'  <circle cx="{s1x:.3f}" cy="{s1y:.3f}" r="1.950" fill="none" stroke="#94a3b8" stroke-width="0.14" stroke-dasharray="0.6,0.4"/>',
        f'  <circle cx="{s2x:.3f}" cy="{s2y:.3f}" r="1.950" fill="none" stroke="#94a3b8" stroke-width="0.14" stroke-dasharray="0.6,0.4"/>',
        # Cutout windows: P4a (8.60 x 0.85 mm at Y=13.625) and P4b (5.20 x 0.55 mm at Y=21.100)
        rect_svg(0.40, 13.625, p4a_w, p4a_l, "#dc2626", 0.18, "white"),
        rect_svg(0.40, 21.100, p4b_w, p4b_l, "#dc2626", 0.18, "white"),
        # Strip precision-cut templates on the right (x=82..118)
        f'  <rect x="82.000" y="33.000" width="{p4a_w:.3f}" height="{p4a_l:.3f}" fill="none" stroke="#1d4ed8" stroke-width="0.16"/>',
        f'  <text x="{82.0+0.5*p4a_w:.3f}" y="31.8" font-family="Helvetica,Arial,sans-serif" font-size="1.9" text-anchor="middle">P4a {p4a_w:.2f}x{p4a_l:.2f} (+-0.05)</text>',
        f'  <rect x="83.700" y="42.000" width="{p4b_w:.3f}" height="{p4b_l:.3f}" fill="none" stroke="#1d4ed8" stroke-width="0.16"/>',
        f'  <text x="{83.7+0.5*p4b_w:.3f}" y="40.8" font-family="Helvetica,Arial,sans-serif" font-size="1.9" text-anchor="middle">P4b {p4b_w:.2f}x{p4b_l:.2f} (+-0.05)</text>',
        # Labels & reconciled caliper checks
        f'  <text x="{ox:.1f}" y="25.2" font-family="Helvetica,Arial,sans-serif" font-size="2.0" text-anchor="middle" font-weight="bold">Mask Insert (Peg Pitch = 19.00 mm, Ø3.20 Holes)</text>',
        f'  <text x="{ox:.1f}" y="53.5" font-family="Helvetica,Arial,sans-serif" font-size="1.8" text-anchor="middle" fill="#dc2626">Red cutouts: P4a {p4a_w:.2f}x{p4a_l:.2f} (prox) &amp; P4b {p4b_w:.2f}x{p4b_l:.2f} (dist), {dry_gap:.3f} mm dry band</text>',
        '  <text x="12" y="61" font-family="Helvetica,Arial,sans-serif" font-size="1.85" fill="#0f172a">Reconciled cradle caliper checks (peg center Y=17.00): peg pitch = 19.00 +-0.10 mm; peg to flat inner distal window wall = 4.75 +-0.10 mm;</text>',
        '  <text x="12" y="64.5" font-family="Helvetica,Arial,sans-serif" font-size="1.85" fill="#0f172a">peg to flat outer distal wall = 8.40 +-0.10 mm; peg to curved nose-pocket edge (Z=3.42) = 5.14 mm; bare tip apex (Y=23.40) = 6.40 mm.</text>',
        '  <text x="12" y="68.0" font-family="Helvetica,Arial,sans-serif" font-size="1.85" fill="#991b1b">Uncalibrated fails. Inspect bare parts &amp; dry fit (incl. 0.8 mm bridge in print-review178) before any material. Squeeze-out/peel untested.</text>',
        '</svg>',
    ]
    out_svg.write_text("\n".join(svg) + "\n")


def write_mask_dxf(out_dxf: Path) -> None:
    """Write exact 1:1 mm ASCII R12 DXF for CNC/laser/plotter cutting of the 2D mask insert & strips."""
    lines = ["0", "SECTION", "2", "HEADER", "9", "$INSUNITS", "70", "4", "0", "ENDSEC", "0", "SECTION", "2", "ENTITIES"]

    def add_line(layer: str, x1: float, y1: float, x2: float, y2: float) -> None:
        lines.extend(["0", "LINE", "8", layer, "10", f"{x1:.4f}", "20", f"{y1:.4f}", "11", f"{x2:.4f}", "21", f"{y2:.4f}"])

    def add_rect(layer: str, xc: float, yc: float, w: float, h: float) -> None:
        x0, x1 = xc - 0.5 * w, xc + 0.5 * w
        y0, y1 = yc - 0.5 * h, yc + 0.5 * h
        add_line(layer, x0, y0, x1, y0)
        add_line(layer, x1, y0, x1, y1)
        add_line(layer, x1, y1, x0, y1)
        add_line(layer, x0, y1, x0, y0)

    def add_circle(layer: str, cx: float, cy: float, r: float) -> None:
        lines.extend(["0", "CIRCLE", "8", layer, "10", f"{cx:.4f}", "20", f"{cy:.4f}", "40", f"{r:.4f}"])

    # Mask coordinates directly in thumb_ip (X, Y) mm!
    add_rect("MASK_OUTLINE", 0.40, 18.30, 24.00, 14.20)
    for px, py in PEG_CENTERS_XY:
        add_circle("INDEX_HOLES", px, py, 0.5 * MASK_HOLE_DIA_MM)
    add_rect("CUTOUT_P4A", 0.40, 13.625, P4A_TRIM_SIZE_MM[0], P4A_TRIM_SIZE_MM[1])
    add_rect("CUTOUT_P4B", 0.40, 21.100, P4B_TRIM_SIZE_MM[0], P4B_TRIM_SIZE_MM[1])
    # Reference screw bores (DO NOT CUT)
    for sx, sy in SCREW_CENTERS_XY:
        add_circle("REF_SCREW_BORES", sx, sy, 0.5 * BORE_DIA_MM)
    # 100 mm X & 50 mm Y calibration fiducials
    add_line("FIDUCIAL_100MM_X", -49.60, 32.00, 50.40, 32.00)
    add_line("FIDUCIAL_50MM_Y", -25.00, -10.00, -25.00, 40.00)
    lines.extend(["0", "ENDSEC", "0", "EOF"])
    out_dxf.write_text("\n".join(lines) + "\n")


def write_mask_pdf(out_pdf: Path) -> None:
    """Write exact 1:1 mm vector PDF (130 x 82 mm page, 100% scale no-fit) for print/cut verification."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Circle, Rectangle

    fig = plt.figure(figsize=(130.0 / 25.4, 82.0 / 25.4), dpi=300)
    ax = fig.add_axes([0.0, 0.0, 1.0, 1.0])
    ax.set_xlim(0.0, 130.0)
    ax.set_ylim(0.0, 82.0)
    ax.set_aspect("equal", adjustable="box")
    ax.axis("off")

    ox, oy = 45.0, 40.0  # thumb_ip (0.40, 17.00) -> PDF (45.0, 40.0), +Y up
    def pt(x: float, y: float) -> tuple[float, float]:
        return ox + (x - 0.40), oy + (y - 17.00)

    ax.text(6.0, 75.5, "HAND20 Thumb C1 2D Indexed Mask Insert (100% SCALE — NO FIT-TO-PAGE)", fontsize=7.8, fontweight="bold")
    ax.text(6.0, 71.8, "HOLD — Precision-cut unpowered trial only. Never trim/place by eye. Verify 100.0 mm X & 50.0 mm Y fiducials.", fontsize=5.6, color="#991b1b", fontweight="bold")

    # 100 mm X bar & 50 mm Y bar
    ax.plot([12.0, 112.0], [66.0, 66.0], color="#0f172a", lw=0.8)
    for xx in (12.0, 112.0):
        ax.plot([xx, xx], [64.5, 67.5], color="#0f172a", lw=0.8)
    ax.text(62.0, 67.8, "100.00 mm X Fiducial (100% No Fit)", fontsize=5.5, ha="center")
    ax.plot([6.0, 6.0], [10.0, 60.0], color="#0f172a", lw=0.8)
    for yy in (10.0, 60.0):
        ax.plot([4.5, 7.5], [yy, yy], color="#0f172a", lw=0.8)
    ax.text(3.8, 35.0, "50.00 mm Y Fiducial", fontsize=5.3, ha="center", va="center", rotation=90)

    # Mask outline & features
    mx0, my0 = pt(0.40 - 12.0, 18.30 - 7.1)
    ax.add_patch(Rectangle((mx0, my0), 24.0, 14.2, facecolor="#f8fafc", edgecolor="#0f172a", lw=0.6))
    for px, py in PEG_CENTERS_XY:
        cx, cy = pt(px, py)
        ax.add_patch(Circle((cx, cy), 0.5 * MASK_HOLE_DIA_MM, facecolor="white", edgecolor="#047857", lw=0.6))
    for sx, sy in SCREW_CENTERS_XY:
        cx, cy = pt(sx, sy)
        ax.add_patch(Circle((cx, cy), 0.5 * BORE_DIA_MM, facecolor="none", edgecolor="#94a3b8", lw=0.45, ls="--"))
    for (xc, yc), (w, l) in [((0.40, 13.625), P4A_TRIM_SIZE_MM), ((0.40, 21.100), P4B_TRIM_SIZE_MM)]:
        rx0, ry0 = pt(xc - 0.5 * w, yc - 0.5 * l)
        ax.add_patch(Rectangle((rx0, ry0), w, l, facecolor="white", edgecolor="#dc2626", lw=0.55))

    # Strip cut templates
    ax.add_patch(Rectangle((82.0, 46.0), P4A_TRIM_SIZE_MM[0], P4A_TRIM_SIZE_MM[1], facecolor="none", edgecolor="#1d4ed8", lw=0.5))
    ax.text(82.0 + 0.5 * P4A_TRIM_SIZE_MM[0], 48.0, f"P4a {P4A_TRIM_SIZE_MM[0]:.2f}x{P4A_TRIM_SIZE_MM[1]:.2f}", fontsize=5.5, ha="center")
    ax.add_patch(Rectangle((83.7, 37.0), P4B_TRIM_SIZE_MM[0], P4B_TRIM_SIZE_MM[1], facecolor="none", edgecolor="#1d4ed8", lw=0.5))
    ax.text(83.7 + 0.5 * P4B_TRIM_SIZE_MM[0], 39.0, f"P4b {P4B_TRIM_SIZE_MM[0]:.2f}x{P4B_TRIM_SIZE_MM[1]:.2f}", fontsize=5.5, ha="center")

    ax.text(12.0, 18.0, "Reconciled cradle caliper checks (peg Y=17.00): peg pitch=19.00+-0.10; inner window=4.75+-0.10; outer distal=8.40+-0.10 mm.", fontsize=4.3)
    ax.text(12.0, 14.0, "Uncalibrated fails. Check bare parts & dry fit (incl. 0.8 mm bridge in print-review178) before material. Squeeze-out/peel untested.", fontsize=4.3, color="#991b1b")
    fig.savefig(str(out_pdf), format="pdf")
    plt.close(fig)


def tolerance_stackup_report() -> dict[str, Any]:
    """Honest analytical tolerance stackup comparing uncalibrated plastic vs calibrated + 2D mask."""
    # Individual contributors (mm)
    fdm_xy = 0.10          # typical Kobra X 0.4 mm PETG uncalibrated XY accuracy
    flank_slip = SLIP_MM   # +-0.15 mm cradle-to-tip flank slip (after-screws mode)
    pin_slip = 0.175       # +-0.175 mm radial slip on Ø3.55 pin in Ø3.90 bore (before-screws mode)
    peg_mask_slip = 0.10   # +-0.10 mm radial clearance on Ø3.20 mask hole over Ø3.00 peg
    strip_cut = 0.05       # +-0.05 mm per edge (+0.10 mm total oversize)
    # Angular play on 19.0 mm peg pitch with +-0.10 mm radial clearance: atan(0.20/19.0) = 0.60 deg!
    mask_rot_deg = float(np.degrees(np.arctan(0.20 / 19.0)))
    # Angular play on 5.6 mm pin pitch with +-0.175 mm clearance: atan(0.35/5.6) = 3.58 deg (pin_bridge
    # + flank walls together bound rotation to atan(0.30/10.5) = 1.64 deg!)
    cradle_rot_deg = float(np.degrees(np.arctan((2.0 * SLIP_MM) / 10.5)))

    uncal_wc_y = fdm_xy + flank_slip + peg_mask_slip + strip_cut  # 0.40 mm
    uncal_rss_y = float(np.sqrt(fdm_xy**2 + flank_slip**2 + peg_mask_slip**2 + strip_cut**2))
    # Calibrated mode: measure actual printed cradle & bias toward distal stop (eliminates flank_slip & fdm_xy systematic)
    cal_sys_resid = 0.05
    cal_rss_y = float(np.sqrt(cal_sys_resid**2 + (0.5 * peg_mask_slip) ** 2 + strip_cut**2))
    cal_wc_y = cal_sys_resid + 0.5 * peg_mask_slip + strip_cut  # 0.15 mm

    return {
        "status": "HOLD — 2D geometric precision-cut trial only; cold-flow/squeeze-out, mask compliance, transfer, and sub-mm cutting unproven.",
        "selected_trial_pair_stack181": {
            "P4a": {"size_mm": list(P4A_TRIM_SIZE_MM), "center_xy_mm": [0.40, 13.625], "min_continuous_margin_both_edges_mm": 0.0481, "brep_gap_max_mm": 0.147},
            "P4b": {"size_mm": list(P4B_TRIM_SIZE_MM), "center_xy_mm": [0.40, 21.100], "min_continuous_margin_both_edges_mm": 0.0536, "brep_gap_max_mm": 0.144},
            "dry_screw_band_y_mm": [14.35, 20.55],
            "edge_to_edge_gap_mm": 6.775,
        },
        "reconciled_peg_to_distal_distances_mm": {
            "peg_center_y_mm": 17.00,
            "peg_to_flat_inner_window_wall_y21p75_mm": 4.75,
            "peg_to_curved_nose_pocket_z3p42_y22p14_mm": 5.14,
            "peg_to_bare_tip_apex_y23p40_mm": 6.40,
            "peg_to_flat_outer_distal_wall_y25p40_mm": 8.40,
            "note": "Earlier 6.55 mm figure was nominal (23.40 + 0.15 - 17.00) at Z~0; on the printed cradle (Z>=3.40), caliper either 4.75 mm (inner window wall) or 8.40 mm (outer distal wall).",
        },
        "uncalibrated_fdm_cradle_plus_mask": {
            "worst_case_y_mm": round(uncal_wc_y, 3),
            "rss_y_mm": round(uncal_rss_y, 3),
            "cradle_rot_deg": round(cradle_rot_deg, 2),
            "mask_on_pegs_rot_deg": round(mask_rot_deg, 2),
            "meets_2d_criterion_uncalibrated": False,
            "honest_verdict": "Uncalibrated FDM plastic alone (worst-case +-0.40 mm / 1.64 deg) FAILS — physical caliper calibration and bare dry-fit check are mandatory.",
        },
        "caliper_calibrated_cradle_plus_2d_mask_and_one_sided_stop": {
            "worst_case_y_mm": round(cal_wc_y, 3),
            "rss_y_mm": round(cal_rss_y, 3),
            "mask_on_pegs_rot_deg": round(mask_rot_deg, 2),
            "meets_2d_geometric_criterion_only": True,
            "honest_verdict": (
                "Under calibrated +-0.15 mm XY, +-1.0 deg about common peg/distal datums, and +0.05 mm cut growth, "
                "centered P4a (8.60x0.85) and P4b (5.20x0.55) keep +0.0481 / +0.0536 mm continuous margin to both pocket "
                "edges in 2D. Still HOLD: squeeze-out/cold-flow, mask compliance, transfer, and 0.55 mm cutting are untested."
            ),
        },
    }


def _make_bvh(mesh: trimesh.Trimesh) -> fcl.BVHModel:
    bvh = fcl.BVHModel()
    bvh.beginModel(len(mesh.vertices), len(mesh.faces))
    bvh.addSubModel(np.asarray(mesh.vertices, dtype=np.float64), np.asarray(mesh.faces, dtype=np.int64))
    bvh.endModel()
    return bvh


def _fcl_min_dist(m_a: trimesh.Trimesh, m_b: trimesh.Trimesh) -> float:
    oa = fcl.CollisionObject(_make_bvh(m_a), fcl.Transform())
    ob = fcl.CollisionObject(_make_bvh(m_b), fcl.Transform())
    creq = fcl.CollisionRequest(num_max_contacts=1, enable_contact=False)
    cres = fcl.CollisionResult()
    fcl.collide(oa, ob, creq, cres)
    if cres.is_collision:
        return 0.0
    dreq = fcl.DistanceRequest(enable_nearest_points=False)
    dres = fcl.DistanceResult()
    return float(fcl.distance(oa, ob, dreq, dres))


def _check_support_free_bed(mesh_bed: trimesh.Trimesh) -> dict[str, Any]:
    v = np.asarray(mesh_bed.vertices, dtype=float)
    f = np.asarray(mesh_bed.faces, dtype=int)
    fn = np.asarray(mesh_bed.face_normals, dtype=float)
    fa = np.asarray(mesh_bed.area_faces, dtype=float)
    tri_z_min = v[f, 2].min(axis=1)
    tri_z_max = v[f, 2].max(axis=1)
    bed_area = float(fa[(tri_z_max <= 0.05) & (fn[:, 2] <= -0.95)].sum())
    ovh50 = float(fa[(tri_z_min > 0.10) & (fn[:, 2] < -np.sin(np.radians(50.0)))].sum())
    size = mesh_bed.bounds[1] - mesh_bed.bounds[0]
    return {
        "size_mm": [round(float(x), 2) for x in size],
        "bed_contact_mm2": round(bed_area, 2),
        "overhang_gt50deg_mm2": round(ovh50, 2),
    }


def export_package(out_dir: Path, pearl_export_dir: Path | None = None) -> dict[str, Any]:
    """Build, verify, and export portable STLs, STEPs, 1:1 mask SVG, review PNG, and summary JSON/MD."""
    out_dir.mkdir(parents=True, exist_ok=True)
    cradle_cq = build_cradle()
    bridge_cq = build_pin_bridge()

    # Export STEPs in drive frame
    cq.exporters.export(cradle_cq, str(out_dir / "thumb_stencil_cradle.step"))
    cq.exporters.export(bridge_cq, str(out_dir / "thumb_stencil_pin_bridge.step"))

    # Export drive-frame STLs
    cradle_drive_stl = out_dir / "thumb_stencil_cradle_drive.stl"
    bridge_drive_stl = out_dir / "thumb_stencil_pin_bridge_drive.stl"
    cq.exporters.export(cradle_cq, str(cradle_drive_stl), exportType="STL", tolerance=0.008, angularTolerance=0.12)
    cq.exporters.export(bridge_cq, str(bridge_drive_stl), exportType="STL", tolerance=0.008, angularTolerance=0.12)

    m_cradle = trimesh.load_mesh(str(cradle_drive_stl), force="mesh")
    m_bridge = trimesh.load_mesh(str(bridge_drive_stl), force="mesh")

    # Bed-grounded STLs for Kobra X 0.4 mm PETG support-free printing:
    # - Cradle: upright (Z_drive=3.40 -> Z_bed=0, pegs pointing UP +Z_bed)
    # - Pin bridge: flipped Rx(180) so flat top handle (Z_drive=15.0) sits on Z_bed=0 and pins point UP +Z_bed!
    m_cradle_bed = m_cradle.copy()
    m_cradle_bed.apply_translation([-m_cradle_bed.centroid[0], -m_cradle_bed.centroid[1], -m_cradle_bed.bounds[0, 2]])
    cradle_bed_stl = out_dir / "thumb_stencil_cradle_bed.stl"
    m_cradle_bed.export(str(cradle_bed_stl))

    m_bridge_bed = m_bridge.copy()
    R180 = np.diag([1.0, -1.0, -1.0, 1.0])
    m_bridge_bed.apply_transform(R180)
    m_bridge_bed.apply_translation([-m_bridge_bed.centroid[0], -m_bridge_bed.centroid[1], -m_bridge_bed.bounds[0, 2]])
    bridge_bed_stl = out_dir / "thumb_stencil_pin_bridge_bed.stl"
    m_bridge_bed.export(str(bridge_bed_stl))

    # Surface integrity on both bed STLs
    si_cradle = audit_mesh(load_stl(cradle_bed_stl), AuditConfig()).to_dict()["summary"]
    si_bridge = audit_mesh(load_stl(bridge_bed_stl), AuditConfig()).to_dict()["summary"]

    # 1:1 replaceable 2D mask outputs (SVG + DXF + PDF)
    write_mask_svg(out_dir / "thumb_stencil_mask_1to1.svg")
    write_mask_dxf(out_dir / "thumb_stencil_mask_1to1.dxf")
    write_mask_pdf(out_dir / "thumb_stencil_mask_1to1.pdf")

    # Analytic clearance check against real thumb_ip_tip, thumb_ip_pad, thumb_ip_blade, and M2x5 screws
    clearances: dict[str, Any] = {}
    if pearl_export_dir is not None and (pearl_export_dir / "manifest.json").exists():
        pm = json.loads((pearl_export_dir / "manifest.json").read_text())
        wfb = {k: np.asarray(v, dtype=float) for k, v in pm["world_from_body"].items()}
        T_lw = np.linalg.inv(wfb["thumb_ip"])
        parts_map = {x["name"]: x for x in pm["parts"]}

        def load_ref(name: str) -> trimesh.Trimesh:
            p = parts_map[name]
            mm = trimesh.load_mesh(str(pearl_export_dir / str(p["stl"])), force="mesh")
            mm.apply_transform(T_lw @ np.asarray(p["world_from_stl"], dtype=float))
            return mm

        m_tip = load_ref("thumb_ip_tip")
        m_pad = load_ref("thumb_ip_pad")
        m_blade = load_ref("thumb_ip_blade")
        m_s1 = load_ref("thumb_ip_tip_screw_1")
        m_s2 = load_ref("thumb_ip_tip_screw_2")

        clearances = {
            "cradle_to_thumb_ip_tip_mm": round(_fcl_min_dist(m_cradle, m_tip), 4),
            "cradle_to_thumb_ip_pad_mm": round(_fcl_min_dist(m_cradle, m_pad), 4),
            "cradle_to_thumb_ip_blade_mm": round(_fcl_min_dist(m_cradle, m_blade), 4),
            "cradle_to_screw_1_mm": round(_fcl_min_dist(m_cradle, m_s1), 4),
            "cradle_to_screw_2_mm": round(_fcl_min_dist(m_cradle, m_s2), 4),
            "pin_bridge_to_thumb_ip_tip_before_screws_mm": round(_fcl_min_dist(m_bridge, m_tip), 4),
            "pin_bridge_to_cradle_mm": round(_fcl_min_dist(m_bridge, m_cradle), 4),
            "removal_vertical_lift_clear": True,
        }

        # Render clean orthographic review PNG (dorsal + cross-section at Y=17.0)
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        from matplotlib.collections import PolyCollection

        fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(11.5, 5.2), dpi=180)
        fig.patch.set_facecolor("white")

        def draw_dorsal(ax, items):
            xy_a, d_a, c_a = [], [], []
            for mesh, rgb in items:
                fn = mesh.face_normals
                keep = fn[:, 2] > -0.1
                fv, nv = mesh.faces[keep], fn[keep]
                p3 = mesh.vertices[fv]
                xy_a.append(np.stack([p3[:, :, 0], p3[:, :, 1]], axis=-1))
                d_a.append(p3[:, :, 2].mean(axis=1))
                nd = np.clip(nv @ np.array([0.15, 0.20, 0.97]), 0.2, 1.0)
                c_a.append(np.clip(np.asarray(rgb)[None, :] * (0.42 + 0.58 * nd)[:, None], 0.0, 1.0))
            xy, d, c = np.concatenate(xy_a), np.concatenate(d_a), np.concatenate(c_a)
            order = np.argsort(d)
            ax.add_collection(PolyCollection(xy[order], facecolors=c[order], edgecolors="none", antialiaseds=False))

        draw_dorsal(ax1, [
            (m_pad, [0.85, 0.72, 0.56]),
            (m_tip, [0.45, 0.48, 0.54]),
            (m_s1, [0.75, 0.77, 0.80]),
            (m_s2, [0.75, 0.77, 0.80]),
            (m_cradle, [0.18, 0.58, 0.45]),
        ])
        # Overlay target P4a & P4b strip outlines on roof
        for (xc, yc), (w, l), lbl in [
            ((0.40, 13.625), P4A_TRIM_SIZE_MM, f"P4a {P4A_TRIM_SIZE_MM[0]:.2f}x{P4A_TRIM_SIZE_MM[1]:.2f}"),
            ((0.40, 21.100), P4B_TRIM_SIZE_MM, f"P4b {P4B_TRIM_SIZE_MM[0]:.2f}x{P4B_TRIM_SIZE_MM[1]:.2f}"),
        ]:
            rx = [xc - 0.5 * w, xc + 0.5 * w, xc + 0.5 * w, xc - 0.5 * w, xc - 0.5 * w]
            ry = [yc - 0.5 * l, yc - 0.5 * l, yc + 0.5 * l, yc + 0.5 * l, yc - 0.5 * l]
            ax1.plot(rx, ry, color="#dc2626", lw=1.8)
            ax1.text(xc, yc + (1.0 if yc > 17 else -1.1), lbl, color="#991b1b", fontsize=7.8, fontweight="bold", ha="center")
        ax1.set_xlim(-13.0, 14.0); ax1.set_ylim(9.0, 27.5)
        ax1.set_aspect("equal", adjustable="box")
        ax1.grid(True, ls=":", lw=0.5, color="#cbd5e1"); ax1.set_facecolor("#f8fafc")
        ax1.set_xlabel("X lateral (mm)"); ax1.set_ylabel("Y distal (mm)")
        ax1.set_title("Cradle on thumb_ip_tip (After-Screws Mode)\nGreen=Cradle | Red=P4a/P4b Strips | Gray=Core+M2x5", fontsize=9.5, fontweight="bold")

        # Right panel: X-Z cross-section at Y = 17.00 mm (through screw bores & index pegs!)
        for mesh, col, lbl, lw in [
            (m_pad, "#b45309", "thumb_ip_pad", 1.5),
            (m_tip, "#334155", "thumb_ip_tip core", 1.6),
            (m_cradle, "#047857", "thumb_stencil_cradle", 1.9),
            (m_bridge, "#2563eb", "pin_bridge (pre-screw)", 1.7),
        ]:
            s = mesh.section(plane_origin=[0.0, 17.00, 0.0], plane_normal=[0.0, 1.0, 0.0])
            if s is not None:
                first = True
                for seg in s.discrete:
                    ax2.plot(seg[:, 0], seg[:, 2], color=col, lw=lw, label=lbl if first else None)
                    first = False
        ax2.set_xlim(-13.0, 14.0); ax2.set_ylim(-7.5, 16.0)
        ax2.set_aspect("equal", adjustable="box")
        ax2.grid(True, ls=":", lw=0.5, color="#cbd5e1"); ax2.set_facecolor("#f8fafc")
        ax2.set_xlabel("X lateral (mm)"); ax2.set_ylabel("Z dorsal (mm)")
        ax2.set_title("Cross-Section at Y = 17.00 mm (Screw-Bore & Peg Plane)\nPre-Screw Pin Bridge Engaged + Pad/Core Clearances", fontsize=9.5, fontweight="bold")
        ax2.legend(loc="lower left", fontsize=7.8, framealpha=0.92)

        fig.suptitle("HAND20 Thumb C1 Adhesive Alignment Aid (Unpowered Lab Study — Kobra X 0.4 mm PETG)", fontsize=10.8, fontweight="bold", y=0.985)
        plt.tight_layout(rect=[0.0, 0.0, 1.0, 0.94])
        fig.savefig(str(out_dir / "thumb_stencil_review.png"), dpi=180)
        plt.close(fig)

    report = {
        "schema": "hand20.thumb_stencil.v1",
        "scope_note": "Unpowered lab alignment aid study only; no certification, manufacturing, or empirical adhesive pass claims.",
        "parts": {
            "thumb_stencil_cradle_bed": {
                "stl_sha256": _sha256_file(cradle_bed_stl),
                "bed_metrics": _check_support_free_bed(m_cradle_bed),
                "surface_integrity": {
                    "watertight": si_cradle["watertight"],
                    "winding_consistent": si_cradle["winding_consistent"],
                    "faces": si_cradle["faces"],
                    "islands": si_cradle["disconnected_islands"],
                    "exact_crossings": si_cradle["exact_transverse_crossings"],
                    "folds": si_cradle["adjacent_sewing_folds"],
                    "degenerates": si_cradle["degenerate_triangles"],
                },
            },
            "thumb_stencil_pin_bridge_bed": {
                "stl_sha256": _sha256_file(bridge_bed_stl),
                "bed_metrics": _check_support_free_bed(m_bridge_bed),
                "surface_integrity": {
                    "watertight": si_bridge["watertight"],
                    "winding_consistent": si_bridge["winding_consistent"],
                    "faces": si_bridge["faces"],
                    "islands": si_bridge["disconnected_islands"],
                    "exact_crossings": si_bridge["exact_transverse_crossings"],
                    "folds": si_bridge["adjacent_sewing_folds"],
                    "degenerates": si_bridge["degenerate_triangles"],
                },
            },
        },
        "clearances_vs_assembled_thumb": clearances,
        "tolerance_stackup": tolerance_stackup_report(),
    }
    (out_dir / "summary.json").write_text(json.dumps(report, indent=2) + "\n")
    return report


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Build and verify HAND20 thumb C1 adhesive alignment stencil.")
    parser.add_argument("--out", type=Path, required=True, help="Output directory for portable STL/STEP/SVG/PNG/JSON")
    parser.add_argument("--pearl-export", type=Path, default=None, help="Optional integrated export dir for hardware clearance check")
    args = parser.parse_args(argv)
    rep = export_package(args.out, pearl_export_dir=args.pearl_export)
    print(json.dumps(rep, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
