"""Generate printable 3-page A4/Letter J1506 unpowered first-article intake PDF and blank CSV.

Usage (from hands/hand20):
    python -m qualification.motor_intake.form --out OUT [--png] [--dpi 150]
"""
from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path

from reportlab.lib.colors import HexColor
from reportlab.pdfgen import canvas

from .data import csv_rows, load_intake_data

PAPERS = {'A4': (210.0, 297.0), 'Letter': (215.9, 279.4)}
LIVE = (188.0, 259.0)  # identical live box centered on both A4 and US Letter
MM = 72.0 / 25.4

# High-contrast print-friendly palette
INK = HexColor('#1B2024')
SOFT = HexColor('#4F5961')
RULE = HexColor('#BFC6CC')
LIGHT = HexColor('#F2F5F7')
WARN_BG = HexColor('#FDF3E7')
WARN_BD = HexColor('#B85D19')
WARN_TX = HexColor('#8C3E08')
TEAL = HexColor('#136A67')
BLUE = HexColor('#1E5AA8')
RED = HexColor('#B42318')
GREEN = HexColor('#1B7F4B')
GOLD = HexColor('#9E6F04')

CSV_FIELDS = [
    'category', 'item_id', 'feature', 'basis', 'nominal', 'unit',
    'published_or_screen_limit', 'reading_1', 'reading_2', 'reading_3',
    'uncertainty_bound', 'instrument_id', 'status', 'notes',
]

BASIS_LABELS = {
    'published_fact': 'Published',
    'cad_model_dim': 'CAD Model',
    'design_screen': 'Slim Screen',
    'physical_observation': 'Observation',
    'supplier_question': 'Supplier',
    'hold_gate': 'Hold Gate',
}


def _box(c: canvas.Canvas, x: float, y_top: float, w: float, h: float,
         *, fill=None, stroke=RULE, lw: float = 0.5) -> None:
    c.saveState()
    if fill is not None:
        c.setFillColor(fill)
    if stroke is not None:
        c.setStrokeColor(stroke)
        c.setLineWidth(lw)
    c.rect(x * MM, (y_top - h) * MM, w * MM, h * MM,
           fill=1 if fill is not None else 0,
           stroke=1 if stroke is not None else 0)
    c.restoreState()


def _text(c: canvas.Canvas, x: float, y: float, s: str, *,
          font: str = 'Helvetica', size: float = 8.5, color=INK, align: str = 'left') -> None:
    c.saveState()
    c.setFont(font, size)
    c.setFillColor(color)
    if align == 'center':
        c.drawCentredString(x * MM, y * MM, s)
    elif align == 'right':
        c.drawRightString(x * MM, y * MM, s)
    else:
        c.drawString(x * MM, y * MM, s)
    c.restoreState()


def _line(c: canvas.Canvas, x1: float, y1: float, x2: float, y2: float, *,
          color=RULE, lw: float = 0.5, dash=None) -> None:
    c.saveState()
    c.setStrokeColor(color)
    c.setLineWidth(lw)
    if dash:
        c.setDash(*dash)
    c.line(x1 * MM, y1 * MM, x2 * MM, y2 * MM)
    c.restoreState()


def _arrow(c: canvas.Canvas, x1: float, y1: float, x2: float, y2: float, *,
           color=SOFT, lw: float = 0.6, head: float = 1.6) -> None:
    """Draw a straight line with a filled triangular arrowhead at (x2, y2)."""
    dx, dy = x2 - x1, y2 - y1
    dist = (dx * dx + dy * dy) ** 0.5
    if dist < 1e-6:
        return
    ux, uy = dx / dist, dy / dist
    px, py = -uy, ux
    c.saveState()
    c.setStrokeColor(color)
    c.setFillColor(color)
    c.setLineWidth(lw)
    c.line(x1 * MM, y1 * MM, x2 * MM, y2 * MM)
    p = c.beginPath()
    p.moveTo(x2 * MM, y2 * MM)
    p.lineTo((x2 - ux * head + px * head * 0.45) * MM, (y2 - uy * head + py * head * 0.45) * MM)
    p.lineTo((x2 - ux * head - px * head * 0.45) * MM, (y2 - uy * head - py * head * 0.45) * MM)
    p.close()
    c.drawPath(p, fill=1, stroke=0)
    c.restoreState()


def _wrap(txt: str, max_ch: int, max_lines: int = 3) -> list[str]:
    words = txt.split()
    lines: list[str] = []
    cur = ''
    for wd in words:
        cand = f'{cur} {wd}'.strip()
        if len(cand) <= max_ch:
            cur = cand
        else:
            if cur:
                lines.append(cur)
            cur = wd
    if cur:
        lines.append(cur)
    return lines[:max_lines]


def _draw_header(c: canvas.Canvas, ox: float, top: float, w: float, data: dict, page_num: int) -> float:
    """Draw page title, provenance strip, and strict unpowered/no-probing banner."""
    y = top
    _text(c, ox, y - 4.0, 'HAND20 Slim — Mosrac J1506 One-Sample Intake: What to Verify Before Buying 20',
          font='Helvetica-Bold', size=10.6, color=INK)
    _text(c, ox + w, y - 4.0, f'Page {page_num} of 3',
          font='Helvetica-Bold', size=8.5, color=SOFT, align='right')
    prov = (
        f"OEM: Mosrac J1506 / J01506-00000 V1.0 (draw {data['drawing_sha256'][:8]}; STEP {data['step_sha256'][:8]} named DQ1508) | "
        f"Slim {data['profile_sha256'][:8]}/{data['skeleton_sha256'][:8]} | mm, g"
    )
    _text(c, ox, y - 7.8, prov, font='Helvetica', size=7.2, color=SOFT)
    y -= 9.8
    _box(c, ox, y, w, 10.0, fill=WARN_BG, stroke=WARN_BD, lw=0.8)
    _text(c, ox + 2.0, y - 3.8,
          'UNPOWERED EXTERNAL INTAKE ONLY — NO POWER, NO PROBING HOLES (NOT EVEN SMOOTH PINS), NO DMM ON CONTACTS, NO TESTS ON PEOPLE.',
          font='Helvetica-Bold', size=6.85, color=WARN_TX)
    _text(c, ox + 2.0, y - 7.8,
          'HOLD ordering 20 motors, machining metal, or probing holes/contacts until written supplier permissions & procedures (Q1–Q9) are received.',
          font='Helvetica', size=7.3, color=INK)
    return y - 12.0


def _draw_side_section(c: canvas.Canvas, x0: float, y_top: float, w: float, h: float, data: dict) -> None:
    """Annotated side section: +X output RIGHT, -X rear LEFT; shows fixed shoulder vs output extremity."""
    _box(c, x0, y_top, w, h, fill=None, stroke=RULE, lw=0.5)
    _text(c, x0 + 2.0, y_top - 4.0, '1. Side Section (+X output R, -X rear L)',
          font='Helvetica-Bold', size=7.9, color=INK)
    _text(c, x0 + 2.0, y_top - 7.3, 'J01506-00000 V1.0 uses First-Angle Projection',
          size=6.7, color=SOFT)

    cad = data['cad']
    scale = 1.78
    cx = x0 + w * 0.49
    cy = y_top - h * 0.48

    def sx(mx: float) -> float:
        return cx + mx * scale

    def sy(mz: float) -> float:
        return cy + mz * scale

    r = cad['diameter_mm'] / 2.0
    rear = cad['rear_x_mm']
    front = cad['front_x_mm']
    sh = cad['shoulder_x_mm']
    eb, ef = cad['ear_x_mm']
    fl_r = cad['output_diam_mm'] / 2.0
    res = cad['slim_rear_reserve_mm']
    seam_front = sh - 5.00
    seam_rear = sh - 14.80

    # Slim 1.70 mm rear tail reserve zone (X = -11.25..-9.55)
    _box(c, sx(rear - res), sy(r), res * scale, 2 * r * scale,
         fill=WARN_BG, stroke=WARN_BD, lw=0.5)
    # Main barrel (rear to fixed shoulder)
    _box(c, sx(rear), sy(r), (sh - rear) * scale, 2 * r * scale,
         fill=LIGHT, stroke=INK, lw=0.8)
    # Published axial seams (5.00 and 14.80 from fixed shoulder)
    _line(c, sx(seam_front), sy(r), sx(seam_front), sy(-r), color=SOFT, lw=0.5, dash=(1.5, 1.5))
    _line(c, sx(seam_rear), sy(r), sx(seam_rear), sy(-r), color=SOFT, lw=0.5, dash=(1.5, 1.5))
    # Output flange projection (sh -> front = 0.10 mm)
    _box(c, sx(sh), sy(fl_r), (front - sh) * scale, 2 * fl_r * scale,
         fill=HexColor('#DCE7F3'), stroke=BLUE, lw=0.9)
    # Ear band (X = +0.75..+2.25)
    ear_r = cad['ear_sweep_diam_mm'] / 2.0
    _box(c, sx(eb), sy(ear_r), (ef - eb) * scale, (ear_r - r) * scale,
         fill=HexColor('#D8E2E8'), stroke=INK, lw=0.7)
    _box(c, sx(eb), sy(-r), (ef - eb) * scale, (ear_r - r) * scale,
         fill=HexColor('#D8E2E8'), stroke=INK, lw=0.7)
    # Centerline
    _line(c, sx(rear - res - 1.0), cy, sx(front + 1.5), cy, color=SOFT, lw=0.4, dash=(2, 2))
    # 2.20 MAX conservative design limit line
    tlim = cad['thread_limit_x_mm']
    _line(c, sx(tlim), sy(fl_r), sx(tlim), sy(-fl_r), color=RED, lw=0.9, dash=(2, 1.5))

    # Top dimension: (19.10) ref overall + 10.30 bare rear-of-ear
    y_dim_top = sy(ear_r) + 2.6
    _line(c, sx(rear), y_dim_top, sx(front), y_dim_top, color=INK, lw=0.45)
    _text(c, sx((rear + front) / 2), y_dim_top + 1.2, '(19.10) ref overall', size=6.9, color=INK, align='center')

    # Bottom axial dimensions (from fixed shoulder X=+9.45)
    y_b1 = sy(-ear_r) - 2.2
    _line(c, sx(seam_front), y_b1, sx(sh), y_b1, color=TEAL, lw=0.55)
    _text(c, sx((seam_front + sh) / 2), y_b1 - 2.5, '5.00 +0/-0.07', size=6.4, color=TEAL, align='center')

    y_b2 = y_b1 - 4.8
    _line(c, sx(seam_rear), y_b2, sx(sh), y_b2, color=TEAL, lw=0.55)
    _text(c, sx((seam_rear + sh) / 2), y_b2 - 2.5, '14.80 ±0.10 (fixed shoulder)', size=6.4, color=TEAL, align='center')

    # View arrows tying View 2 (looking -X) and View 3 (looking +X)
    _arrow(c, sx(front + 6.2), cy + 10.5, sx(front + 2.2), cy + 10.5, color=BLUE, lw=0.6, head=1.4)
    _text(c, sx(front + 6.2), cy + 12.0, 'View 2', size=6.5, color=BLUE, align='right')
    _arrow(c, sx(rear - res - 5.2), cy + 10.5, sx(rear - res - 1.2), cy + 10.5, color=WARN_TX, lw=0.6, head=1.4)
    _text(c, sx(rear - res - 5.2), cy + 12.0, 'View 3', size=6.5, color=WARN_TX, align='left')

    # Barrel OD clear ABOVE centerline
    _text(c, sx(rear) + 1.0, cy + 5.2, 'Ø16.00', size=6.9, color=INK)
    _text(c, sx(rear) + 1.0, cy + 2.4, '+0/-0.01', size=6.6, color=SOFT)

    # 2.20 MAX conservative design limit clear below centerline
    _text(c, sx(tlim) - 1.0, cy - 3.0, '2.20 MAX limit', size=6.6, color=RED, align='right')
    _text(c, sx(tlim) - 1.0, cy - 5.6, '(NO probing)', size=6.4, color=RED, align='right')

    # Right-side output shoulder vs flange callouts
    _text(c, sx(front) + 1.2, cy + 3.2, '+X output', size=6.8, color=BLUE)
    _text(c, sx(front) + 1.2, cy + 0.2, 'Ø13.40', size=6.8, color=BLUE)
    _text(c, sx(front) + 1.2, cy - 2.7, '0.10 proj', size=6.6, color=BLUE)
    _text(c, sx(front) + 1.2, cy - 5.6, 'over shldr', size=6.4, color=SOFT)

    # Bottom caption linking 7.20 shoulder datum & Slim 10.30 / 11.60 / 1.70 tail budget
    _text(c, x0 + 1.8, y_top - h + 4.4,
          'Ear 1.50 @ 7.20 fixed shldr (7.30-8.80 from out)', size=6.3, color=INK)
    _text(c, x0 + 1.8, y_top - h + 1.5,
          'Slim: 10.30 bare + <=1.30 lead <=11.60 (1.70 tail)', size=6.3, color=WARN_TX)


def _draw_end_view(c: canvas.Canvas, x0: float, y_top: float, w: float, h: float,
                   data: dict, *, rear: bool) -> None:
    """Draw Output Face (View 2, looking -X) or Rear Face (View 3, looking +X) with arrowheads."""
    _box(c, x0, y_top, w, h, fill=None, stroke=RULE, lw=0.5)
    cad = data['cad']
    if not rear:
        _text(c, x0 + 1.8, y_top - 4.0, '2. Output Face (looking -X)',
              font='Helvetica-Bold', size=7.9, color=INK)
        _text(c, x0 + 1.8, y_top - 7.3, '+Y RIGHT, +Z UP (blank 6th hole)',
              size=6.7, color=SOFT)
    else:
        _text(c, x0 + 1.8, y_top - 4.0, '3. Rear Face (looking +X)',
              font='Helvetica-Bold', size=7.9, color=INK)
        _text(c, x0 + 1.8, y_top - 7.3, '+Y LEFT, +Z UP (clocking unverified)',
              size=6.7, color=WARN_TX)

    scale = 1.82
    cx = x0 + w * 0.50
    cy = y_top - h * 0.52

    def px(my: float) -> float:
        return cx + (-my if rear else my) * scale

    def pz(mz: float) -> float:
        return cy + mz * scale

    # Reference 16x16 square (dashed)
    sq = 8.0 * scale
    c.saveState()
    c.setStrokeColor(RULE)
    c.setLineWidth(0.4)
    c.setDash(2, 2)
    c.rect((cx - sq) * MM, (cy - sq) * MM, (2 * sq) * MM, (2 * sq) * MM, fill=0, stroke=1)
    c.restoreState()

    # 4 ears at ±6.788 mm
    c.saveState()
    c.setFillColor(HexColor('#E8EEF2'))
    c.setStrokeColor(INK)
    c.setLineWidth(0.6)
    for hy, hz in cad['ear_holes_yz_mm']:
        c.circle(px(hy) * MM, pz(hz) * MM, 1.85 * scale * MM, fill=1, stroke=1)
    c.restoreState()

    # Barrel Ø16
    c.saveState()
    c.setFillColor(LIGHT)
    c.setStrokeColor(INK)
    c.setLineWidth(0.8)
    c.circle(cx * MM, cy * MM, (cad['diameter_mm'] / 2.0) * scale * MM, fill=1, stroke=1)
    c.restoreState()

    # Ear holes (4x M1.6 through)
    c.saveState()
    c.setFillColor(HexColor('#FFFFFF'))
    c.setStrokeColor(INK)
    c.setLineWidth(0.6)
    for hy, hz in cad['ear_holes_yz_mm']:
        c.circle(px(hy) * MM, pz(hz) * MM, 0.8 * scale * MM, fill=1, stroke=1)
    c.restoreState()

    # Axes WITH arrowheads
    if not rear:
        _arrow(c, cx, cy, cx, cy + 10.8 * scale, color=SOFT, lw=0.55, head=1.5)
        _text(c, cx + 1.2, cy + 10.2 * scale, '+Z', font='Helvetica-Bold', size=6.8, color=SOFT)
    else:
        _arrow(c, cx, cy, cx, cy + 12.2 * scale, color=SOFT, lw=0.55, head=1.5)
        _text(c, cx, cy + 12.8 * scale, '+Z', font='Helvetica-Bold', size=6.8, color=SOFT, align='center')
    if not rear:
        _arrow(c, cx, cy, cx + 10.8 * scale, cy, color=SOFT, lw=0.55, head=1.5)
        _text(c, cx + 9.6 * scale, cy + 1.3, '+Y', font='Helvetica-Bold', size=6.8, color=SOFT)
    else:
        _arrow(c, cx, cy, cx - 10.8 * scale, cy, color=SOFT, lw=0.55, head=1.5)
        _text(c, cx - 11.2 * scale, cy + 1.3, '+Y', font='Helvetica-Bold', size=6.8, color=SOFT)

    if not rear:
        # Output flange Ø13.40
        c.saveState()
        c.setFillColor(HexColor('#E8F1FA'))
        c.setStrokeColor(BLUE)
        c.setLineWidth(0.7)
        c.circle(cx * MM, cy * MM, (cad['output_diam_mm'] / 2.0) * scale * MM, fill=1, stroke=1)
        c.restoreState()
        # Output PCD circle
        c.saveState()
        c.setStrokeColor(BLUE)
        c.setLineWidth(0.4)
        c.setDash(1.5, 1.5)
        c.circle(cx * MM, cy * MM, (cad['output_pcd_mm'] / 2.0) * scale * MM, fill=0, stroke=1)
        c.restoreState()
        # 5 output holes
        c.saveState()
        c.setFillColor(HexColor('#FFFFFF'))
        c.setStrokeColor(BLUE)
        c.setLineWidth(0.7)
        for hy, hz in cad['output_holes_yz_mm']:
            c.circle(px(hy) * MM, pz(hz) * MM, 0.78 * scale * MM, fill=1, stroke=1)
        c.restoreState()
        # Blank +Z station: clean leader outside barrel rim (zero overlap!)
        br = cad['output_pcd_mm'] / 2.0
        _line(c, px(0.0), pz(br), px(5.8), pz(10.6), color=RED, lw=0.55)
        _text(c, px(6.1), pz(10.2), 'BLANK (+Z)', font='Helvetica-Bold', size=6.6, color=RED)
        _text(c, x0 + 1.8, y_top - h + 4.4,
              '5x M1.6 on Ø10.20±0.01 (30,150,210,270,330°)', size=6.5, color=BLUE)
        _text(c, x0 + 1.8, y_top - h + 1.5,
              '4x M1.6 ears on Ø19.20±0.01 (45,135,225,315°)', size=6.5, color=INK)
    else:
        # Rear modeled pads (CAD MODEL ONLY) with clean leader callouts OUTSIDE barrel ring
        pad_colors = {'green': GREEN, 'yellow': GOLD, 'black': INK, 'red': RED}
        short_lbl = {'green 485-': '485-', 'yellow 485+': '485+', 'black power-': 'P-', 'red power+': 'P+'}
        upper_xs = [cx - 11.5, cx - 4.0, cx + 4.0, cx + 11.5]
        lower_xs = [cx - 11.5, cx - 4.0, cx + 4.0, cx + 11.5]
        for row_pads, row_lbls, target_xs, target_y, text_dy in (
            (cad['upper_pads_yz_mm'], cad['upper_labels_lr'], upper_xs, cy + 16.5, +1.0),
            (cad['lower_pads_yz_mm'], cad['lower_labels_lr'], lower_xs, cy - 16.5, -2.5),
        ):
            for (py_mm, pz_mm), lbl, tx in zip(row_pads, row_lbls, target_xs):
                col = pad_colors[lbl.split()[0]]
                gx, gz = px(py_mm), pz(pz_mm)
                c.saveState()
                c.setFillColor(col)
                c.setStrokeColor(INK)
                c.setLineWidth(0.5)
                c.circle(gx * MM, gz * MM, 0.78 * scale * MM, fill=1, stroke=1)
                c.restoreState()
                _line(c, gx, gz, tx, target_y, color=col, lw=0.45)
                _text(c, tx, target_y + text_dy, short_lbl[lbl],
                      font='Helvetica-Bold', size=6.5, color=col, align='center')
        _text(c, cx, cy + 1.4, 'CAD MODEL PADS ONLY', font='Helvetica-Bold', size=6.4, color=WARN_TX, align='center')
        _text(c, cx, cy - 1.6, 'Z=±5.3, Y=±3,±1 (Ø1.0)', size=6.3, color=SOFT, align='center')
        _text(c, x0 + 1.6, y_top - h + 4.4,
              'Upper L->R: Green 485-, Yellow 485+, Black P-, Red P+', size=5.9, color=INK)
        _text(c, x0 + 1.6, y_top - h + 1.5,
              'Lower L->R: reversed. Pass-through UNCONFIRMED.', size=5.9, color=WARN_TX)


def _draw_page1(c: canvas.Canvas, ox: float, oy: float, data: dict) -> None:
    w, h = LIVE
    top = oy + h
    y = _draw_header(c, ox, top, w, data, page_num=1)

    # Sample & metrology header (generous writing space)
    _box(c, ox, y, w, 19.5, fill=LIGHT, stroke=RULE, lw=0.6)
    _text(c, ox + 2.0, y - 4.2, 'Sample & Instrument Header (blank by design — complete before handling)',
          font='Helvetica-Bold', size=8.2, color=INK)
    _text(c, ox + 2.0, y - 10.2,
          'Sample ID / Serial: _____________________   Label Photo ID: _________________   Date: _____________',
          size=7.9, color=INK)
    _text(c, ox + 2.0, y - 16.4,
          '0.001 mm Mic ID & ±uncert.: __________________   Optical/Gauge ID: _______________   Inspector: ________',
          size=7.9, color=INK)
    y -= 22.0

    # Three annotated CAD datum views
    diag_h = 72.0
    gap = 2.5
    w_side = 70.0
    w_end = (w - w_side - 2 * gap) / 2.0
    _draw_side_section(c, ox, y, w_side, diag_h, data)
    _draw_end_view(c, ox + w_side + gap, y, w_end, diag_h, data, rear=False)
    _draw_end_view(c, ox + w_side + w_end + 2 * gap, y, w_end, diag_h, data, rear=True)
    y -= diag_h + 3.2

    _text(c, ox, y - 3.0,
          'CAD Frame (handcad/drives.py, slim/drives.py, qualification/oem.json): X=0 mid-length, +X output, -X rear, +Z blank 6th output station.',
          font='Helvetica-Bold', size=7.4, color=TEAL)
    y -= 6.0

    # Plain-language "What to verify on one sample" table
    _text(c, ox, y - 3.2, 'What to Verify on One Sample — Published Facts vs. Model Assumptions vs. Unconfirmed',
          font='Helvetica-Bold', size=9.0, color=INK)
    y -= 5.4

    cols = [30.0, 54.0, 52.0, w - 136.0]
    headers = ['Area', 'Published Facts (J01506-00000 V1.0)', 'CAD / STEP Model Assumptions', 'Unconfirmed / Blocked']
    _box(c, ox, y, w, 6.2, fill=INK, stroke=INK, lw=0.5)
    cx = ox
    for cw, hd in zip(cols, headers):
        _text(c, cx + 1.4, y - 4.3, hd, font='Helvetica-Bold', size=7.4, color=HexColor('#FFFFFF'))
        cx += cw
    y -= 6.2

    ep_rows = [
        ('Identity & Material',
         'J1506, 100:1 cycloidal, 24V, 1.5A, 26 g, IP51, no brake, RS485. Title block material: SUS304.',
         'Vendor STEP internal name DQ1508; reducer CD-1606-100-2.',
         'Exact shipping P/N & rev; internal motor OD; mass tol; price/MOQ.'),
        ('Body & Axial Datums',
         'Barrel Ø16.00 (+0/-0.01); front 5.00 (+0/-0.07); shoulder-to-rear seam 14.80 ±0.10; 4x M1.6 thru on Ø19.20±0.01.',
         'Length (19.10) ref; ear 1.50 at 7.20 from fixed shoulder (7.30-8.80 from output); ear sweep Ø21.49.',
         'Overall length tol; ear thickness/station tol; seating face; torque.'),
        ('Output Flange',
         'Ø13.40 (+0/-0.005), proj 0.10 (+0.005/-0.040), 5x M1.6x0.35 on Ø10.20±0.01, label "2.2 MAX".',
         'STEP shows 2.40 flange with through holes (no floor). 2.20 MAX is conservative engagement limit. +Z blank.',
         'Min usable full thread & blind-vs-through floor (NO probing); runout; clocking; bearing loads.'),
        ('Rear & Wiring',
         'Rear view labels: upper L->R Green 485-, Yellow 485+, Black P-, Red P+; lower reversed.',
         'CAD pads Ø1.0 @ Z=±5.3, Y=±3,±1; Slim 10.30 bare rear-of-ear & 1.70 tail reserve.',
         'Photo shows closed cap/grommet/plug (unmeasured); pass-through, ESD & SKU unconfirmed (NO DMM).'),
        ('Drive & Control',
         'RS485 bus; rated 0.35 N·m / 150 rpm; peak 0.9 N·m / 200 rpm.',
         'Assumes integrated drive fits Ø16x19.10; 20 units = 520 g.',
         'Protocol manual; driver; encoder/homing; 1.5A DC/phase; backdrive; thermal.'),
    ]
    row_h = 16.0
    for idx, rvals in enumerate(ep_rows):
        bg = LIGHT if idx % 2 == 0 else None
        _box(c, ox, y, w, row_h, fill=bg, stroke=RULE, lw=0.4)
        cx = ox
        for ci, (cw, txt) in enumerate(zip(cols, rvals)):
            if ci > 0:
                _line(c, cx, y, cx, y - row_h, color=RULE, lw=0.4)
            lines_w = _wrap(txt, max_ch=int(cw * 0.65), max_lines=4)
            for li, ln in enumerate(lines_w):
                _text(c, cx + 1.3, y - 3.6 - li * 3.6, ln,
                      font='Helvetica-Bold' if ci == 0 else 'Helvetica',
                      size=7.1, color=WARN_TX if ci == 3 else INK)
            cx += cw
        y -= row_h

    # Handling rules box
    y -= 3.2
    _box(c, ox, y, w, 24.5, fill=LIGHT, stroke=TEAL, lw=0.7)
    _text(c, ox + 2.0, y - 4.0, 'Unpowered Handling Rules (Zero Hardware Baseline)',
          font='Helvetica-Bold', size=8.2, color=TEAL)
    rules = [
        '1. Support the stationary Ø16 barrel; never clamp the 1.50 mm ears, twist/load the output flange, or apply electrical power.',
        '2. Use a 0.001 mm micrometer for Ø16.00 (+0/-0.01) & Ø13.40 (+0/-0.005), and optical/G1/root_trial visual checks for ±0.01 mm PCDs.',
        '3. DO NOT probe the 5x M1.6 output holes with pins, gauges, or screws until written supplier confirmation & procedure (Q9).',
        '4. DO NOT touch rear contacts with ANY DMM (ohms, continuity, diode, or insulation tester) until written supplier permission & procedure (Q6).',
        '5. Always record instrument ID and positive ±uncertainty; evaluate published bands via qualification/oem.py and Slim tail via lead_budget.py.',
    ]
    for i, rl in enumerate(rules):
        _text(c, ox + 2.0, y - 8.2 - i * 3.5, rl, size=7.2, color=INK)


# Concise 2-line display text for Page 2 table (no truncation)
_PDF_LIMIT_TEXT = {
    'ID-01': ('J1506 / 100:1 / V1.0', 'Match written Q1 (STEP = DQ1508)'),
    'ID-02': ('26 g (published)', 'Record only (no published tol)'),
    'DIM-01': ('16.00 mm (3 sta x 2 axes)', 'Pub: 15.99..16.00 (0.001 mm mic)'),
    'DIM-02': ('5.00 mm from fixed shldr', 'Published: 4.93..5.00 (5 +0/-0.07)'),
    'DIM-03': ('14.80 mm from fixed shldr', 'Published: 14.70..14.90 (14.8 ±0.1)'),
    'DIM-04': ('19.10 mm ref (incl. proj)', 'No pub tol; oem.py screen ±0.10'),
    'DIM-05': ('7.20 shldr / 1.50 ear', 'Untoleranced (7.30/8.80 from out)'),
    'DIM-06': ('16.00 mm across flats', 'Ref only; STEP ear sweep Ø21.49'),
    'DIM-07': ('13.40 mm (turning face)', 'Pub: 13.395..13.400 (0.001 mm mic)'),
    'DIM-08': ('0.10 mm over fixed shldr', 'Published: 0.060..0.105 (4 places)'),
    'DIM-09': ('5x M1.6x0.35 "2.2 MAX"', 'HOLD: NO pins/screws until Q9'),
    'DIM-10': ('Ø19.20 / Ø10.20 (+Z blank)', 'Pub: ±0.01 (optical/G1 visual only)'),
    'SLIM-01': ('10.30 bare / <=11.60 max', 'Slim screen: <=11.60 w/ real joint'),
    'SLIM-02': ('CAD model: 2x4 @ Z=±5.3', 'Visual form; inside Ø16 & 12 gate'),
    'SLIM-03': ('0.50 axial nom under R7.3', 'Slim: 0.35 axial feeler (0.409 rad)'),
    'SLIM-04': ('Trial: R<=7.60 & <=1.30 proj', '1.70/R7.95 gross; plug<=14.80 diag'),
    'ELEC-01': ('Upper G/Y/Black/Red', 'VISUAL ONLY; record colors/form'),
    'ELEC-02': ('STOP / HOLD on DMM', 'NO DMM/ohms/cont/insul until Q6'),
    'CTRL-01': ('HOLD: RS485 pos & homing', 'Go: motor/out side & abs/home (Q4)'),
}


def _draw_page2(c: canvas.Canvas, ox: float, oy: float, data: dict) -> None:
    w, h = LIVE
    top = oy + h
    y = _draw_header(c, ox, top, w, data, page_num=2)

    _text(c, ox, y - 3.2,
          'A. Unpowered External Measurements & Visual Checks (ID-for-ID match with j1506_first_article_intake.csv)',
          font='Helvetica-Bold', size=8.6, color=INK)
    y -= 5.2

    # Generous pen-friendly columns (19 rows x 9.6 mm = 182.4 mm)
    cols = [13.0, 47.0, 15.0, 44.0, 13.5, 13.5, 13.5, 13.5, w - 173.0]
    hdrs = ['ID', 'Feature / Check', 'Source', 'Nominal / Limit or Hold', 'Reading 1', 'Reading 2', 'Reading 3', '±Uncert.', 'Result']
    _box(c, ox, y, w, 6.2, fill=INK, stroke=INK, lw=0.5)
    cx = ox
    for cw, hd in zip(cols, hdrs):
        _text(c, cx + 1.0, y - 4.3, hd, font='Helvetica-Bold', size=7.1, color=HexColor('#FFFFFF'))
        cx += cw
    y -= 6.2

    rows = [r for r in csv_rows(data) if r['category'] not in ('supplier_question', 'hold_gate')]
    row_h = 9.6
    for idx, r in enumerate(rows):
        is_hold = r['basis'] == 'hold_gate'
        bg = WARN_BG if is_hold else (LIGHT if idx % 2 == 0 else None)
        _box(c, ox, y, w, row_h, fill=bg, stroke=RULE, lw=0.45)
        cx = ox
        lim_l1, lim_l2 = _PDF_LIMIT_TEXT[r['item_id']]
        feat_lines = _wrap(r['feature'], max_ch=33, max_lines=3)
        for ci, cw in enumerate(cols):
            if ci > 0:
                _line(c, cx, y, cx, y - row_h, color=RULE, lw=0.4)
            if ci == 0:
                _text(c, cx + 1.0, y - 5.6, r['item_id'], font='Helvetica-Bold', size=7.1,
                      color=WARN_TX if is_hold else INK)
            elif ci == 1:
                if len(feat_lines) == 1:
                    _text(c, cx + 1.0, y - 5.6, feat_lines[0], size=6.9, color=INK)
                elif len(feat_lines) == 2:
                    _text(c, cx + 1.0, y - 3.7, feat_lines[0], size=6.9, color=INK)
                    _text(c, cx + 1.0, y - 7.3, feat_lines[1], size=6.7, color=SOFT)
                else:
                    for li, fl in enumerate(feat_lines):
                        _text(c, cx + 1.0, y - 2.8 - li * 2.8, fl, size=6.3, color=INK if li == 0 else SOFT)
            elif ci == 2:
                _text(c, cx + 1.0, y - 5.6, BASIS_LABELS[r['basis']], font='Helvetica-Bold', size=6.7,
                      color=WARN_TX if is_hold else INK)
            elif ci == 3:
                _text(c, cx + 1.0, y - 3.7, lim_l1, font='Helvetica-Bold' if is_hold else 'Helvetica',
                      size=6.8, color=WARN_TX if is_hold else INK)
                _text(c, cx + 1.0, y - 7.3, lim_l2, size=6.5, color=WARN_TX if is_hold else SOFT)
            cx += cw
        y -= row_h

    y -= 3.5
    _text(c, ox, y - 3.0,
          'Notes: Leave Reading/Uncert. blank for HOLD items (DIM-09, ELEC-02, CTRL-01) until written supplier permissions (Q4/Q6/Q9). Units: mm unless noted.',
          size=6.8, color=SOFT)


def _draw_page3(c: canvas.Canvas, ox: float, oy: float, data: dict) -> None:
    w, h = LIVE
    top = oy + h
    y = _draw_header(c, ox, top, w, data, page_num=3)

    # Section B: 9 Mandatory Technical Supplier Questions (SUP-01..SUP-09, 1-to-1 with CSV)
    _text(c, ox, y - 3.2,
          'B. Nine Mandatory Technical Supplier Questions (ID-for-ID with CSV; full bilingual text in motor-supplier-questions.md)',
          font='Helvetica-Bold', size=8.4, color=INK)
    y -= 5.2

    sup_cols = [15.0, 118.0, 22.0, w - 155.0]
    sup_hdrs = ['ID', 'Question to Resolve in Writing (Q1–Q9)', 'Pass / Hold', 'Written Ref / Date']
    _box(c, ox, y, w, 6.0, fill=INK, stroke=INK, lw=0.5)
    cx = ox
    for cw, hd in zip(sup_cols, sup_hdrs):
        _text(c, cx + 1.2, y - 4.2, hd, font='Helvetica-Bold', size=7.2, color=HexColor('#FFFFFF'))
        cx += cw
    y -= 6.0

    sup_rows = [r for r in csv_rows(data) if r['category'] == 'supplier_question']
    sup_h = 8.8
    for idx, r in enumerate(sup_rows):
        bg = LIGHT if idx % 2 == 0 else None
        _box(c, ox, y, w, sup_h, fill=bg, stroke=RULE, lw=0.45)
        cx = ox
        for ci, cw in enumerate(sup_cols):
            if ci > 0:
                _line(c, cx, y, cx, y - sup_h, color=RULE, lw=0.4)
            if ci == 0:
                _text(c, cx + 1.2, y - 5.4, r['item_id'], font='Helvetica-Bold', size=7.2, color=INK)
            elif ci == 1:
                _text(c, cx + 1.2, y - 5.4, r['feature'], size=7.2, color=INK)
            cx += cw
        y -= sup_h

    _text(c, ox, y - 3.6,
          'Commercial note (Q10, tracked separately from technical gates): sample price, lead time, MOQ, and USB-RS485 debug tool availability.',
          size=7.1, color=SOFT)
    y -= 7.2

    # Section C: 6 Hold Gates Before Ordering 20 Motors (GATE-01..GATE-06, 1-to-1 with CSV)
    _text(c, ox, y - 3.2,
          'C. Hold Gates Before Ordering 20 Motors, Machining Metal, or Energizing Stage 2 Bench (ID-for-ID with CSV)',
          font='Helvetica-Bold', size=8.4, color=WARN_TX)
    y -= 5.2

    gate_cols = [16.0, 117.0, 22.0, w - 155.0]
    gate_hdrs = ['ID', 'Hold Gate Requirement & Governing Criteria', 'Pass / Hold', 'Initials / Date']
    _box(c, ox, y, w, 6.0, fill=WARN_BD, stroke=WARN_BD, lw=0.5)
    cx = ox
    for cw, hd in zip(gate_cols, gate_hdrs):
        _text(c, cx + 1.2, y - 4.2, hd, font='Helvetica-Bold', size=7.2, color=HexColor('#FFFFFF'))
        cx += cw
    y -= 6.0

    gate_rows = [r for r in csv_rows(data) if r['category'] == 'hold_gate' and r['item_id'].startswith('GATE-')]
    gate_h = 11.2
    for idx, r in enumerate(gate_rows):
        bg = WARN_BG if idx % 2 == 0 else None
        _box(c, ox, y, w, gate_h, fill=bg, stroke=WARN_BD, lw=0.45)
        cx = ox
        for ci, cw in enumerate(gate_cols):
            if ci > 0:
                _line(c, cx, y, cx, y - gate_h, color=WARN_BD, lw=0.35)
            if ci == 0:
                _text(c, cx + 1.2, y - 6.4, r['item_id'], font='Helvetica-Bold', size=7.3, color=WARN_TX)
            elif ci == 1:
                _text(c, cx + 1.2, y - 4.4, r['feature'], font='Helvetica-Bold', size=7.1, color=INK)
                _text(c, cx + 1.2, y - 8.4, r['limit'], size=6.9, color=SOFT)
            cx += cw
        y -= gate_h

    # Sign-off box (explicitly prerequisites only — never clears 20-unit order or energization)
    y -= 4.0
    _box(c, ox, y, w, 19.0, fill=LIGHT, stroke=RULE, lw=0.6)
    _text(c, ox + 2.0, y - 4.0, 'Intake Disposition (prerequisites only — this unpowered intake alone NEVER clears a 20-unit order or energization)',
          font='Helvetica-Bold', size=7.4, color=INK)
    _text(c, ox + 2.0, y - 9.8,
          'Disposition:   [ ] HOLD (default)    [ ] READY FOR SUPPLIER REVIEW    [ ] READY FOR SEPARATE BENCH REVIEW (NO power)',
          font='Helvetica-Bold', size=7.4, color=WARN_TX)
    _text(c, ox + 2.0, y - 15.6,
          'Reviewer: __________________________   Signature: ______________________   Date: _______________',
          size=7.7, color=INK)
    y -= 21.5

    # Section D: Cross-links to existing repo forms
    _box(c, ox, y, w, 23.0, fill=LIGHT, stroke=TEAL, lw=0.6)
    _text(c, ox + 2.0, y - 3.8, 'Existing Repo Forms & Verification Scripts Cross-Linked Here (Do Not Duplicate)',
          font='Helvetica-Bold', size=8.0, color=TEAL)
    links = [
        '• G1 form gauge & published outline check: qualification/GAUGES.md, qualification/measurements.csv, qualification/oem.py',
        '• Slim 1.70 mm rear tail coupon: qualification/slim/README.md, qualification/slim/measurements.csv, qualification/slim/lead_budget.py',
        '• Passive axial-tilt / free-play & fastener sorting: qualification/play/measurements_template.csv, hardware/sorting/worksheet.csv',
        '• Optional factory-lead & RS485 encoder FAQ (no assumed connector/boot): electronics/factory-leads.md',
        '• Written supplier questionnaire & Stage 2 powered bench (HOLD): docs/evidence/research/motor-supplier-questions.md, electronics/qualification.md',
    ]
    for i, lk in enumerate(links):
        _text(c, ox + 2.0, y - 7.3 - i * 3.2, lk, size=6.8, color=SOFT)


def build_pdf(out_path: Path, paper: str, data: dict) -> Path:
    pw, ph = PAPERS[paper]
    lw, lh = LIVE
    ox = (pw - lw) / 2.0
    oy = (ph - lh) / 2.0
    c = canvas.Canvas(str(out_path), pagesize=(pw * MM, ph * MM))
    c.setTitle('HAND20 Slim — Mosrac J1506 Unpowered First-Article Intake')
    c.setAuthor('HAND20 qualification/motor_intake')
    _draw_page1(c, ox, oy, data)
    c.showPage()
    _draw_page2(c, ox, oy, data)
    c.showPage()
    _draw_page3(c, ox, oy, data)
    c.showPage()
    c.save()
    return out_path


def write_blank_csv(out_path: Path, data: dict) -> Path:
    rows = csv_rows(data)
    with out_path.open('w', newline='', encoding='utf-8') as f:
        w = csv.DictWriter(f, fieldnames=CSV_FIELDS)
        w.writeheader()
        for r in rows:
            w.writerow({
                'category': r['category'],
                'item_id': r['item_id'],
                'feature': r['feature'],
                'basis': r['basis'],
                'nominal': r['nominal'],
                'unit': r['unit'],
                'published_or_screen_limit': r['limit'],
                'reading_1': '',
                'reading_2': '',
                'reading_3': '',
                'uncertainty_bound': '',
                'instrument_id': '',
                'status': '',
                'notes': r['notes'],
            })
    return out_path


def generate_all(out_dir: Path, *, render_png: bool = False, dpi: int = 150) -> dict:
    out_dir.mkdir(parents=True, exist_ok=True)
    data = load_intake_data()
    a4_pdf = build_pdf(out_dir / 'hand20-j1506-intake-A4.pdf', 'A4', data)
    lt_pdf = build_pdf(out_dir / 'hand20-j1506-intake-Letter.pdf', 'Letter', data)
    csv_path = write_blank_csv(out_dir / 'j1506_first_article_intake.csv', data)
    pngs: list[str] = []
    if render_png:
        import pymupdf
        for pdf in (a4_pdf, lt_pdf):
            doc = pymupdf.open(pdf)
            for idx, page in enumerate(doc):
                pix = page.get_pixmap(dpi=dpi)
                p = out_dir / f'{pdf.stem}-p{idx + 1}.png'
                pix.save(str(p))
                pngs.append(p.name)
            doc.close()
    summary = {
        'schema': 'hand20.motor_intake.v2',
        'pages': 3,
        'dpi': dpi if render_png else None,
        'files': [a4_pdf.name, lt_pdf.name, csv_path.name] + pngs,
        'profile_sha256': data['profile_sha256'],
        'skeleton_sha256': data['skeleton_sha256'],
        'drawing_sha256': data['drawing_sha256'],
        'step_sha256': data['step_sha256'],
        'csv_rows': len(csv_rows(data)),
    }
    (out_dir / 'manifest.json').write_text(json.dumps(summary, indent=1) + '\n')
    return summary


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description='Generate J1506 unpowered one-sample intake PDFs & blank CSV')
    ap.add_argument('--out', type=Path, required=True, help='Output directory')
    ap.add_argument('--png', action='store_true', help='Also render PNG proofs via pymupdf')
    ap.add_argument('--dpi', type=int, default=150, help='PNG proof DPI (default 150, >=125)')
    args = ap.parse_args(argv)
    res = generate_all(args.out, render_png=args.png, dpi=args.dpi)
    print(f"motor_intake generated {res['pages']}-page A4/Letter PDFs + {res['csv_rows']}-row blank CSV -> {args.out}")
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
