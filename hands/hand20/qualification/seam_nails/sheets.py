"""True size pattern sheet as SVG and PDF, and a plain cut file for a hobby cutter."""
from __future__ import annotations

from xml.sax.saxutils import escape

import numpy as np

from .source import PROVISIONAL, UNPOWERED

PAPER = {"a4": (210., 297.), "letter": (215.9, 279.4)}
W, H = 190., 254.           # drawing area that fits inside both papers
TOP = 30.                   # top of the size square, everything below hangs from it


def layout(flats: dict, marks: dict | None = None) -> list:
    """(digit, points in sheet mm with y down, cuticle x, tip x, box) for two rows of five.

    `marks` holds where the gauge's two notches meet each flat nail. Without it the ends of the outline are used.
    """
    out = []
    for row in range(2):
        for k, (digit, p) in enumerate(flats.items()):
            q = p * [1, -1]                                     # tip up on the page, not mirrored
            mid = .5 * (q.min(0) + q.max(0))
            c = np.array([19 + 38 * k, TOP + 44 + 42 * row])
            pts = q - mid + c
            y = pts[:, 1]
            tip = pts[np.abs(y - y.min()) < .25, 0].mean()
            cut = pts[np.abs(y - y.max()) < .25, 0].mean()
            if marks:
                cut, tip = (m[0] - mid[0] + c[0] for m in marks[digit])
            out.append((digit, pts, cut, tip, (*pts.min(0), *pts.max(0))))
    return out


def shapes(flats, note, marks=None):
    """Paper neutral drawing list: lines, polygons and text in mm, y down."""
    s = [("text", 0, 0, 3.3, PROVISIONAL), ("text", 0, 4.8, 3.3, UNPOWERED),
         ("text", 0, 14, 5.2, "HAND20 Seam, film nails for the RIGHT hand"),
         ("text", 0, 20, 3.3, "Print at 100% (actual size). Measure the square and the bar before you cut."),
         ("text", 0, 25, 3.3, "Seen from the back of the hand. Fingertips point up the page."),
         ("rect", 0, TOP, 20, 20), ("text", 1.5, TOP + 11, 2.9, "20 x 20 mm"),
         ("line", 30, TOP + 10, 130, TOP + 10, .25), ("text", 72, TOP + 8, 2.9, "100 mm")]
    s += [("line", 30 + 10 * k, TOP + 10, 30 + 10 * k, TOP + (12.5 if k % 5 else 14), .25) for k in range(11)]
    for row, name in enumerate(("Set 1", "Spare set")):
        s.append(("text", 0, TOP + 29 + 42 * row, 3.0, name))
    for digit, p, cut, tip, b in layout(flats, marks):
        s.append(("poly", p, .15))
        s.append(("line", tip, b[1] - 4.5, tip, b[1] - .8, .2))
        s.append(("line", cut, b[3] + .8, cut, b[3] + 4.5, .2))
        s.append(("text", b[0] - 1, b[3] + 8.5, 2.9, f"{digit} {b[2] - b[0]:.1f} x {b[3] - b[1]:.1f}"))
    steps = ["1. Check the size: square 20.0 mm, bar 100.0 mm, each within 0.2 mm.",
             "2. Tape this paper over the film, film face up, backing still on.",
             "3. Cut on the line through paper and film. Turn the film, not the scissors.",
             "4. Copy the two short centre ticks onto the film's edge with a soft pencil.",
             "5. Do the middle finger on scrap knit first and wait a day. See README.",
             "", "The size under each nail is its flat width x length in mm.",
             "A cut nail should measure within 0.3 mm of it."]
    s += [("text", 0, TOP + 126 + 6 * k, 3.4, t) for k, t in enumerate(steps)]
    s += [("text", 0, TOP + 184 + 4 * k, 2.3, t) for k, t in enumerate(note)]
    return s


def svg(flats, note, marks=None) -> str:
    o = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}mm" height="{H}mm" viewBox="0 0 {W} {H}">',
         f'<rect width="{W}" height="{H}" fill="#fff"/>']
    for t, *a in shapes(flats, note, marks):
        if t == "text":
            o.append(f'<text x="{a[0]:.3f}" y="{a[1]:.3f}" font-family="Helvetica,Arial,sans-serif" font-size="{a[2]}">{escape(a[3])}</text>')
        elif t == "line":
            o.append('<line x1="%.3f" y1="%.3f" x2="%.3f" y2="%.3f" stroke="#000" stroke-width="%s"/>' % tuple(a))
        elif t == "rect":
            o.append('<rect x="%s" y="%s" width="%s" height="%s" fill="none" stroke="#000" stroke-width=".25"/>' % tuple(a))
        else:
            o.append(_path(a[0], f'fill="none" stroke="#000" stroke-width="{a[1]}"'))
    return "\n".join([*o, "</svg>", ""])


def _path(p, style):
    return f'<path d="M{" L".join(f"{x:.4f},{y:.4f}" for x, y in p)} Z" {style}/>'


def cut_svg(flats) -> str:
    """Only the five closed cut lines, tight page, for a vinyl cutter. The status is in the title, never a cut path."""
    o, x = [], 5.
    high = max(np.ptp(p[:, 1]) for p in flats.values()) + 10
    for digit, p in flats.items():
        q = p * [1, -1]
        q = q - q.min(0) + [x, 5]
        x = q[:, 0].max() + 5
        o.append(_path(q, f'id="{digit}" fill="none" stroke="#f00" stroke-width=".1"'))
    return "\n".join([f'<svg xmlns="http://www.w3.org/2000/svg" width="{x:.3f}mm" height="{high:.3f}mm" '
                      f'viewBox="0 0 {x:.3f} {high:.3f}">', f"<title>{escape(PROVISIONAL)} {escape(UNPOWERED)}</title>", *o, "</svg>", ""])


def pdf(path, flats, note, paper, scale=1., marks=None):
    """`scale` exists only so the checker can make a deliberately wrong page."""
    from reportlab.pdfgen import canvas
    mm = 72 / 25.4
    pw, ph = PAPER[paper]
    c = canvas.Canvas(str(path), pagesize=(pw * mm, ph * mm), invariant=1)
    c.setTitle("PROVISIONAL HAND20 Seam film nails, true size")
    c.setViewerPreference("PrintScaling", "None")
    c.translate((pw - W) / 2 * mm, (ph + H) / 2 * mm)
    c.scale(mm * scale, mm * scale)
    for t, *a in shapes(flats, note, marks):
        if t == "text":
            c.setFont("Helvetica", a[2])
            c.drawString(a[0], -a[1], a[3])
        elif t == "line":
            c.setLineWidth(a[4])
            c.line(a[0], -a[1], a[2], -a[3])
        elif t == "rect":
            c.setLineWidth(.25)
            c.rect(a[0], -a[1] - a[3], a[2], a[3])
        else:
            c.setLineWidth(a[1])
            q = c.beginPath()
            q.moveTo(a[0][0, 0], -a[0][0, 1])
            for x, y in a[0][1:]:
                q.lineTo(x, -y)
            q.close()
            c.drawPath(q)
    c.showPage()
    c.save()
