"""The four true size pages, as PDF for A4 and Letter and as SVG, from one drawing list.

Everything is in mm, x to the right, y down, inside a W x H area that fits both papers.
"""
from __future__ import annotations

from xml.sax.saxutils import escape

import numpy as np
from shapely.geometry import LineString, Polygon

from .source import STAMP

PAPER = {"a4": (210., 297.), "letter": (215.9, 279.4)}
W, H = 186., 254.
PITCH, COL, ROWS = 35., 17., (78., 124.)
FULL = {"thumb": "Thumb", "index": "Index", "middle": "Middle", "ring": "Ring", "little": "Little"}
GREY = .55
STRIP = (25., 100.)             # peel strip
SCRAP = (30., 110.)             # pull strip of skin
CARD = 50.                      # study stencil


def text(x, y, size, s, bold=False, grey=0., align="l"):
    return ("text", x, y, size, s, bold, grey, align)


def line(x0, y0, x1, y1, w=.2, grey=0., dash=None):
    return ("line", x0, y0, x1, y1, w, grey, dash)


def poly(p, w=.15, grey=0., fill=None, dash=None, tag=None):
    return ("poly", np.asarray(p, float), w, grey, fill, dash, tag)


def rect(x, y, a, b, **k):
    return poly([(x, y), (x + a, y), (x + a, y + b), (x, y + b)], **k)


def _nail(row, at):
    """Flat outline on the page, tip up, not mirrored, and its cuticle and tip marks."""
    q, m = np.array(row["flat_outline_mm"]), np.array(row["flat_marks_mm"])
    c = .5 * (q.min(0) + q.max(0))
    return (q - c) * [1, -1] + at, (m - c) * [1, -1] + at


def _ticks(marks, long=7.):
    """Centre line outside the nail, carried on from the two marks."""
    c, t = marks
    u = (t - c) / np.linalg.norm(t - c)
    return [line(*(t + .8 * u), *(t + (.8 + long) * u)), line(*(c - .8 * u), *(c - (.8 + long) * u))]


def _head(n, title, sub, stamp):
    return [text(0, 6, 5.4, f"HAND20 Pearl nails: {title}", True), text(W, 6, 3.2, f"page {n} of 4", grey=GREY, align="r"),
            text(0, 12, 3.2, sub), text(W, 12, 3.2, stamp, True, align="r")]


def _steps(x, y, rows, size=3.2, gap=5.4):
    return [text(x, y + gap * k, size, r) for k, r in enumerate(rows)]


def _ruler(x, y, upright=False):
    """100 mm bar with a mark every 10."""
    def at(a, b):
        return (x + b, y + a) if upright else (x + a, y + b)
    s = [line(*at(0, 0), *at(100, 0), .25)]
    return s + [line(*at(10 * k, 0), *at(10 * k, 2 if k % 5 else 3.5), .25) for k in range(11)]


def page_cut(kit, stamp):
    s = _head(1, "cut", "Right hand, seen from the back. Fingertips point up the page.", stamp)
    s += [rect(0, 18, 20, 20, w=.25, tag="square"), text(10, 29, 2.8, "20 x 20 mm", align="c"),
          *_ruler(30, 27), text(80, 25, 2.8, "100 mm", align="c"), *_ruler(180, 48, True),
          text(30, 37, 3.0, "Print at 100 %, no fit to page. Both bars must measure 100 mm and the square 20 mm, within 0.2 mm.")]
    for y, name in zip(ROWS, ("Set 1", "Spare set")):
        s.append(text(0, y - 13, 3.0, name, True))
        for k, (d, r) in enumerate(kit["nails"].items()):
            p, m = _nail(r, (COL + PITCH * k, y))
            s += [poly(p, tag=f"nail:{d}"), *_ticks(m),
                  text(COL + PITCH * k, p[:, 1].max() + 11.5, 3.0, FULL[d], True, align="c"),
                  text(COL + PITCH * k, p[:, 1].max() + 15.3, 2.7, f"{np.ptp(p[:, 0]):.1f} x {np.ptp(p[:, 1]):.1f} mm", align="c")]
    s += _steps(0, 162, [
        "1.  Do page 3 first. No nail goes on the glove before the trial passes.",
        "2.  Stick the silicone tape to the back of the white film, liner still on. No bubbles, no heat.",
        "3.  Tape this page over the film, liner down. Cut on the line through paper and film together.",
        "     Use a sharp knife on a mat, so the page keeps a clean hole. The film inside the line is the nail.",
        "4.  Lay the page on the mat and put the film nail back in its hole, white side up.",
        "5.  Stick on the handle: masking tape, 6 mm wide and 70 mm long, on the left half of the nail,",
        "     its right edge exactly on both ticks. That edge is the centre line.",
        "     Lift it off the page and fold both free ends under, up to the nail, so they do not stick to the gauge.",
        "6.  Write the finger's letter on the handle, at the cuticle end: T, I, M, R or L."])
    s += [text(0, 212, 2.7, "The size under each nail is the flat width x length. A cut nail should be within 0.3 mm of it."),
          text(0, 216, 2.7, "The nail looks wider here than on the finger, because it wraps around the back of the fingertip.")]
    return s


def _plan(row, at):
    """Fingertip and nail from above, true size, tip up."""
    c = np.array(row["plan"]["nail"])
    c = .5 * (c.min(0) + c.max(0))

    def put(p):
        return (np.array(p) - c) * [1, -1] + at
    return put(row["plan"]["finger"]), put(row["plan"]["nail"]), put(row["plan"]["marks"])


def page_place(kit, stamp):
    s = _head(2, "place", "True size, seen from above with the fingertip up. Lay the finished finger beside its picture.", stamp)
    for k, (d, r) in enumerate(kit["nails"].items()):
        x = 18.6 + 37.2 * k
        f, n, (b, a) = _plan(r, (x, 37.))
        s += [poly(f, w=.2, grey=.35, fill=.93), poly(n, w=.25, fill=1., tag=f"plan:{d}")]
        s += [line(a[0], a[1] + 1, b[0], b[1] - 1, .12, GREY, (1.2, .8)),
              text(x, 63, 3.0, f"{r['letter']}  {FULL[d]}", True, align="c"),
              text(x, 67, 2.7, f"front {r['front_edge_to_tip_mm']:.1f}, sides {min(r['skin_beside_nail_mm']):.1f} mm", align="c")]
    # Side cut of the middle finger, twice true size, tip to the right.
    v = kit["section"]
    o = np.array([42., 124.])

    def put(p):
        return np.array(p) * [2, -2] + o
    s.append(text(0, 80, 3.2, "Cut through the middle finger, 2 x true size", True))
    for name, grey, fill, w in (("skin", .2, .86, .2), ("form", .2, .97, .2), ("gauge", .2, .62, .2), ("nail", 0., 0., .1)):
        s += [poly(put(p), w=w, grey=grey, fill=fill) for p in v[name]]
    g = np.vstack([put(p) for p in v["gauge"]])
    n = put(v["nail"][0])
    front, rear = n[n[:, 0].argmax()], n[n[:, 0].argmin()]
    k = max((Polygon(put(p)) for p in v["skin"]), key=lambda q: q.area).intersection(LineString([(60, 121), (150, 121)]))
    wall = k.bounds[2] - .8 if not k.is_empty else 100.     # just inside the outer face of the skin
    s += [line(front[0] - .6, front[1] - 1, 84, 90, .15), text(84, 88.5, 3.0, "front edge of the nail, press last", align="c"),
          line(rear[0] + .3, rear[1], 32, 90, .15), text(30, 88.5, 3.0, "cuticle, touch down first", align="c"),
          line(g[:, 0].max() - 1.5, g[:, 1].min() + 6, 116, 103, .15), text(117, 104, 3.0, "gauge, only resting on the skin"),
          line(wall, 121, 116, 121, .15), text(117, 122, 3.0, "skin, with its knit inside"),
          line(78, 131, 116, 131, .15), text(117, 132, 3.0, "form, letters upright with the nail side up")]
    s += _steps(0, 156, [
        "1.  Glove off the robot. Slide the form in from the wrist, letters upright on the nail side, until it fills the tip.",
        "2.  Wipe the nail area with isopropyl alcohol on a lint-free cloth. Let it dry for 5 minutes. Do not touch it again.",
        "3.  Lower the gauge straight down, letters towards the knuckle. Slide it back until its front wall just touches the tip.",
        "     Let it rest. Pressing squeezes the soft skin and moves the window. P is Pearl. The other letter is the finger.",
        "4.  Peel back the liner by a third at the cuticle end. Hold the nail by both ends of its handle.",
        "5.  Bring the right edge of the handle over both notches in the gauge. Touch the cuticle end down first.",
        "6.  Pull the rest of the liner out while you stroke along the middle, cuticle to tip. Then stroke out to the sides.",
        "7.  Lift the gauge straight up. Press the front edge last, then peel the handle off, flat back on itself.",
        "8.  Leave it 24 hours on the form, at 21 to 30 °C. No heat gun, no hair dryer, no iron.",
        "9.  Draw every form out by its dowel and count them: one after the trial, five after a full set.",
        "", "Never use a gauge on the assembled hand, it can jam against the next finger. Never turn the glove inside out",
        "once the nails are on. No form or gauge may be left in the glove when it goes back on the robot."])
    return s


def page_trial(kit, stamp):
    p = kit["trial"]
    s = _head(3, "trial first", "All on scrap of the real skin: same knit, same white silicone, same surface, fully cured.", stamp)
    x, y = 0., 24.
    a, b = STRIP
    s += [text(x, y - 3, 3.2, "A  Peel strip, cut 2", True), rect(x, y, a, b, tag="strip"),
          line(x, y + 20, x + a, y + 20, .15, 0., (1.5, 1)), text(x + a / 2, y + 9, 2.7, "leave this end", align="c"),
          text(x + a / 2, y + 12.5, 2.7, "loose, hang the", align="c"), text(x + a / 2, y + 16, 2.7, "weight here", align="c"),
          text(x + a / 2, y + 60, 2.7, "film + tape", align="c"), text(x + a / 2, y + 63.5, 2.7, f"{a:.0f} x {b:.0f} mm", align="c")]
    x = 38.
    a, b = SCRAP
    mid = y + b / 2
    m, _ = _nail(kit["nails"]["middle"], (x + a / 2, mid))
    s += [text(x, y - 3, 3.2, "B  Pull strip of skin, cut 1", True), rect(x, y, a, b, w=.2, grey=.35, fill=.95, tag="scrap"), poly(m, fill=1.)]
    for k in (-1, 1):
        s.append(line(x, mid + 25 * k, x + a, mid + 25 * k, .25))
    s += [text(x + a / 2, mid - 27, 2.7, "pen line", align="c"), text(x + a / 2, mid + 29.5, 2.7, "pen line, 50 mm apart", align="c"),
          text(x + a / 2, y + 6, 2.7, "clamp", align="c"), text(x + a / 2, y + b - 4, 2.7, "hold", align="c")]
    # Pull ruler: rest and target distance between the pen lines.
    rx, top = x + a + 6, mid - 25
    far = top + p["pull_to_mm"]
    s += [line(rx, top, rx, far, .25), line(rx - 2, top, rx + 2, top, .25), line(rx - 2, top + 50, rx + 2, top + 50, .25),
          line(rx - 2, far, rx + 4, far, .4), text(rx + 3, top + 51, 2.7, "rest 50"), text(rx + 5, far + 1, 2.7, f"pull {p['pull_to_mm']:.0f}", True)]
    x = 94.
    s += [text(x, y - 3, 3.2, "C  One nail on one tip", True)]
    s += _steps(x, y + 3, ["Needs the two printed parts PM (middle form, middle gauge)", "and one skin tip made over the form, at the real wall",
                           "thickness. Use the glove maker's proof tip if there is one.", "Cut one middle nail from page 1. Follow page 2.",
                           "Look after 24 hours. Then bend and pinch the tip 100 times", "and look again."], 3.0, 4.6)
    s += [text(x, y + 38, 3.2, "How to do A and B", True)]
    s += _steps(x, y + 44, ["A  Stick 80 mm of the strip to flat skin that is glued or", "    clamped to a board. Wait 24 hours. Turn the board face",
                            "    down and hang the weight on the loose end, so the film", "    pulls straight away from the skin.",
                            "    Peel the second strip off by hand. The tape should come", "    away with the film and leave the skin clean.",
                            f"B  Stick the nail in place, wait 24 hours. Pull the pen lines", f"    from 50 to {p['pull_to_mm']:.0f} mm and let go, 100 times."], 3.0, 4.6)
    y = 148.
    s += [text(0, y, 3.2, "Write down what happens. All rows must pass before any nail goes on the glove.", True)]
    rows = [("Check", "Pass", "Result"),
            ("Page scale: both bars and the square", "100.0 and 20.0, within 0.2 mm", ""),
            ("Film + tape thickness, 10 places", "0.13 to 0.18 mm (drawing 0.16)", ""),
            ("Cut middle nail, width x length", "{} x {}, within 0.3 mm".format(*(f"{v:.1f}" for v in kit["nails"]["middle"]["flat_mm"])), ""),
            (f"A  Hold {p['weight_g']} g for 60 s on 25 mm", "peels less than 5 mm", ""),
            ("A  Which side lets go first when peeled by hand", "tape leaves the skin, not the film", ""),
            ("A  Skin after peeling", "no tear, no pulled knit, no glue left", ""),
            ("B  After 100 pulls", "no lifted edge longer than 0.5 mm", ""),
            ("C  Skin beside the nail, both sides at mid nail", "{:.1f} to {:.1f} mm".format(*p["side_range_mm"]), ""),
            ("C  Skin in front of the nail", "{:.1f} to {:.1f} mm".format(*p["front_range_mm"]), ""),
            ("C  Front edge at arm's length", "no pucker you can see", ""),
            ("C  Edges after 24 hours and after 100 bends", "no lifted edge longer than 0.5 mm", "")]
    for k, r in enumerate(rows):
        t = y + 7 + 6.6 * k
        s += [text(xx, t, 3.0, v, k == 0) for xx, v in zip((0, 82, 142), r) if v]
        s.append(line(0, t + 2, W, t + 2, .3 if k == 0 else .12, 0. if k == 0 else GREY))
    s += [text(0, y + 91, 2.8, f"{p['weight_g']} g is {p['margin']:.0f} times the largest pull we calculated for soft film. Our calculation, not a supplier rating."),
          text(0, y + 95, 2.8, "If the film side fails in A, stop. The tape's maker lists silicone, not TPU. Try another film, never another glue on the glove.")]
    return s


def page_study(kit, stamp):
    s = _head(4, "side study, painted silicone", "Not a replacement for the film nails. Flat scrap only. Do not use it on the glove.", stamp)
    m, _ = _nail(kit["nails"]["middle"], (CARD / 2, 24 + CARD / 2))
    s += [text(0, 20, 3.2, "Stencil, cut 1", True), rect(0, 24, CARD, CARD, tag="card"), poly(m, fill=.93, tag="window"),
          text(CARD / 2, 24 + CARD / 2 + 1, 2.7, "cut out", align="c"), text(CARD / 2, 29, 2.7, "polyester sheet 0.15 mm", align="c")]
    x = 62.
    s += _steps(x, 24, ["Why: silicone sticks to cured silicone, and the adhesive's maker names that pair.",
                        "So the bond is easier to believe than film on tape. The look is the open question."], 3.0, 4.6)
    for k, (a, b) in enumerate((("Skin scrap", "60 x 60 mm, flat, same skin as the glove, wiped with isopropyl alcohol"),
                                ("Stencil", "50 x 50 mm, polyester sheet 0.15 mm, window as drawn (middle nail)"),
                                ("Paint", "Smooth-On Sil-Poxy, warm white with up to 3 % Silc Pig. Works for 5 minutes"),
                                ("Wet film", "0.15 mm, set by the stencil. Aim for 0.14 mm cured"),
                                ("Cure", "24 hours at room temperature"))):
        s += [text(x, 38 + 5.2 * k, 3.0, a, True), text(x + 20, 38 + 5.2 * k, 3.0, b)]
    # Exaggerated cut, thickness 20 x.
    y = 86.
    s += [text(0, y, 3.2, "Cut through the stencil, height drawn 20 x", True),
          rect(0, y + 10, 110, 7, w=.15, grey=.2, fill=.86), rect(0, y + 7, 30, 3, w=.15, grey=.2, fill=.5), rect(80, y + 7, 30, 3, w=.15, grey=.2, fill=.5),
          rect(30, y + 7, 50, 3, w=.15, grey=.2, fill=1.), text(55, y + 14.5, 2.7, "skin scrap", align="c"),
          text(15, y + 5.8, 2.7, "stencil 0.15", align="c"), text(55, y + 5.8, 2.7, "white silicone", align="c")]
    s += _steps(0, 114, ["1.  Tape the scrap flat to glass. Lay the stencil on it and tape two opposite edges.",
                         "2.  Put a bead of tinted Sil-Poxy along one edge, outside the window.",
                         "3.  Draw a stiff card across once at about 45 degrees, resting on the stencil.",
                         "4.  Lift the stencil straight up at once. Do not touch up the edge.",
                         "5.  Make three. Cure 24 hours, then measure."])
    rows = [("Measure", "Good enough to keep studying", "1", "2", "3"),
            ("Height of the nail above the skin", "0.10 to 0.18 mm", "", "", ""),
            ("Width and length against the window", "within 0.3 mm", "", "", ""),
            ("Edge", "no thread, no run longer than 0.3 mm", "", "", ""),
            (f"100 pulls from 50 to {kit['trial']['pull_to_mm']:.0f} mm", "no crack, no lifted edge", "", "", ""),
            ("Fold the scrap flat and rub the edge 20 times", "nothing lifts", "", "", ""),
            ("Look beside a film nail, same light", "satin, not glossy or lumpy", "", "", "")]
    for k, r in enumerate(rows):
        t = 150 + 6.6 * k
        s += [text(xx, t, 3.0, v, k == 0) for xx, v in zip((0, 78, 140, 156, 172), r) if v]
        s.append(line(0, t + 2, W, t + 2, .3 if k == 0 else .12, 0. if k == 0 else GREY))
    s += [text(0, 204, 2.8, "A flat stencil will not lie on a round fingertip without gaps. If this study passes, a curved mask is a new design, not this sheet."),
          text(0, 208, 2.8, "The painted nail is softer than the drawn one and has a rounded edge. Whoever chooses it is changing the design on purpose.")]
    return s


def pages(kit):
    out = [f(kit, STAMP) for f in (page_cut, page_place, page_trial, page_study)]
    foot = f"Pearl at {kit['source']['revision'][:8]}, skin {kit['source']['neutral']['organic_skin'][:12]}, neutral pose. Calculated shape, nothing here has been cut or worn yet."
    for s in out:
        s.append(text(0, H - 2, 2.5, foot, grey=GREY))
    return out


def ticks(kit):
    """Every centre tick of page 1 as (nail, start, end)."""
    out = []
    for y in ROWS:
        for k, (d, r) in enumerate(kit["nails"].items()):
            out += [(d, np.array(a[1:3]), np.array(a[3:5])) for a in _ticks(_nail(r, (COL + PITCH * k, y))[1])]
    return out


def tagged(page):
    """Shapes the checker measures: [(tag, points, line width)]."""
    return [(p[6], p[1], p[2]) for p in page if p[0] == "poly" and p[6]]


def svg(page) -> str:
    def g(v):
        return "#%02x%02x%02x" % ((round(255 * v),) * 3)
    o = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}mm" height="{H}mm" viewBox="0 0 {W} {H}" font-family="Helvetica,Arial,sans-serif">',
         f'<rect width="{W}" height="{H}" fill="#fff"/>']
    for t, *a in page:
        if t == "text":
            x, y, size, s, bold, grey, align = a
            o.append(f'<text x="{x:.3f}" y="{y:.3f}" font-size="{size}" fill="{g(grey)}"' + (' font-weight="bold"' if bold else "")
                     + {"l": "", "c": ' text-anchor="middle"', "r": ' text-anchor="end"'}[align] + f' xml:space="preserve">{escape(s)}</text>')
        elif t == "line":
            x0, y0, x1, y1, w, grey, dash = a
            o.append(f'<line x1="{x0:.3f}" y1="{y0:.3f}" x2="{x1:.3f}" y2="{y1:.3f}" stroke="{g(grey)}" stroke-width="{w}"'
                     + (f' stroke-dasharray="{dash[0]} {dash[1]}"' if dash else "") + "/>")
        else:
            p, w, grey, fill, dash, _ = a
            o.append(_path(p, f'fill="{"none" if fill is None else g(fill)}" stroke="{g(grey)}" stroke-width="{w}"'))
    return "\n".join([*o, "</svg>", ""])


def _path(p, style):
    return f'<path d="M{" L".join(f"{x:.4f},{y:.4f}" for x, y in p)} Z" {style}/>'


def cut_svg(flats) -> str:
    """Only the five closed cut lines on a tight page, for a hobby cutter."""
    o, x = [], 5.
    high = max(np.ptp(p[:, 1]) for p in flats.values()) + 10
    for d, p in flats.items():
        q = p * [1, -1]
        q = q - q.min(0) + [x, 5]
        x = q[:, 0].max() + 5
        o.append(_path(q, f'id="{d}" fill="none" stroke="#f00" stroke-width=".1"'))
    return "\n".join([f'<svg xmlns="http://www.w3.org/2000/svg" width="{x:.3f}mm" height="{high:.3f}mm" '
                      f'viewBox="0 0 {x:.3f} {high:.3f}">', f"<title>{STAMP}</title>", *o, "</svg>", ""])


def pdf(path, drawn, paper, scale=(1., 1.)):
    """`scale` exists only so the checker can make deliberately wrong pages."""
    from reportlab.pdfgen import canvas
    mm = 72 / 25.4
    pw, ph = PAPER[paper]
    c = canvas.Canvas(str(path), pagesize=(pw * mm, ph * mm), invariant=1)
    c.setTitle("HAND20 Pearl nails, true size")
    c.setViewerPreference("PrintScaling", "None")
    for page in drawn:
        c.translate((pw - W) / 2 * mm, (ph + H) / 2 * mm)
        c.scale(mm * scale[0], mm * scale[1])
        c.setLineJoin(1)
        for t, *a in page:
            if t == "text":
                x, y, size, s, bold, grey, align = a
                c.setFillGray(grey)
                c.setFont("Helvetica-Bold" if bold else "Helvetica", size)
                {"l": c.drawString, "c": c.drawCentredString, "r": c.drawRightString}[align](x, -y, s)
                continue
            if t == "line":
                x0, y0, x1, y1, w, grey, dash = a
            else:
                p, w, grey, fill, dash, _ = a
            c.setLineWidth(w)
            c.setStrokeGray(grey)
            c.setDash(*([list(dash)] if dash else []))
            if t == "line":
                c.line(x0, -y0, x1, -y1)
            else:
                if fill is not None:
                    c.setFillGray(fill)
                q = c.beginPath()
                q.moveTo(p[0, 0], -p[0, 1])
                for x, y in p[1:]:
                    q.lineTo(x, -y)
                q.close()
                c.drawPath(q, fill=int(fill is not None))
        c.showPage()
    c.save()


