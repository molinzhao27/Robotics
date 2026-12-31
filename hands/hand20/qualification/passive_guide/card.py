"""Lay out the four-page card and write A4, US Letter and a screen proof.

    python -m qualification.passive_guide.card --kit PRINT_SET --out OUT
"""
from __future__ import annotations

import argparse
import io
import json
import re
import subprocess
import sys
import tempfile
import types
from pathlib import Path

import numpy as np
from reportlab.lib.colors import HexColor
from reportlab.lib.utils import ImageReader
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.pdfgen import canvas
from shapely.geometry import box as rect

from . import figures as G
from .source import CARD, DIGITS, HAND20, load, reconcile

PAPERS = {'A4': (210., 297.), 'Letter': (215.9, 279.4)}
LIVE = (188., 259.)                         # one layout, centred on both papers
MM, PT = 72 / 25.4, 25.4 / 72
INK, SOFT, HAIR, TEAL, RUST = '#1F2427', '#5B6366', '#C9CDCB', '#17706C', '#A5541A'
BODY, SMALL = 10.5, 9.5                     # points, nothing on the card is smaller than SMALL
FONT = {'r': 'Card-Regular', 'b': 'Card-Bold'}
NBSP = '\u00a0'
NAME = f"hand20-passive-guide-{CARD['revision']}"


# ---- type --------------------------------------------------------------------

def _brotli():
    """WOFF2 needs Brotli. Use the module, or Node's built-in decoder."""
    try:
        import brotli  # noqa: F401
        return
    except ImportError:
        pass

    js = "process.stdout.write(require('zlib').brotliDecompressSync(require('fs').readFileSync(0)))"

    class Decompressor:
        done = False

        def process(self, data, **_):
            out = subprocess.run(['node', '-e', js], input=bytes(data), capture_output=True, check=True, timeout=30).stdout
            self.done = True
            return out

        def is_finished(self):
            return self.done

        def can_accept_more_data(self):
            return not self.done
    sys.modules['brotli'] = types.SimpleNamespace(
        Decompressor=Decompressor, decompress=lambda d, **_: Decompressor().process(d), error=ValueError)


def fonts():
    """The viewer's own Instrument Sans (OFL), embedded at two weights."""
    if FONT['r'] in pdfmetrics.getRegisteredFontNames():
        return
    _brotli()
    from fontTools.ttLib import TTFont as TT
    from fontTools.varLib.instancer import instantiateVariableFont
    for key, weight in (('r', 400), ('b', 650)):
        f = TT(HAND20 / 'viewer/vendor/instrument-sans.woff2', recalcTimestamp=False)
        f.flavor = None
        axes = {a.axisTag: a.defaultValue for a in f['fvar'].axes}
        f = instantiateVariableFont(f, {**axes, 'wght': weight})
        f['name'].setName(FONT[key], 6, 3, 1, 0x409)      # one PDF name per weight
        with tempfile.NamedTemporaryFile(suffix='.ttf') as t:
            f.save(t.name)
            pdfmetrics.registerFont(TTFont(FONT[key], t.name))


class Page:
    """Millimetres from the top left of the live area."""

    def __init__(self, c, paper):
        self.c, (self.W, self.H) = c, paper
        self.x0, self.y0 = (self.W - LIVE[0]) / 2, (self.H - LIVE[1]) / 2

    def xy(self, x, y):
        return (self.x0 + x) * MM, (self.H - self.y0 - y) * MM

    def text(self, x, y, s, size=BODY, color=INK, w='r', align='l'):
        """One line, y is the baseline."""
        if size < SMALL:
            raise ValueError(f'{s!r} is too small to read')
        n = pdfmetrics.stringWidth(s, FONT[w], size) * PT
        x -= {'l': 0, 'c': n / 2, 'r': n}[align]
        if x < -.01 or x + n > LIVE[0] + .01 or not 0 <= y <= LIVE[1] + .01:
            raise ValueError(f'{s!r} runs off the page')
        self.c.setFillColor(HexColor(color))
        self.c.setFont(FONT[w], size)
        self.c.drawString(*self.xy(x, y), s)
        return n

    def para(self, x, y, width, s, size=BODY, color=INK, lead=1.27):
        """Wrapped text. **bold** is allowed. Sizes never break across lines. Returns the next free baseline."""
        s = re.sub(r'(?<=\d) (?=mm\b|g\b|h\b|min\b)', NBSP, re.sub(r'(?<=\d) (?=M3)', NBSP, s).replace('M3 × ', f'M3{NBSP}×{NBSP}'))
        words, bold = [], False
        for i, chunk in enumerate(s.split('**')):
            for j, t in enumerate(chunk.split(' ')):
                if j or not words:
                    words.append([])
                if t:
                    words[-1].append((t, 'b' if i % 2 else 'r'))
        words = [w for w in words if w]
        wide = lambda w: sum(pdfmetrics.stringWidth(t, FONT[k], size) for t, k in w) * PT
        gap, line, n = pdfmetrics.stringWidth(' ', FONT['r'], size) * PT, [], 0.
        lines = []
        for w in words:
            if line and n + gap + wide(w) > width:
                lines.append(line)
                line, n = [], 0.
            n += (gap if line else 0) + wide(w)
            line.append(w)
        for line in (*lines, line):
            at = x
            for w in line:
                for t, k in w:
                    at += self.text(at, y, t, size, color, k)
                at += gap
            y += size * lead * PT
        return y

    def line(self, pts, color=INK, width=.25, dash=None):
        p = self.c.beginPath()
        p.moveTo(*self.xy(*pts[0]))
        for q in pts[1:]:
            p.lineTo(*self.xy(*q))
        self.c.setStrokeColor(HexColor(color))
        self.c.setLineWidth(width * MM)
        self.c.setDash(*(dash or ([], 0)))
        self.c.drawPath(p)
        self.c.setDash([], 0)

    def dot(self, x, y, r=.7, color=INK):
        self.c.setFillColor(HexColor(color))
        self.c.circle(*self.xy(x, y), r * MM, stroke=0, fill=1)

    def lead(self, p, q, s, align='l', color=INK, w='b', size=BODY, sub=None):
        """Leader from a point on the drawing to a label."""
        self.line([p, q])
        self.dot(*p)
        x = q[0] + (1.2 if align == 'l' else -1.2 if align == 'r' else 0)
        self.text(x, q[1] + 1.3, s, size, color, w, align)
        if sub:
            self.text(x, q[1] + 5.4, sub, SMALL, SOFT, 'r', align)

    def badge(self, x, y, n, r=3.1, color=INK):
        self.dot(x, y, r, color)
        self.c.setFillColor(HexColor('#FFFFFF'))
        self.c.setFont(FONT['b'], 11.5)
        X, Y_ = self.xy(x, y)
        self.c.drawCentredString(X, Y_ - 4, str(n))

    def shot(self, x, y, shot):
        """Place a render at its exact scale. Returns a model point -> page function."""
        im = shot.draw()
        w, h = shot.size
        if x < -.01 or y < -.01 or x + w > LIVE[0] + .5 or y + h > LIVE[1] + .01:
            raise ValueError(f'picture {w:.1f} x {h:.1f} at {x:.1f}, {y:.1f} runs off the page')
        buf = io.BytesIO()
        im.save(buf, 'PNG')
        buf.seek(0)
        X, Y_ = self.xy(x, y + h)
        self.c.drawImage(ImageReader(buf), X, Y_, w * MM, h * MM, mask='auto')
        return lambda p: tuple(np.add(shot.at(p), (x, y)))

    def poly(self, geom, color, place, width=.18):
        for g in getattr(geom, 'geoms', [geom]):
            if g.is_empty:
                continue
            p = self.c.beginPath()
            for ring in (g.exterior, *g.interiors):
                q = [self.xy(*place(*v[:2])) for v in ring.coords]
                p.moveTo(*q[0])
                for v in q[1:]:
                    p.lineTo(*v)
                p.close()
            self.c.setFillColor(HexColor(color))
            self.c.setStrokeColor(HexColor(INK))
            self.c.setLineWidth(width * MM)
            self.c.drawPath(p, fill=1, stroke=1, fillMode=0)

    def head(self, title, sheet):
        self.text(0, 3.6, 'HAND20   /   R120 L8    ·    Passive fit hand', SMALL, TEAL, 'b')
        self.text(LIVE[0], 3.6, f'Sheet {sheet} of 4', SMALL, SOFT, 'r', 'r')
        self.text(0, 14.6, title, 27, INK, 'b')

    def ring(self, x, y, r, color=INK, width=.25, fill=None):
        self.c.setStrokeColor(HexColor(color))
        self.c.setLineWidth(width * MM)
        if fill:
            self.c.setFillColor(HexColor(fill))
        self.c.circle(*self.xy(x, y), r * MM, stroke=1, fill=int(bool(fill)))

    def rule(self, y, x0=0., x1=LIVE[0]):
        self.line([(x0, y), (x1, y)], HAIR, .3)


# ---- page 1 ------------------------------------------------------------------

def page_print(p: Page, parts):
    k, hw, pr = CARD, CARD['hardware'], CARD['printed']
    p.head('Print it and sort the parts', 1)
    p.para(0, 21.6, LIVE[0], 'Check shape and reach on the unpowered right hand. '
           '**R120 L8** has a physical thumb roll of −120° and an 8° lift. Use only the full-length set.')

    # Map of the whole hand
    s, at = G.hand_map(parts, .42)
    f = p.shot(7, 30.8, s)
    for d in DIGITS:
        x, y = f(at[f'passive_{d}_tip'])
        p.text(x, y - {'index': 8.6, 'middle': 9, 'ring': 8.6, 'little': 7.8, 'thumb': 9.6}[d], d.capitalize(), BODY, TEAL, 'b', 'c')
    for d in DIGITS:
        for i, part in enumerate(G.LINKS[d], 1):
            x, y = f(at[f'{d}_{part}'])
            if d == 'thumb':
                p.lead((x, y), (x - 10, y + 9), f'T{i}', 'r')
            else:
                p.text(x, y + (1.5 if i > 1 else 3.6), f'{d[0].upper()}{i}', SMALL, INK, 'b', 'c')
    p.para(0, 123.1, 33, '**T2** takes T1 at the square end. See sheet 3.')
    x, y = f(at['palm'])
    p.text(x + 1, y + 6, 'Palm', BODY, INK, 'b', 'c')
    p.text(x + 1, y + 10.4, 'back of hand', SMALL, INK, 'r', 'c')
    for n, a in (('distal', 'Upper wrist half'), ('proximal', 'Lower wrist half')):
        q = f(at[f'true_cuff_wrist_{n}'] - np.array([27, 0, 0]))
        p.lead(q, (q[0] - 7, q[1]), a, 'r')
    p.c.setFillColor(HexColor(G.NEW))
    p.c.rect(*p.xy(0, 38.8), 4 * MM, 4 * MM, stroke=0, fill=1)
    p.text(5.6, 38, 'Changed parts', BODY, INK, 'b')
    p.para(0, 43.2, 44, 'T2 and the sculpted thumb tip.')
    p.para(0, 54.8, 47, '**Replace** Plate 4 and the five-tip plate. Keep the mock212 palm.', color=RUST)

    # Shopping list and print order
    x, y, w = 110, 33.8, LIVE[0] - 110
    p.text(x, y, 'You need', 15, INK, 'b')
    rows = ((pr['hand'], 'printed PETG parts', f"{pr['palm']} palm, {pr['links']} links, {pr['swept_tips']} tips, {pr['wrist_halves']} wrist halves"),
            (hw['M3x18']['hand'], 'M3 × 18 socket screws', f"{hw['M3x18']['hinges']} finger and thumb bends, {hw['M3x18']['wrist']} wrist"),
            (hw['M3x14']['hand'], 'M3 × 14 socket screws', 'one where each digit meets the palm'),
            (hw['washer']['hand'], 'small M3 washers, 6 mm wide', 'DIN 433 or ISO 7092, bend joints only'),
            (hw['M3_locknut']['hand'], 'M3 nylon locknuts', 'DIN 985, one for every screw'),
            (1, '2.5 mm hex key', 'fits every screw. Have calipers too.'))
    y += 7.6
    for n, a, b in rows:
        p.text(x + 10, y + .6, str(n), 17, TEAL, 'b', 'r')
        p.text(x + 13, y - .8, a, BODY + .5, INK, 'b')
        p.text(x + 13, y + 3.4, b, SMALL, SOFT)
        y += 9.
    y = p.para(x, y + .2, w, '**Buy enough for one trial joint first.** Get the rest, then spares, once sheet 2 works.', color=RUST)
    y += 3.4
    p.text(x, y, 'Print in this order', 15, INK, 'b')
    y += 7.2
    for n, a, b in ((1, 'Gauge and link I3', 'Plate 0. Keep I3 for the hand.'),
                    (2, 'Five full-length tips', 'R120 L8 full x5. Try I3 on sheet 2.'),
                    (3, 'Palm and the other 14 links', 'Palm, plates 2 and 3, then R120 L8 plate 4.'),
                    (4, 'Two wrist halves', 'Use the split wrist pair. See sheet 4.')):
        p.badge(x + 3.1, y + .5, n)
        p.text(x + 9, y, a, BODY + .5, INK, 'b')
        p.text(x + 9, y + 4.2, b, SMALL, SOFT)
        y += 9.2
    p.para(x, y + .2, w, '**Label tips on the bed** in the order below. Use 100 % scale.')

    # Hardware at full size
    top = 164.
    p.rule(top - 5)
    p.text(0, top + 1.8, 'Check parts at full size', 15, INK, 'b')
    p.para(0, top + 8, 72, 'Print this page at 100 %. Lay each piece on its picture. Screw length is measured **under the head**. Finger tips have no letters. The tip plate holds index, middle, ring, little, thumb from left to right.')
    bar = top + 35.
    p.line([(0, bar), (50, bar)], INK, .4)
    for a in (0, 50):
        p.line([(a, bar - 1.4), (a, bar + 1.4)], INK, .4)
    p.text(0, bar + 5.8, 'This line must measure 50 mm.', SMALL, SOFT)
    full, low = G.full_size(parts), top + 17
    x = 75.
    for key, name, use in (('M3x18', 'M3 × 18', 'bends, wrist'), ('M3x14', 'M3 × 14', 'digit to palm')):
        lo, hi = full[key].bounds()
        f = p.shot(x, low - (hi[1] - lo[1]) / 2 - 1, full[key])
        n = int(name[-2:])
        x1 = x + 1 + hi[0] - lo[0]
        for a in (x1 - n, x1):
            p.line([(a, low - 6.6), (a, low - 3.4)], TEAL, .25)
        p.line([(x1 - n, low - 5), (x1, low - 5)], TEAL, .25)
        p.text(x1 - n / 2, low - 7.4, f'{n} mm', SMALL, TEAL, 'b', 'c')
        for i, t in enumerate((name, use)):
            p.text(x + 1, low + 8.6 + i * 4.3, t, BODY if not i else SMALL, INK if not i else SOFT, 'r' if i else 'b')
        x += 28 if n == 18 else 26
    full['nut'].draw()
    w_, h_ = full['nut'].size
    p.shot(x + 4 - w_ / 2, low - h_ / 2, full['nut'])
    for i, t in enumerate(('Locknut', 'every screw')):
        p.text(x, low + 8.6 + i * 4.3, t, BODY if not i else SMALL, INK if not i else SOFT, 'r' if i else 'b')
    x += 23.5
    d_in, d_out, _ = hw['washer']['drawn_mm']
    for i, (d, t, use, color) in enumerate(((d_out, '6 mm', ('Right', 'bends only'), G.WASHER), (7., '7 mm', ('Wrong', 'too wide'), '#FFFFFF'))):
        cx = x + 4 + i * 20
        p.ring(cx, low, d / 2, INK, .2, color)
        p.ring(cx, low, d_in / 2, INK, .2, '#FFFFFF')
        if i:
            p.line([(cx - 4.4, low + 4.4), (cx + 4.4, low - 4.4)], RUST, .7)
        p.text(cx, low - 7.4, t, SMALL, RUST if i else TEAL, 'b', 'c')
        p.text(cx - 4, low + 8.6, use[0], BODY, RUST if i else INK, 'b')
        p.text(cx - 4, low + 12.9, use[1], SMALL, SOFT)
    p.para(76, top + 35.6, 112, f"**M3 × 12 is only for the optional desk stand.** It takes {hw['stand_only']['M3x12']}, plus {hw['stand_only']['M3_locknut']} more locknuts. Keep these separate from hand screws. Use full-thread socket heads for all joints.")

    # Gauge key and full-size tip key
    top = 214.
    p.rule(top - 1.4)
    p.text(0, top + 4.8, 'Read the gauge', 15, INK, 'b')
    s = G.gauge()
    f = p.shot(0, top + 6.2, s)
    # Preserve crisp, exact-size slot edges on both paper formats. Project
    # the eight actual top-front vertices, without raster contour dilation.
    vertices = s.items[0][0]
    edge = np.isclose(vertices[:, 2], vertices[:, 2].max()) & np.isclose(vertices[:, 1], vertices[:, 1].min())
    ends = sorted(vertices[edge].tolist())
    if len(ends) != 8:
        raise ValueError('check the gauge slot layout')
    for x, y, z in ends:
        p.line([f((x, y, z)), f((x, y, 11.))], INK, .22)
    for i, w in enumerate(('6.6', '6.8', '7.0')):
        X, Y_ = f((21 * (i - 1), -6, 15.2))
        p.text(X, Y_, w, SMALL, TEAL if i == 1 else SOFT, 'b' if i == 1 else 'r', 'c')
    X, Y_ = f((-28.6, -6, 15.2))
    p.text(X, Y_, 'Dot', SMALL, INK, 'r', 'c')
    for dx, t in ((-10.5, 'nut 5.7'), (10.5, 'hole 3.4')):
        X, Y_ = f((dx, -6, 4.2))
        p.text(X, Y_, t, SMALL, TEAL, 'b', 'c')
    p.para(0, LIVE[1] - 9.8, 73, 'Try a tip’s tongue, a nut and a screw. The **middle** size should fit. **Only the right one fits? Pause.** Try the washer in I3, not here.')
    x = 75.4
    for d, s in G.tip_row(parts).items():
        w, h = np.ptp(s.bounds(), axis=0) + 2
        p.shot(x, LIVE[1] - 9.4 - h + 1, s)
        p.text(x + w / 2, LIVE[1] - 4.6, d.capitalize(), BODY, INK, 'b', 'c')
        p.text(x + w / 2, LIVE[1] - .4, f"{k['tip_length_mm'][d]:.1f} mm", SMALL, SOFT, 'r', 'c')
        x += w + 2.


# ---- page 2 ------------------------------------------------------------------

CUT = {'index_3_middle': G.OLD, 'passive_index_tip': G.NEW, 'index_dip_screw_nut': G.NUT,
       'index_dip_screw_washer': G.WASHER, 'index_dip_screw_bolt': G.STEEL}


def cut_view(p: Page, cut, window, scale, x, y, width=.2):
    """Part of the joint cut. Window is model (x0, x1, y0, y1). Returns the model -> page function."""
    place = lambda a, b: (x + (a - window[0]) * scale, y + (window[3] - b) * scale)
    clip = rect(window[0], window[2], window[1], window[3])
    for n, color in CUT.items():
        for g in cut[n]:
            p.poly(g.intersection(clip), color, place, width)
    return place


def page_joint(p: Page, parts):
    k = CARD['tail_limit_mm']
    p.head('Try one joint, then build', 2)
    p.para(0, 21.6, LIVE[0], 'Start with link I3, the full-length index tip, one M3 × 18, one small washer and one locknut. Work by hand with light force.')

    # One joint, cut open
    s = 3.5
    at = cut_view(p, G.joint_cut(parts), (-11.4, 11.4, -9.6, 9.8), s, 4, 40)
    for q, end, name, align in (((-9.4, 1.6), (-9.4, 12.6), 'Screw head', 'l'), ((-6.85, 2.6), (-4.4, 11.1), 'Washer', 'l'), ((7.6, 2.3), (7.6, 12.6), 'Locknut', 'r')):
        p.line([at(*q), at(*end)])
        p.dot(*at(*q))
        X, Y_ = at(*end)
        p.text(X + (1.2 if align == 'l' else -1.2), Y_ + 1.2, name, BODY, RUST if name == 'Washer' else INK, 'b', align)
    p.text(*at(0, -8.7), 'Link I3', BODY, INK, 'b', 'c')
    p.text(*at(0, 6), 'Index tip', BODY, '#FFFFFF', 'b', 'c')
    p.text(at(-11.2, 0)[0], 112.6, 'Round side', SMALL, SOFT)
    p.text(at(11.2, 0)[0], 112.6, 'Six-sided side', SMALL, SOFT, 'r', 'r')
    x, w, y = 99, LIVE[0] - 99, 32.4
    for n, a, b in (
            (1, 'Drop in the washer', 'It must fall freely into the **round hole in I3** and lie flat. The gauge has no washer seat, so do not test it there. Never put it under the nut.'),
            (2, 'Seat the nut', 'Push it right into its pocket, **nylon side out**.'),
            (3, 'Turn in the screw', 'The head must sit flat. Its rounded neck can catch the washer’s rim. If the head tilts, stop.'),
            (4, 'Feel the nylon', 'The nut should drag steadily, and the screw must pass all the way through the nylon ring.'),
            (5, 'Snug it by hand', 'The link should hold its own weight and still turn by hand. More can crack the fork.'),
            (6, 'Measure, then move', 'Check the screw end as shown below. Bend it slowly. Stop if it binds.')):
        p.badge(x + 3.1, y - 1.4, n)
        p.text(x + 9, y, a, 12.5, INK, 'b')
        y = p.para(x + 9, y + 4.8, w - 9, b) + 1.6

    # The screw end against the outer wall
    top = 131.5
    p.rule(top - 4.6)
    p.text(0, top + 2, 'How far may the screw end stick out', 15, INK, 'b')
    s, win = 5., (5.4, 12.6, -5.0, 1.4)
    for i, (slide, name, sub, color) in enumerate((
            (0., f"{-k['nominal']:.2f} mm below", 'as drawn', INK),
            (-k['nominal'], 'Flush or below', 'under a glove or sleeve', RUST),
            (k['bare_joint'] - k['nominal'], f"{k['bare_joint']:.2f} mm out at most", 'bare joint only', RUST))):
        x = i * 42.5
        at = cut_view(p, G.joint_cut(parts, slide), win, s, x, top + 6.2, .22)
        a, b = at(11.2, win[3]), at(11.2, win[2])
        p.line([(a[0], a[1] - 1), (b[0], b[1] + 1)], RUST, .3, ([2, 1.6], 0))
        p.text(x, top + 45.4, name, BODY, color, 'b')
        p.text(x, top + 49.6, sub, SMALL, SOFT)
    x = 130.
    y = p.para(x, top + 8.6, LIVE[0] - x, 'Rest the calipers on the outer wall, **dashed here**, and measure the end of every bend screw before you move it.')
    y = p.para(x, y + 1.2, LIVE[0] - x, '**Too far out?** Swap in a screw that measures shorter. No tape over the end, and no cutting it down.')
    p.para(x, y + 1.2, LIVE[0] - x, 'Even small size errors add up, so a washer alone does not prove it fits.', color=SOFT, size=SMALL)

    # Build order
    top = 193.
    p.rule(top - 5.2)
    p.text(0, top + 1.6, 'Then build in this order', 15, INK, 'b')
    p.badge(3.1, top + 8.4, 1)
    p.text(9, top + 9.8, 'Finish all five digits off the palm', 12.5, INK, 'b')
    s, at = G.hinge(parts, .66)
    f = p.shot(0, top + 12, s)
    for key, name, dx, dy in (('screw', 'M3 × 18', 3.6, -.4), ('washer', 'Washer', 4.4, 1.4), ('nut', 'Locknut', 4, 1.2)):
        q = f(at[key])
        p.text(q[0] + dx, q[1] + dy, name, BODY, RUST if key == 'washer' else INK, 'b')
    p.para(56, top + 16.4, 34, 'Three bends in each digit, 15 in all. Every one gets a washer under the head.')
    p.para(0, top + 50.6, 88, 'See sheet 3 for T2. Fit the hinges first. Once mounted, the digits block some screws.')

    x = 98
    p.badge(x + 3.1, top + 8.4, 2)
    p.text(x + 9, top + 9.8, 'Join each digit to the palm', 12.5, INK, 'b')
    s, at = G.pivot(parts, .48)
    f = p.shot(x, top + 12, s)
    q = f(at['screw'])
    p.text(q[0] - 5.2, q[1] + .6, 'M3 × 14', BODY, INK, 'b', 'r')
    q = f(at['nut'])
    p.text(q[0] + 3.4, q[1] + 1, 'Locknut', BODY, INK, 'b')
    p.para(149, top + 16.4, 39, 'Bring it in **from the palm side** so its peg enters the groove. Nut goes in from the palm side, screw from the back. **No washer.**')
    p.badge(x + 3.1, top + 49.2, 3)
    p.text(x + 9, top + 50.6, 'Fit the wrist last', 12.5, INK, 'b')
    p.para(x + 9, top + 55.4, 81, 'Two M3 × 18, no washers. See sheet 4.')
    p.para(0, LIVE[1] - 5, LIVE[0], '**Washer will not drop in or lie flat?** Stop. Check the screw fillet, washer size and print fit before continuing. Do not drill the pocket or omit the washer.', color=RUST)



def page_thumb(p: Page, parts):
    p.head('Build the lifted thumb', 3)
    p.para(0, 21.6, LIVE[0], 'Lay the links out in order. **T2 is the cross with two forks.** Its bend and twist are built in. '
           'Keep the fork ends at their printed angles and line up one axle at a time.')
    s, centres = G.thumb_chain(parts)
    s.draw()
    f = p.shot((LIVE[0] - s.size[0]) / 2, 40, s)
    for point, label in zip(centres, ('T1   Base', 'T2   Cross', 'T3   Link', 'Sculpted tip')):
        x, y = f(point)
        p.line([(x, y), (x, 37.5)])
        p.dot(x, y)
        p.text(x, 35.5, label, BODY, INK, 'b', 'c')
    p.para(0, 82, LIVE[0], '**Start at the tip.** Seat its tongue in T3. Install one M3 × 18, a washer under the head and a locknut. '
           'The full tip is 34.446 mm long in CAD. Its axle sits 28.396 mm from the nose.')
    p.rule(92)
    p.text(0, 100, 'Turn T2 to see each axle', 16, INK, 'b')
    p.para(0, 106, LIVE[0], 'Both views show T2 with the tongues removed. Fit one small washer, shown in red, in each round recess.')
    for i, (joint, title, text) in enumerate((
            ('thumb_mcp', 'Fit T3 at the inclined end', 'Slide T3 into the rolled fork. Seat the washer flat and insert the nut on the opposite side.'),
            ('thumb_cmc', 'Fit T1 at the square end', 'Use the two ears that stood on the bed. Check the slot roof for strands before seating the T1 tongue.'))):
        x = i * 98.
        p.badge(x + 3.1, 113.6, i + 1)
        p.text(x + 9, 115, title, 12.5, INK, 'b')
        s = G.fork(parts, joint)
        s.draw()
        p.shot(x + (89 - s.size[0]) / 2, 118, s)
        p.para(x, 184.5, 89, text)
    p.rule(198)
    s = G.thumb_palm(parts)
    s.draw()
    p.shot(0, 202, s)
    x, w = 95, 93
    p.text(x, 207, 'Follow the tilted palm seat', 14, INK, 'b')
    y = p.para(x, 213, w, 'Fit the nut into T1. Slide the straight chain onto the palm from below, along the inclined pivot. '
               'Drive one **M3 × 14 from the back**, without a washer.')
    p.para(x, y + 2, w, 'Check all three screw tails. **Stop at first touch.** With the fingers straight, the thumb can meet the index before the T2 stop.', color=RUST)
    p.para(0, 258, LIVE[0], '**Passive hand only. Move the thumb first**, then curl the fingers. Never use this sequence for motor control.', color=TEAL)


def page_wrist(p: Page, parts):
    p.head('Fit the wrist and cuff ring', 4)
    p.para(0, 21.6, LIVE[0], 'The wrist splits in two to trap a glove’s cuff ring and let it go again. No ring yet? Build the wrist without it.')

    s, at = G.stack(parts, .84)
    f = p.shot(21.5, 28, s)
    for key, label in (('L_palm', 'Palm'), ('L_upper', 'Upper half'), ('L_ring', 'Cuff ring'), ('L_lower', 'Lower half')):
        q = f(at[key])
        p.lead(q, (21.5, q[1]), label, 'r')
    for key in ('key_upper', 'key_lower'):
        x, y = f(at[key])
        p.lead((x, y), (80, y - 6), 'Key slot')
    for key, n, dx, dy in (('nut_mid', 1, 0, 0), ('ring', 2, 0, 0), ('boss', 3, 0, 0), ('screw_mid', 4, 0, 5)):
        x, y = f(at[key])
        p.badge(x + dx, y + dy, n)

    x, w, y = 99, LIVE[0] - 99, 31.6
    for n, a, b in (
            (1, 'Nuts', 'Push two locknuts into the square slots on the palm side, nylon side toward the fingers.'),
            (2, 'Key', 'Slide the ring onto the upper half from the wrist side. Its one key fits the slot on the **thumb side**.'),
            (3, 'Bead', 'Bring the lower half up, **TC-P** facing the back of the hand. Its raised boss enters the pocket and holds the ring’s bead in the groove.'),
            (4, 'Screws', 'Hold the stack to the palm. Drive two M3 × 18 from the wrist end, **no washers**, a little each in turn. The heads are 18 mm deep, so use the key’s long arm.'),
            (5, 'Stop', 'Stop when the split line closes all round. The ring keeps a little play. To take it off, undo only these two screws.')):
        p.badge(x + 3.1, y - 1.4, n)
        p.text(x + 9, y, a, 13, INK, 'b')
        y = p.para(x + 9, y + 5, w - 9, b) + .8

    p.para(x, y + 1., w, '**Optional stand.** Seat four extra nuts in the lower half, nylon side up. Use four M3 × 12 screws from below. These screws are for the stand only.')

    # True section and two enlargements, all seen from the palm side
    top = 155.
    p.rule(top - 4.6)
    p.text(0, top + 1.6, 'Inside the closed wrist', 15, INK, 'b')
    cut = G.section(parts)
    color = lambda n: (G.PALM if n == 'palm' else G.CUFF if 'cuff_tongue' in n else G.NEW if 'true_cuff' in n
                       else G.NUT if n.endswith('nut') else G.STEEL)
    order = sorted((n for n in cut if n != 'stand'), key=lambda n: ('wrist_screw' in n, n.endswith('nut')))

    def draw(window, scale, x, y, width=.18):
        """Window is model (x0, x1, y0, y1). Mirrored so the thumb is on the right."""
        place = lambda a, b: (x + (window[1] - a) * scale, y + (window[3] - b) * scale)
        clip = rect(window[0], window[2], window[1], window[3])
        for n in order:
            for g in cut[n]:
                p.poly(g.intersection(clip), color(n), place, width)
        return place

    full = draw((-32, 32, -25, 15.5), 1.14, 0, top + 6)
    p.text(*full(0, 6.4), 'Palm', BODY, INK, 'b', 'c')
    p.text(*full(0, .6), 'Upper half', SMALL, '#FFFFFF', 'b', 'c')
    p.text(*full(0, -15), 'Lower half', BODY, '#FFFFFF', 'b', 'c')
    p.text(full(30, 0)[0], top + 56.2, 'Little-finger side', SMALL, SOFT)
    p.text(full(-30, 0)[0], top + 56.2, 'Thumb side', SMALL, SOFT, 'r', 'r')
    for x, window, name, sub in ((92, (22.5, 30, -5.6, 1.4), 'Bead in its groove', 'little-finger side'),
                                 (143, (-30, -22.5, -5.6, 1.4), 'Key in its slot', 'thumb side only')):
        at_ = draw(window, 5.8, x, top + 6, .25)
        p.text(x, top + 51.8, name, BODY + .5, INK, 'b')
        p.text(x, top + 56.1, sub, SMALL, SOFT)
        a = window[0] if window[0] > 0 else window[1]
        X, Y_ = at_(a, -2.6)
        side = 'r' if a > 0 else 'l'
        p.text(X + (-1.6 if a > 0 else 1.6), Y_ + 4.4, 'Split line', SMALL, '#FFFFFF', 'b', side)

    # Three plain columns of advice
    top = 220.5
    p.rule(top - 4.4)
    for x, title, text in (
            (0, 'Keep these clean', 'Clear brim and strings from the split faces, boss, pocket, bead groove, key slots and joints. Leave the moving gaps free of glue, paint and tape.'),
            (64, 'Pose by hand', '**Move the thumb first.** Curl the fingers next. **Stop at first touch.** The Round OK viewer pose overlaps the rigid tips. Never force it.'),
            (128, 'What this cannot tell you', '**Glove fit,** strength, grip or motor motion. Use this guide only for the passive hand. Check the actual printed fit. The instructions cover manual movement only.')):
        p.text(x, top + 2.6, title, 13, INK, 'b')
        p.para(x, top + 8.4, 59, text)
    p.para(0, LIVE[1] - .4, LIVE[0], '**Stiff cuff ring?** Fit it from the wrist end. Its 55 mm opening will not pass over the 93 mm palm.', color=RUST)


# ---- output ------------------------------------------------------------------

def write(kit: Path, out: Path):
    parts = load(kit)
    counts = reconcile(parts)
    fonts()
    out.mkdir(parents=True, exist_ok=True)
    for name, paper in PAPERS.items():
        path = out / f'{NAME}-{name}.pdf'
        c = canvas.Canvas(str(path), pagesize=(paper[0] * MM, paper[1] * MM), invariant=1, pageCompression=1, initialFontName=FONT['r'])
        c.setTitle('HAND20 R120 L8 passive fit hand, assembly card')
        c.setAuthor('HAND20')
        for draw in (page_print, page_joint, page_thumb, page_wrist):
            draw(Page(c, paper), parts)
            c.showPage()
        c.save()
        print(path.name)
    proof(out / f'{NAME}-A4.pdf', out / f'{NAME}-proof.png')
    return counts


def proof(pdf: Path, png: Path, dpi=90):
    """Every real PDF page side by side."""
    import pymupdf
    from PIL import Image
    pages = []
    for page in pymupdf.open(pdf):
        q = page.get_pixmap(dpi=dpi)
        pages.append(Image.frombytes('RGB', (q.width, q.height), q.samples))
    gap = 36
    im = Image.new('RGB', (sum(i.width for i in pages) + gap * (len(pages) + 1), pages[0].height + 2 * gap), '#D9DCDB')
    x = gap
    for i in pages:
        im.paste(i, (x, gap))
        x += i.width + gap
    im.save(png, optimize=True)
    print(png.name, im.size)


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--kit', type=Path, required=True, help='R120 L8 unpowered kit export')
    ap.add_argument('--out', type=Path, required=True)
    a = ap.parse_args()
    print(json.dumps(write(a.kit.resolve(), a.out.resolve()), indent=1))
