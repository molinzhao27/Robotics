"""Draw the kit at 1:1: one SVG with every piece, and page-size PDFs with every piece whole.

A DXF holds the same pieces for a cutting table. All come from the same list of shapes in mm with Y up.
Every page, the SVG and the DXF carry the kit number, so sheets of two kits cannot be mixed unseen.
No piece is split over two sheets, so nothing has to be taped or lined up.

Black is only for cutting. Marks, gauges, arrows and the scale square are green.
"""
from __future__ import annotations

from pathlib import Path

import numpy as np
from shapely import LinearRing, LineString, Point, Polygon, box
from shapely.affinity import rotate, translate
from shapely.ops import nearest_points, unary_union

MM_TO_PT = 72 / 25.4
PAPER_SIZES_MM = {'a4': (210., 297.), 'letter': (215.9, 279.4)}
MARGIN, HEAD, FOOT = 6.6, 11., 9.                # printers need 6.35 mm; the rest is for pen width
GREEN = '#0B7A5B'
PEN = dict(cut=('#000000', .35, ()), stitch=('#1F5FA8', .22, (2., 1.)), nail=('#B0308A', .22, ()), bond=('#C4561F', .3, (3., 1.5)),
           cord=('#1F5FA8', .3, (3., 1.5)), dot=('#8A8A8A', .1, ()), off=('#C00000', .25, ()), mark=(GREEN, .25, (.9, .5)), grain=(GREEN, .3, ()),
           gauge=(GREEN, .3, ()), scale=(GREEN, .25, ()), relief=('#000000', .3, ()), point=(GREEN, .3, ()))
GROUPS = (('BACK',), ('PALM',), 'strips', ('SKIRT_BACK', 'SKIRT_PALM', 'FIT_COUPON'))
CROSS = MARGIN + 2.2             # corner crosses: their centre from each edge of the paper
LAYERS = dict(cut='CUT', relief='RELIEF', stitch='STITCH', nail='NAIL', bond='BOND', cord='CORD', dot='GRIP_DOTS', off='GRIP_DOTS_LEFT_OFF', mark='MARKS', grain='GRAIN',
              gauge='GAUGE', scale='SCALE', point='POINTS')
TICK = 1.5                       # a match mark ends this far inside the stitch line


def _label_box(q, size, text, turn=0.):
    """Room a centred label takes. The factor is wide enough for capitals in Helvetica."""
    w, h = size * 1.38 * (.72 if text.isalpha() and text.isupper() else .62) * len(text) / 2, size
    c, s = np.cos(np.radians(turn)), np.sin(np.radians(turn))
    P = np.array([[-w, -.25 * h], [w, -.25 * h], [w, 1.15 * h], [-w, 1.15 * h]]) @ np.array([[c, s], [-s, c]])
    return Polygon(P + q)


def _find(shape, inside, taken, reach, step=.8, anchor=None):
    """Smallest move of `shape` that keeps it inside the piece and off everything drawn so far.

    With an `anchor` it also stays in plain sight of that point, so a label never lands on the next finger.
    """
    room = None
    if anchor is not None:
        room = inside.buffer(.3)                                 # less than half of any finger slit
        anchor = nearest_points(inside, Point(anchor))[0].coords[0]
    middle = np.array(shape.centroid.coords[0])
    r = np.arange(0, reach + step, step)
    for d in r:
        n = max(int(2 * np.pi * d / step), 1)
        for t in np.linspace(0, 2 * np.pi, min(n, 40), endpoint=False):
            m = np.array([d * np.cos(t), d * np.sin(t)])
            q = translate(shape, *m)
            if inside.contains(q) and not taken.intersects(q) and (room is None or room.contains(LineString([anchor, middle + m]))):
                return m
    return None


def _shapes(piece):
    """Everything drawn for one piece, in its own coordinates. Labels move to free places."""
    out = [('line', piece.cut, True, 'cut')]
    ring = Polygon(piece.cut)
    inside = ring.buffer(-.5)
    busy = [Polygon(q).buffer(.3) for _, q in piece.holes]
    if piece.edges:
        out.append(('line', piece.outline, True, 'stitch'))
        inside = Polygon(piece.outline).buffer(-.5)
    for q, r, keep in piece.dots:
        busy.append(_pt(q).buffer(r + .4))
        if keep:
            out.append(('circle', q, r, 'dot'))
        else:
            out += [('line', q + np.array([[-1., -1.], [1., 1.]]) * .8, False, 'off'), ('line', q + np.array([[-1., 1.], [1., -1.]]) * .8, False, 'off')]
    ticks = []
    for name, q, n, _ in piece.marks:
        k = 0.
        while k < 7. and ring.contains(_pt(q - n * (k + .25))):
            k += .25
        ticks.append(np.array([q - n * k, q + n * TICK]))
        out.append(('line', ticks[-1], False, 'mark'))
    busy += [LineString(t).buffer(.35) for t in ticks]
    for kind, pts in piece.relief:                           # cut lines, each with a green dot where to stop
        out += [('line', pts, False, 'relief'), ('circle', pts[1], .35, 'point')]
        busy.append(LineString(pts).buffer(.4))
    for label, kind, q, _ in piece.points:
        if kind == 'switch':
            out.append(('line', q + np.array([[1.2, 0.], [0., 1.2], [-1.2, 0.], [0., -1.2]]), True, 'point'))
        elif kind == 'stop':
            t = np.array(LinearRing(piece.outline).interpolate(LinearRing(piece.outline).project(Point(q)) + 1.).coords[0]) - q
            t = np.array([-t[1], t[0]]) / np.linalg.norm(t)
            out.append(('line', np.array([q, q + 5. * t]), False, 'point'))
            busy.append(LineString([q, q + 5. * t]).buffer(.5))
        else:
            out.append(('circle', q, .9, 'point'))
        busy.append(Point(q).buffer(1.3))
    for kind, pts, text in piece.lines:
        out.append(('line', pts, kind == 'nail', kind))
        busy.append((LinearRing(pts) if kind == 'nail' else LineString(pts)).buffer(.35))
    taken = unary_union(busy)

    def put(text, q, size, turn, color, reach, anchor=None):
        nonlocal taken
        for z in (size, size * .9, size * .8, size * .7, size * .6):
            b = _label_box(q, z, text, turn)
            m = _find(b, inside, taken, reach, anchor=anchor)
            if m is not None:
                taken = taken.union(translate(b, *m).buffer(.25))
                out.append(('text', q + m, z, text, turn, color))
                return
        raise ValueError(f'No free place for the label "{text}" on {piece.name}')

    for name, q, n, _ in piece.marks:
        put(name, q + n * 4.2 - [0, .6], 1.6, 0., '#000000', 12., q + n * .6)
    middle = np.array(ring.representative_point().coords[0])
    for label, kind, q, _ in piece.points:                   # strips are small: their corners carry the circle, the seam mark beside it the name
        if kind in ('switch', 'stop') or piece.name in ('BACK', 'PALM'):
            put(label, q + (middle - q) / max(np.linalg.norm(middle - q), 1.) * 3.5 - [0, .6], 1.6, 0., GREEN, 20., q)
    for text, q in piece.ease:
        put(text, np.asarray(q) - [0, .6], 1.7, 0., GREEN, 9.)
    if len(piece.grain):
        a, b = map(np.asarray, piece.grain)
        t = (b - a) / np.linalg.norm(b - a)
        s = np.array([-t[1], t[0]])
        body = LineString([a, b]).buffer(1.1)
        m = _find(body, inside, taken, 30.)
        if m is None:
            raise ValueError(f'No free place for the grain arrow on {piece.name}')
        a, b = a + m, b + m
        taken = taken.union(translate(body, *m))
        out += [('line', np.array([a, b]), False, 'grain'), ('line', np.array([b - 2.2 * t + .9 * s, b, b - 2.2 * t - .9 * s]), False, 'grain')]
    for name, q in piece.holes:
        out.append(('line', q, True, 'cut'))
        c = q.mean(0)
        if name == 'screw':
            out.append(('circle', c, 1.1, 'point'))
        out.append(('text', c + [0, 1.8], 1.6, 'M2', 0., '#000000'))
    for kind, pts, text in piece.lines:
        if kind == 'bond' and text:
            m = pts[len(pts) // 2] + [0, .9] if len(pts) > 2 else pts.mean(0) + [0, 1.6]
            put(text, m, 1.8, 0., PEN[kind][0], 45.)
    if piece.caption:
        x0, y0, x1, _ = ring.bounds
        out.append(('text', np.array([(x0 + x1) / 2, y0 - 3.6]), 2., piece.caption, 0., '#000000'))
    for text, q, size, *turn in piece.notes:
        put(text, np.asarray(q, float), size, turn[0] if turn else 0., '#000000', 45.)
    return out


def _pt(q):
    return Point(q)


def _place(shapes, angle, about, to):
    """Turn shapes by `angle` degrees about a point, then move that point to `to`."""
    c, s = np.cos(np.radians(angle)), np.sin(np.radians(angle))
    R = np.array([[c, -s], [s, c]])
    f = lambda p: (np.asarray(p, float) - about) @ R.T + to
    out = []
    for x in shapes:
        if x[0] == 'text':
            out.append(('text', f(x[1]), x[2], x[3], x[4] + angle, x[5]))
        else:
            out.append((x[0], f(x[1]), *x[2:]))
    return out


def _turn_to_fit(cut, w, h):
    """Smallest turn, in degrees, that lets a piece fit whole in w x h."""
    P = Polygon(cut)
    for a in sorted(range(-45, 46), key=abs):
        x0, y0, x1, y1 = rotate(P, a, origin=(0, 0)).bounds
        if x1 - x0 <= w and y1 - y0 <= h:
            return float(a)
    raise ValueError(f'A piece does not fit whole in {w:.0f} x {h:.0f} mm')


def _scale(at, size):
    """Square to measure after printing."""
    x, y = at
    q = np.array([[x, y], [x + size, y], [x + size, y + size], [x, y + size]])
    return [('line', q, True, 'scale'), ('text', np.array([x + size / 2, y + size / 2 + 1]), 2.6, f'{size:.0f} x {size:.0f} mm', 0., '#000000'),
            ('text', np.array([x + size / 2, y + size / 2 - 3]), 2.2, 'measure both ways', 0., '#000000')]


def _free_corner(taken, frame, size):
    """A place for the scale square that touches no piece and no caption."""
    x0, y0, x1, y1 = frame
    for y in np.arange(y1 - size, y0 - .1, -4.):
        for x in [*np.arange(x0, x1 - size + .1, 4.), x1 - size]:
            if not any(t.intersects(box(x - 2, y - 2, x + size + 2, y + size + 2)) for t in taken):
                return x, y
    return None


def pages(kit, paper) -> list[dict]:
    """Shapes of each page in mm from its lower left corner. Page 1 is the instruction sheet."""
    W, H = PAPER_SIZES_MM[paper]
    frame = (MARGIN, MARGIN + FOOT, W - MARGIN, H - MARGIN - HEAD)
    fw, fh = frame[2] - frame[0], frame[3] - frame[1]
    out = []
    for group in GROUPS:
        names = [n for n in kit['pieces'] if n.startswith('FOURCHETTE')] if group == 'strips' else list(group)
        shapes, taken, where = [], [], {}
        if len(names) == 1:
            p = kit['pieces'][names[0]]
            a = _turn_to_fit(p.cut, fw, fh)
            x0, y0, x1, y1 = rotate(Polygon(p.cut), a, origin=(0, 0)).bounds
            where[names[0]] = (a, np.array([(frame[0] + frame[2] - x0 - x1) / 2, frame[1] - y0 + 1.]))
        else:
            x, y, row = frame[0], frame[3], 0.
            for n in names:
                x0, y0, x1, y1 = Polygon(kit['pieces'][n].cut).bounds
                if x + x1 - x0 > frame[2] + .01:
                    x, y, row = frame[0], y - row - 6., 0.
                where[n] = (0., np.array([x - x0, y - y1]))
                x += x1 - x0 + 6.
                row = max(row, y1 - y0)
        for n, (a, d) in where.items():
            p = kit['pieces'][n]
            shapes += _place(_shapes(p), a, np.zeros(2), d)
            taken.append(translate(rotate(Polygon(p.cut), a, origin=(0, 0)), *d))
            if not box(*frame).buffer(1.1).contains(taken[-1]):
                raise ValueError(f'{n} does not fit on {paper}')
        for i, a in enumerate(taken):
            if any(a.intersects(b) for b in taken[i + 1:]):
                raise ValueError('Two pieces overlap on the page')
        captions = [_label_box(q[1], *q[2:4]) for q in shapes if q[0] == 'text']
        for size in (50., 40., 30.):
            at = _free_corner(taken + captions, frame, size)
            if at:
                shapes += _scale(at, size)
                break
        else:
            raise ValueError('No room for the scale square')
        out.append(dict(names=names, shapes=shapes, where=where, scale=(at, size), outlines=list(zip(where, taken))))
    return out


def master(kit) -> tuple[list, tuple[float, float]]:
    """All pieces on one sheet, for the SVG."""
    shapes, x, y, row, wide = [], 10., 0., 0., 0.
    limit = 420.
    for n, p in kit['pieces'].items():
        x0, y0, x1, y1 = Polygon(p.cut).bounds
        if x + x1 - x0 > limit:
            x, y, row = 10., y - row - 10., 0.
        shapes += _place(_shapes(p), 0., np.zeros(2), np.array([x - x0, y - y1]))
        x += x1 - x0 + 10.
        row, wide = max(row, y1 - y0), max(wide, x)
    if wide - 0 < 70:
        wide = 70.
    y -= row + 10. + 50.
    shapes += _scale((10., y), 50.)
    height = 30. - y
    shapes = _place(shapes, 0., np.zeros(2), np.array([0., 10. - y]))
    shapes += [('text', np.array([wide / 2, height - 7.]), 4., _title(kit), 0., '#000000'), ('text', np.array([wide / 2, height - 12.]), 2.6, _number(kit), 0., '#000000')]
    return shapes, (wide, height)


def _title(kit):
    return f'HAND20 Seam glove, RIGHT hand, {kit["release"]} rev {kit["revision"]}. HOLD, scrap tests only'


def _number(kit):
    return f'Kit {kit.get("kit_id", "without number")}'


def render_master_svg(kit, path) -> dict:
    shapes, (W, H) = master(kit)
    esc = lambda t: t.replace('&', '&amp;').replace('<', '&lt;')
    out = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{W:.3f}mm" height="{H:.3f}mm" viewBox="0 0 {W:.3f} {H:.3f}">',
           '<rect width="100%" height="100%" fill="#fff"/>', '<g fill="none" stroke-linejoin="round">']
    for s in shapes:
        if s[0] == 'text':
            _, q, size, text, turn, color = s
            x, y = q[0], H - q[1]
            out.append(f'<text x="{x:.3f}" y="{y:.3f}" font-family="Helvetica,Arial,sans-serif" font-size="{size * 1.38:.2f}" fill="{color}" text-anchor="middle"'
                       + (f' transform="rotate({-turn:.2f} {x:.3f} {y:.3f})"' if turn else '') + f'>{esc(text)}</text>')
            continue
        color, width, dash = PEN[s[3]]
        pen = f'class="{s[3]}" stroke="{color}" stroke-width="{width}"' + (f' stroke-dasharray="{dash[0]} {dash[1]}"' if dash else '')
        if s[0] == 'circle':
            out.append(f'<circle cx="{s[1][0]:.3f}" cy="{H - s[1][1]:.3f}" r="{s[2]:.3f}" {pen}/>')
        else:
            d = 'L'.join(f'{x:.3f} {H - y:.3f}' for x, y in s[1])
            out.append(f'<path d="M{d}{"Z" if s[2] else ""}" {pen}/>')
    Path(path).write_text('\n'.join([*out, '</g></svg>', '']), encoding='utf-8')
    return dict(sheet_mm=[round(W, 2), round(H, 2)])


def render_dxf(kit, path) -> dict:
    """The sheet of the SVG as DXF in mm, one layer for each kind of line. Cut only the layers CUT and RELIEF."""
    try:
        import ezdxf
    except ImportError as e:
        raise RuntimeError('The DXF needs ezdxf (requirements-drawings.txt). Use --papers none for the SVG and JSON only.') from e
    shapes, (W, H) = master(kit)
    ezdxf.options.write_fixed_meta_data_for_testing = True   # the same kit gives the same file
    doc = ezdxf.new('R2010', units=ezdxf.units.MM)
    for name in ('ACDBPLACEHOLDER', 'LAYOUT'):                # ezdxf adds these itself, but in changing order
        doc.classes.add_class(name)
    for kind, name in LAYERS.items():
        doc.layers.add(name, color={'cut': 7, 'relief': 7, 'off': 1, 'stitch': 5, 'nail': 6, 'bond': 30, 'cord': 5, 'dot': 8}.get(kind, 3))
    doc.layers.add('TEXT', color=8)
    out = doc.modelspace()
    for s in shapes:
        if s[0] == 'text':
            _, q, size, text, turn, _ = s
            out.add_text(text, height=size, rotation=turn, dxfattribs=dict(layer='TEXT')).set_placement(tuple(map(float, q)), align=ezdxf.enums.TextEntityAlignment.CENTER)
        elif s[0] == 'circle':
            out.add_circle(tuple(map(float, s[1])), float(s[2]), dxfattribs=dict(layer=LAYERS[s[3]]))
        else:
            out.add_lwpolyline([tuple(map(float, q)) for q in s[1]], close=bool(s[2]), dxfattribs=dict(layer=LAYERS[s[3]]))
    doc.saveas(str(path))
    return dict(sheet_mm=[round(W, 2), round(H, 2)])


def instructions(kit) -> list[tuple[str, list[str]]]:
    """The words on page 1, as (heading, lines)."""
    s = kit['stretch']
    most = max(v['max_pct'] for v in s.values())
    p95 = max(v['p95_pct'] for v in s.values())
    dots = kit['dots']
    return [
        ('Before you start', [
            'HOLD: do not cut a full glove. This revision waits for an independent check. Only the scrap tests are open.',
            'Shape and lengths were checked by computer only. No glove has been sewn, worn or pulled from this pattern.',
            'Fit it only on an UNPOWERED, relaxed hand. Not approved for a moving hand.',
            'Print at 100 % ("actual size"). Measure the green square on every page both ways. If it is off by more than 0.5 mm, do not cut.',
            f'Every piece is whole on its page. All pages must show the same number: {_number(kit)}. Never mix them with another kit.',
            'If the pages are photographed or scanned, use the four green corner crosses. The bottom line says how far apart they are.']),
        ('Test in scrap first', [
            '1. The fabric test, the string loop and the groove gauge on page 5.',
            '2. The web between index and middle finger: that corner of BACK and PALM, with strips 1 and 2. It is the hardest part.',
            '3. The middle fingertip, then the thumb tip. Look for ridges beside the nail.']),
        ('Fabric', [
            'White 4-way stretch knit, at most 0.50 mm thick when squeezed. Fabric, thread and glue are not chosen or tested yet.',
            f'On the hand most of the cloth stretches 6 to 8 %, up to {p95:.0f} % over 95 % of any piece, and about {most:.0f} % at the worst spot.']),
        ('Cut and mark', [
            'Lay each page printed side up on the OUTSIDE (right side) of the fabric. Do not flip any page. The arrow follows the wales.',
            'BLACK is the only colour you cut. Dashed blue is the stitch line. Where only black shows, cut on the stitch line.',
            'Black V: cut it out. Short black line from the edge: snip. Both end at a green dot, about 1 mm before the stitch line. Never cut past it.',
            'Between the index and middle finger of PALM, near P1.2 and P2.2, two black lines almost touch: one cut serves both.',
            'GREEN is never cut. Dashed ticks with a number: the same point on two pieces. B joins BACK, P joins PALM, W is a web, S and T are outer seams, E is a wrist opening.',
            'Green circles: three pieces meet there. W1 to W4 are the webs, tip 1 to tip 8 are the ends of the strips.',
            'Green +1.5 beside an edge: this piece is 1.5 mm longer between those two marks. Ease it in evenly.',
            f'Purple: nail. Grey circles: grip dots. Red crosses: {dots["left_off"]} of {dots["total"]} dots to leave off, they sit on a seam.']),
        ('Stop if', [
            'an edge is longer by more than the green numbers say, a stitch pops, the fabric turns shiny or see-through, or a finger will not bend freely by hand.'])]


def sewing(kit) -> list[tuple[str, list[str]]]:
    """The words under the strips on page 4."""
    thumb = [e for e in kit['ease'] if e['seam'] == 'S2' and e['longer'] == 'PALM']
    ease = f'Round the thumb PALM is longer: ease in {", ".join("+%.1f" % e["by_mm"] for e in thumb)} mm.' if thumb else 'Both edges agree, so spread any small difference evenly.'
    first = kit.get('thumb_end_mark', 'the mark at the thumb end')
    return [
        ('Sew', [
            'Layers from bottom to top: strips, BACK, PALM. Laps are 3 mm, and 2 mm at the webs, at the fingertips and beside the nails.',
            'Lay the edge of the upper piece on the stitch line of the lower one and match the marks. Use a stretch stitch.',
            '1. Join the strips in pairs at the web: W1, W2, W3 for the fingers, W4 for the thumb. The even strip goes under the odd one.',
            '2. Lay BACK on the strips, B1 to B8, from the web to the tip. At the green diamonds X1 to X6 change over: from there to the tip BACK goes UNDER the strip, so that no second layer lies under a nail. Secure each change-over with a few extra stitches.',
            '3. Lay PALM on the strips, P1 to P8, again from the web.',
            '4. Close the tips of the middle and ring fingers, T1 and T2. Both edges are the same length. No easing.',
            f'5. Close S1 (index) from the tip down. For S2 (thumb) pin {first} first and work both ways, down to STOP E2. {ease}',
            '6. Close S3 (little finger) from the tip down to STOP E3. Sew a strong bar at both STOP marks, on the finger side of the mark so that the opening stays full length. They carry the whole pull when the glove goes on.',
            'The last long seam of the middle and ring fingers closes a narrow tube. Plan to sew it by hand from outside.',
            'E2 and E3 stay OPEN from the hem to STOP. The flap of BACK lies loose under PALM: 8 mm at the hem, 6 mm higher up, 3 mm beside the thumb. Finish the open edges so they do not run. Sew small flat thread loops on both edges, at every E mark and every 5 mm between, for the lacing.',
            '7. Turn the 6 mm hem inside and stitch it loosely, each half by itself. Then bond the two skirt halves, page 5.'])]


def fitting(kit) -> list[tuple[str, list[str]]]:
    """The words on the last page: tests, skirt and how the glove goes on."""
    e, k = kit['entry'], kit['skirt']
    pose, girth = max(e['must_pass_mm'].items(), key=lambda g: g[1])
    above, spread = e['stretch_above_openings_pct'][pose], e['stretch_with_openings_spread_deg_pct']['60'][pose]
    b = k['stretch_while_bonding_pct']
    return [
        ('Tests before a full glove', [
            'Fabric: cut the test piece three times, along, across and diagonal. The thumb lies at an angle to the wales. Stretch the 50 mm lines to 85 mm by hand, hold 1 minute, let go.',
            'Use the fabric only if it returns to 52 mm or less and shows no broken loops. These limits are a starting guess.',
            f'String loop, before any sewing: tie string that does not stretch into a {np.ceil(girth):.0f} mm loop. Hand unpowered and relaxed. Put the four fingers through first. Leave the thumb relaxed, or swing it gently across the palm. Do not fold it at its base joint, that needs a longer loop.',
            f'Start beyond the thumb tip and bring the loop over the whole thumb to the wrist, without force. If {np.ceil(girth):.0f} mm does not pass, stop. Shortest loop that passes: ________ mm. Thumb position: ____________',
            f'Second check, only if the unpowered thumb already stands straight: do not bend or force it. Try a {e["second_check"]["loop_mm"]:.0f} mm loop. Shortest loop that passes: ________ mm. In that pose the cloth must stretch {e["second_check"]["stretch_above_openings_pct"]:.0f} % above the openings, and {e["second_check"]["stretch_with_openings_spread_deg_pct"]["60"]:.0f} % if they only spread to 60 degrees. If the loop does not pass, stop.',
            f'Relaxed, the open slits let a {np.ceil(girth):.0f} mm loop through without any stretch: {-above:.0f} % to spare above them, {-spread:.0f} % if they only spread to 60 degrees.',
            f'Threading: make 70 mm of skirt edge as described below, then draw the real cord in with its pull thread. The cord must slide freely. In the middle channel of the printed groove gauge the edge must fit, hold when pulled as a loop, and come out again once the cord is out.']),
        ('Skirt and cord', [
            'Skirt: ONE layer of cloth that does not fray, at most 0.25 mm thick when squeezed. No fold and no double edge: the slot is only 0.55 mm.',
            f'Lay a smooth, soft {k["sew_over_mm"]:.1f} mm line along the raw lower edge, on the side facing the hand. Zigzag over it by hand, about 1.2 mm wide, only along the dashed blue line. Never pierce it. Then use it to draw in a thin pull thread, longer than the edge at both ends. The line must be OUT again before the glove goes on.',
            'Each half gets its OWN pull thread. Never run one thread through both halves: that closes the loop again.',
            f'The real cord stays OUT until the glove is on the hand. Cord: elastic, {k["cord_mm"]:.1f} mm. Cord length: {k["cord_cut_mm"]:.0f} mm. Stitch the pull thread to its tip. The joint must not be thicker than {k["sew_over_mm"]:.1f} mm. None of this has been tried.',
            f'Bond the band above the orange line inside the glove, off the hand, orange on orange, printed side to the hand. Stretch SKIRT_BACK {b["BACK"]:.0f} % onto BACK and SKIRT_PALM {b["PALM"]:.0f} % onto PALM. Q0 and Q4 at E3, Q2 at E2. The palm half ends {k["palm_half_short_of_thumb_end_mm"]:.0f} mm before E2 to leave room for the cord. Never bond across an opening or onto a flap.']),
        ('On and off, UNPOWERED and supported', [
            '1. Hand relaxed, collar off, cord out, both openings spread to about a right angle: the skirt edge is the tightest line. Four fingers into their sleeves FIRST, then guide the thumb into its sleeve as the wrist passes over it. Never force it and do not pull the flaps.',
            '2. Once the glove is seated, fold the hem back. With the pull threads, draw the cord through the back half from the thumb side to the little-finger side, then through the palm half back to the thumb side.',
            f'3. BEFORE the collar: lay the edge into the wrist groove, about {k["cord_round_wrist_mm"]:.0f} mm round, with the two screw openings and the slot lined up. Take up the slack a little at a time. Bring both cord ends out side by side through the slot, then turn them TOWARD THE PALM. Straight on they hit the metal thumb seat.',
            '4. Slide the PETG collar on from the little-finger side, back arm first, then the palm arm. Check that no cord is pinched. Fit both M2x6 screws.',
            f'5. Tie one flat knot, at most 2.5 mm thick, between the collar and the orange line. Trim both tails to {k["tail_after_tying_mm"]:.0f} mm. Lay them back TOWARD THE ARM, side by side and flat on the outside of the collar, under the thumb flap. Nothing may pass the orange line toward the fingers: the thumb moves there.',
            '6. Fold the hem down, flaps under PALM. Lace both openings shut through the thread loops, from STOP down to the hem, with 0.5 mm elastic and a blunt hook. No needle near the hand. Beside the thumb keep a thin smooth card between cloth and wires, and draw it out at the hem.',
            'Off: undo the lacing down from STOP, open the flaps, untie or cut the knot, take out both screws, take off the collar, draw the cord OUT. Only then take the glove off. After a cut knot use a new cord.',
            'Never bond the glove, skirt or collar to the hand. Cord, knot and lacing have not been tried.'])]


def _wrap(text, size, width, measure):
    line, out = '', []
    for word in text.split():
        if line and measure(f'{line} {word}', size) > width:
            out.append(line)
            line = word
        else:
            line = f'{line} {word}'.strip()
    return [*out, line]


def _require_reportlab():
    try:
        from reportlab.pdfgen import canvas
    except ImportError as e:
        raise RuntimeError('PDF pages need reportlab (requirements-drawings.txt). Use --papers none for the SVG and JSON only.') from e
    return canvas


def render_pdf(kit, path, paper='a4') -> dict:
    """Page 1 is the instructions, the others hold whole pieces at 1:1."""
    canvas = _require_reportlab()
    if paper not in PAPER_SIZES_MM:
        raise ValueError(f'Paper must be one of {sorted(PAPER_SIZES_MM)}')
    from reportlab.pdfbase.pdfmetrics import stringWidth
    W, H = PAPER_SIZES_MM[paper]
    k = MM_TO_PT
    c = canvas.Canvas(str(path), pagesize=(W * k, H * k), invariant=1, pageCompression=1)
    c.setTitle(_title(kit))
    measure = lambda t, size, font='Helvetica': stringWidth(t, font, size * k) / k
    sheets = pages(kit, paper)
    total = len(sheets) + 1

    left = MARGIN + 6.

    def frame(n, what):
        c.setFillColor('#000000')
        c.setFont('Helvetica-Bold', 3.6 * k)
        c.drawString(left * k, (H - MARGIN - 4.) * k, _title(kit))
        c.setFont('Helvetica', 2.9 * k)
        c.drawString(left * k, (H - MARGIN - 8.6) * k, f'Page {n} of {total}. {what}')
        c.setFont('Helvetica', 2.3 * k)
        c.drawString(left * k, (MARGIN + 1.) * k, f'{paper.upper()} at 100 %. {_number(kit)}, skin {kit["source_stl_sha256"][:12]}. Corner crosses {W - 2 * CROSS:.1f} x {H - 2 * CROSS:.1f} mm apart. Trial only, never bond to the hand.')
        c.setStrokeColor(GREEN)
        c.setLineWidth(.25 * k)
        c.setDash([])
        for x in (CROSS, W - CROSS):
            for y in (CROSS, H - CROSS):
                c.line((x - 2.) * k, y * k, (x + 2.) * k, y * k)
                c.line(x * k, (y - 2.) * k, x * k, (y + 2.) * k)

    frame(1, 'Read this first')
    size, column = 2.75, W - 2 * MARGIN - 8.

    def words(blocks, y):
        for head, lines in blocks:
            c.setFillColor('#000000')
            c.setFont('Helvetica-Bold', 3.3 * k)
            c.drawString((MARGIN + 2) * k, y * k, head)
            y -= 4.5
            c.setFont('Helvetica', size * k)
            for text in lines:
                for i, part in enumerate(_wrap(text, size, column, measure)):
                    c.drawString((MARGIN + 4 + (2.5 if i else 0)) * k, y * k, part)
                    y -= 3.9
            y -= 2.2
        if y < MARGIN + FOOT - 4.:
            raise ValueError(f'The instructions run {MARGIN + FOOT - 4. - y:.0f} mm off the {paper} page after "{blocks[-1][0]}"')

    words(instructions(kit), H - MARGIN - HEAD - 4.)
    c.showPage()
    for n, page in enumerate(sheets, 2):
        frame(n, {1: f'{page["names"][0]}, whole piece', 3: 'Skirt halves, fabric test, and how the glove goes on'}.get(len(page['names']), 'Eight finger strips. Keep each label with its strip'))
        for s in page['shapes']:
            if s[0] == 'text':
                _, q, z, text, turn, color = s
                c.saveState()
                c.setFillColor(color)
                c.setFont('Helvetica', z * 1.38 * k)
                c.translate(q[0] * k, q[1] * k)
                c.rotate(turn)
                c.drawCentredString(0, 0, text)
                c.restoreState()
                continue
            color, width, dash = PEN[s[3]]
            c.setStrokeColor(color)
            c.setLineWidth(width * k)
            c.setLineJoin(1)
            c.setDash([d * k for d in dash])
            if s[0] == 'circle':
                c.circle(s[1][0] * k, s[1][1] * k, s[2] * k, stroke=1, fill=0)
            else:
                path_ = c.beginPath()
                path_.moveTo(*(s[1][0] * k))
                for q in s[1][1:]:
                    path_.lineTo(*(q * k))
                if s[2]:
                    path_.close()
                c.drawPath(path_, stroke=1, fill=0)
        say = {3: fitting, 8: sewing}.get(len(page['names']))
        if say:                                              # below the lowest piece
            words(say(kit), min([page['scale'][0][1], *(q[1].bounds[1] for q in page['outlines'])]) - 9.)
        c.showPage()
    c.save()
    return dict(paper=paper, page_mm=[W, H], pages=total, pieces_split_over_pages=0,
                turned_deg={n: a for s in sheets for n, (a, _) in s['where'].items()})


def render_proofs(pdf, folder, prefix, dpi=110) -> list[str]:
    """Pictures of the PDF pages."""
    try:
        import pymupdf
    except ImportError as e:
        raise RuntimeError('Proof pictures need PyMuPDF (requirements-drawings.txt).') from e
    folder = Path(folder)
    folder.mkdir(parents=True, exist_ok=True)
    out = []
    with pymupdf.open(str(pdf)) as d:
        for i, page in enumerate(d, 1):
            out.append(f'{prefix}_page{i}.png')
            page.get_pixmap(dpi=dpi).save(str(folder / out[-1]))
    return out
