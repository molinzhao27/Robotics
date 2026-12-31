"""Write the 1:1 right-hand size-check sheets as PDF. Standard library only.

    python3 make.py                    # reads ../../config, ../../slim, ../../engineering
    python3 make.py --root PATH        # PATH is a HAND20 folder
    python3 make.py --out PATH         # write the two PDFs somewhere else

Page 4 takes its CAD widths from widths.json, which measure_widths.py writes.

Every mark is computed in millimetres in the wrist-crease frame of the model:
+X toward the little finger, +Y toward the fingertips, +Z out of the back of the hand.
"""
from __future__ import annotations

import argparse
import hashlib
import json
from math import cos, dist, hypot, radians, sin
from pathlib import Path

HERE = Path(__file__).resolve().parent
FILES = ('config/skeleton.json', 'slim/architecture/profile.json',
         'engineering/silhouette/targets.json')
FINGERS = ('index', 'middle', 'ring', 'little')
DIGITS = (*FINGERS, 'thumb')
PAPERS = {'A4': (210.0, 297.0), 'Letter': (215.9, 279.4)}
MM = 72 / 25.4

# Numbers that are not in the three data files.
PERSONAL_KNUCKLE = {'index': (-27.66, 92.55, 0.63), 'middle': (-4.73, 94.76, 1.47),
                    'ring': (16.83, 90.24, 0.0), 'little': (35.97, 79.40, -3.68)}
#   X from docs/architecture.md. Y and Z are the Personal values, which the Slim knuckles shared until
#   Option C moved them toward the wrist and lengthened each end bone by the same amount.
PERSONAL_WIDTHS = (('Base of the finger, at the knuckle', 'MCP', 20.7), ('Middle joint', 'PIP', 20.4),
                   ('End joint', 'DIP', 17.9), ('Fingertip pad', 'pad', 17.7))
#   Bare middle finger, earlier calibrated-photo study, about +-0.9. Not caliper values.
THUMB_OTHER = ((38.9, 3.4), (36.6, 3.1))   # side-view estimates, docs/architecture.md

REVISION = 'R120 L8'
CAD_PROFILE = 'f73037e5c20567623caaef7aa307417fd6bacef3d74b0de211ba2c0d6f29072e'
WIDTHS = HERE / 'widths.json'       # written by measure_widths.py from frozen exports, never by hand

BLACK, BLUE, GREY = (0, 0, 0), (0.05, 0.32, 0.75), (0.5, 0.5, 0.5)
ORANGE = (0.82, 0.37, 0.0)


def recheck_path(widths=WIDTHS):
    return widths.with_name(f'{widths.stem}.recheck.json')


def width_sources(widths=WIDTHS):
    """The geometry source hashes the numbers in widths.json were last confirmed against.

    measure_widths.py leaves widths.json alone when a new export gives the same numbers, so that the
    printed code and both PDFs stay as they are, and records the new hashes beside it instead. That
    note counts only for the exact widths.json it was written for.
    """
    measured, note = widths.read_bytes(), recheck_path(widths)
    if note.exists():
        again = json.loads(note.read_text(encoding='utf-8'))
        if again['widths_sha256'] == hashlib.sha256(measured).hexdigest():
            return again['sources']
    return json.loads(measured)['sources']


# ---------------------------------------------------------------- kinematics

def mat(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(4)) for j in range(4)] for i in range(4)]


def tf(offset=(0, 0, 0), axis=(1, 0, 0), angle=0.0):
    x, y, z = axis
    c, s = cos(radians(angle)), sin(radians(angle))
    r = [[c + x*x*(1-c), x*y*(1-c) - z*s, x*z*(1-c) + y*s],
         [y*x*(1-c) + z*s, c + y*y*(1-c), y*z*(1-c) - x*s],
         [z*x*(1-c) - y*s, z*y*(1-c) + x*s, c + z*z*(1-c)]]
    return [[*r[i], offset[i]] for i in range(3)] + [[0, 0, 0, 1]]


def chain(profile, digit, pose):
    """Points of one Slim digit, as slim/profile.py builds them:
    base, three bend centres, outer skin tip."""
    d = profile['digits'][digit]
    a, b, c = d['lengths']
    if digit == 'thumb':
        base = mat(tf(d['opposition'], (0, 0, 1), d['yaw']), tf(axis=(0, 1, 0), angle=d['tilt']))
        first, roll = tf(d['cmc_offset']), d['roll']
    else:
        first, roll = tf((0, profile['spread_offset'], 0)), 0
        base = tf(axis=(0, 0, 1), angle=-d['fan'])
        for i in range(3):
            base[i][3] = d['mcp'][i] - base[i][1] * profile['spread_offset']
    origins = [base, first, tf((0, a, 0), (0, 1, 0), roll), tf((0, b, 0))]
    if digit == 'thumb' and d.get('seat_cant_deg'):
        origins[2] = mat(tf(axis=(1, 0, 0), angle=-d['seat_cant_deg']), origins[2])
    frame, points = tf(), []
    for i, (origin, q) in enumerate(zip(origins, profile['poses'][pose][digit])):
        frame = mat(mat(frame, origin), tf(axis=(0, 0, -1) if i == 0 else (-1, 0, 0), angle=q))
        points.append(tuple(frame[k][3] for k in range(3)))
    end = mat(frame, tf((0, c, 0)))
    points.append(tuple(end[k][3] for k in range(3)))
    return points


def load(root, widths=WIDTHS):
    raw = {f: (root / f).read_bytes() for f in FILES}
    measured = widths.read_bytes()
    cad = json.loads(measured)
    skeleton, profile, targets = (json.loads(raw[f]) for f in FILES[:3])
    # The canonical profile hash that HAND20 exports record as skeleton_sha256.
    canonical = hashlib.sha256(json.dumps(profile, sort_keys=True).encode()).hexdigest()
    if canonical != CAD_PROFILE:
        raise SystemExit(f'These sheets describe profile {CAD_PROFILE[:12]}, this is {canonical[:12]}. '
                         'Update this script and measure the widths again.')
    if cad['skeleton_sha256'] != canonical:
        raise SystemExit('widths.json belongs to another profile. Run measure_widths.py again.')
    cap = [tuple(row) for row in cad['robot']['tip_outline']]
    ref = skeleton['reference']
    data = {
        'profile': profile,
        'cap': cap,         # middle fingertip cover, (along bone, back z, palm z) from the DIP centre
        'apex': (cap[-1][1] + cap[-1][2]) / 2,
        'personal': {'straight': ref['straight_tips'], 'spread': ref['spread_tips'], 'rest': ref['rest_tips']},
        'slim': {pose: {d: chain(profile, d, pose) for d in DIGITS}
                 for pose in ('personal', 'spread', 'rest', 'fist')},
        'limits': targets['tiers']['slim']['fingers_max'],
        'stamp': hashlib.sha256(b''.join(raw.values())).hexdigest()[:10],
        'widths': cad,
        'widths_stamp': hashlib.sha256(measured).hexdigest()[:10],
        'knuckle': dict(PERSONAL_KNUCKLE),
        'knuckle_shift': {f: PERSONAL_KNUCKLE[f][1] - profile['digits'][f]['mcp'][1] for f in FINGERS},
    }
    # Personal knuckles, less the Option C shift, must still give the Slim bone lengths to the reference tips.
    for f in FINGERS:
        reach = sum(profile['digits'][f]['lengths'])
        off = dist(data['knuckle'][f], data['personal']['straight'][f]) + data['knuckle_shift'][f] - reach
        if abs(off) > 0.15:
            raise SystemExit(f'{f} Personal knuckle and tip disagree by {off:.2f} mm, update this script')
    return data


# ---------------------------------------------------------------- drawing

class Page:
    def __init__(self, width, height):
        self.w, self.h = width, height
        self.ops = [f'{MM:.9f} 0 0 {MM:.9f} 0 0 cm', '1 J']

    def _pen(self, color, width, dash):
        pattern = ' '.join(map(str, dash)) if dash else ''
        self.ops.append('%s %s %s RG %s w [%s] 0 d' % (*color, width, pattern))

    def line(self, *points, color=BLACK, width=0.25, dash=None):
        self._pen(color, width, dash)
        head, *tail = points
        self.ops.append('%.3f %.3f m ' % head[:2] + ' '.join('%.3f %.3f l' % p[:2] for p in tail) + ' S')

    def circle(self, x, y, r, color=BLUE, width=0.3):
        self._pen(color, width, None)
        k = 0.5523 * r
        self.ops.append(
            f'{x+r:.3f} {y:.3f} m {x+r:.3f} {y+k:.3f} {x+k:.3f} {y+r:.3f} {x:.3f} {y+r:.3f} c '
            f'{x-k:.3f} {y+r:.3f} {x-r:.3f} {y+k:.3f} {x-r:.3f} {y:.3f} c '
            f'{x-r:.3f} {y-k:.3f} {x-k:.3f} {y-r:.3f} {x:.3f} {y-r:.3f} c '
            f'{x+k:.3f} {y-r:.3f} {x+r:.3f} {y-k:.3f} {x+r:.3f} {y:.3f} c S')

    def cross(self, x, y, s=2.5, color=BLACK):
        self.line((x - s, y), (x + s, y), color=color, width=0.3)
        self.line((x, y - s), (x, y + s), color=color, width=0.3)

    def text(self, x, y, s, size=2.8, bold=False, color=BLACK, anchor='l', turned=False):
        # Width estimate is only used to centre or right-align short labels.
        x -= {'l': 0, 'c': 0.5, 'r': 1}[anchor] * len(s) * size * 0.5
        s = s.replace('\\', '\\\\').replace('(', '\\(').replace(')', '\\)')
        matrix = f'0 1 -1 0 {x:.3f} {y:.3f}' if turned else f'1 0 0 1 {x:.3f} {y:.3f}'
        self.ops.append('BT /F%d %s Tf %s %s %s rg %s Tm (%s) Tj ET'
                        % (2 if bold else 1, size, *color, matrix, s))

    def lines(self, x, y, rows, size=2.9, step=4.2, **kw):
        for i, row in enumerate(rows):
            self.text(x, y - i * step, row, size, **kw)

    def scale_bars(self, hx=14, hy=13, vy=48):
        vx = self.w - 13
        self.line((hx, hy), (hx + 100, hy), width=0.3)
        for x in (hx, hx + 100):
            self.line((x, hy - 1.75), (x, hy + 1.75), width=0.2)
        for k in range(1, 10):
            self.line((hx + 10 * k, hy), (hx + 10 * k, hy + 0.9), width=0.2)
        self.text(hx + 2, hy + 3, '100 mm across. Measured ________ mm', 2.8)
        self.line((vx, vy), (vx, vy + 100), width=0.3)
        for y in (vy, vy + 100):
            self.line((vx - 1.75, y), (vx + 1.75, y), width=0.2)
        for k in range(1, 10):
            self.line((vx, vy + 10 * k), (vx - 0.9, vy + 10 * k), width=0.2)
        self.text(vx - 3, vy + 2, '100 mm up the page. Measured ________ mm', 2.8, turned=True)

    def heading(self, data, number, title, rows, extra=''):
        self.text(12, self.h - 15, f'HAND20 size check {number} of 4. {title}', 4.6, bold=True)
        self.lines(12, self.h - 21, rows)
        self.text(self.w - 12, 11.5, f'Slim {REVISION}, profile {CAD_PROFILE[:12]}. Data {data["stamp"]}',
                  2.2, color=GREY, anchor='r')
        if extra:                       # a second line, so the corner code stays clear of the ruler
            self.text(self.w - 12, 15.5, extra, 2.2, color=GREY, anchor='r')


def crease(page, x0, y0):
    page.line((12, y0), (page.w - 20, y0), width=0.35)
    page.text(12, y0 + 1.5, 'WRIST CREASE, Y = 0', 2.8, bold=True)
    page.text(12, y0 - 4, 'Two creases or more? Note which one you used ______________', 2.6)


def legend(page, x, y):
    page.cross(x + 2, y + 1, 1.8)
    page.text(x + 6, y, 'Personal model (your hand, estimated)', 2.6)
    page.circle(x + 2, y - 3.5, 1.6)
    page.text(x + 6, y - 4.5, 'Slim design (planned robot hand)', 2.6, color=BLUE)


def table(page, x, y, widths, rows, size=2.7, step=6.0):
    for j, row in enumerate(rows):
        cx = x
        for w, cell in zip(widths, row):
            page.text(cx + 1, y - j * step, cell, size, bold=j == 0)
            cx += w
        page.line((x, y - j * step - 1.8), (x + sum(widths), y - j * step - 1.8), color=GREY, width=0.15)


# ---------------------------------------------------------------- pages

def flat_page(data, paper, number, title, rows, personal_pose, slim_pose):
    """Plan view of the back of a right hand. Thumb is on the left."""
    page = Page(*PAPERS[paper])
    x0, y0 = page.w / 2 + 13.5, 38.0

    def at(p):
        return x0 + p[0], y0 + p[1]

    page.heading(data, number, title, rows)
    crease(page, x0, y0)
    tips, slim = data['personal'][personal_pose], data['slim'][slim_pose]
    knuckle, tip = data['knuckle']['middle'], tips['middle']
    slope = (tip[0] - knuckle[0]) / (tip[1] - knuckle[1])
    page.line(at((knuckle[0] - slope * knuckle[1], 0)), at((tip[0] + slope * 3, tip[1] + 3)),
              color=GREY, width=0.3, dash=(5, 1.2, 0.6, 1.2))
    for f in FINGERS:
        k, s = data['knuckle'][f], slim[f]
        page.line(at(k), at(tips[f]), width=0.2)
        page.line(at(s[1]), at(s[4]), color=BLUE, width=0.2, dash=(2, 1.2))
        page.cross(*at(k), 2.0)
        page.circle(*at(s[1]), 1.6)
    for d in DIGITS if personal_pose == 'spread' else FINGERS:
        page.cross(*at(tips[d]), 3.0)
        page.circle(*at(slim[d][4]), 2.0)
        x, y = at(tips[d])
        label = d + ('*' if d == 'thumb' else '')
        page.text(x, max(y, at(slim[d][4])[1]) + 4.5, f'{label}  Y {tips[d][1]:.1f}', 2.8, anchor='c')
    page.scale_bars()
    return page


def page_reach(data, paper):
    page = flat_page(data, paper, 1, 'Straight reach, back of right hand', [
        'Print at 100 % (actual size). Check both 100 mm bars with a ruler before trusting anything else.',
        'Lay your RIGHT hand PALM DOWN. Thumb on the left, little finger on the right.',
        'Crease on the crease line, middle finger along the grey axis, fingers straight and relaxed.',
        'With the pencil upright, mark where each fingertip skin ends (not the nail).',
    ], 'straight', 'personal')
    legend(page, 12, 168)
    tips = data['personal']['straight']
    page.text(12, 154, 'Record your marks (Y = mm above crease)', 3.0, bold=True)
    table(page, 12, 148, (14, 13, 17, 18),
          [('finger', 'target Y', 'your Y', 'left / right of +')]
          + [(f, f'{tips[f][1]:.1f}', '________', '________') for f in FINGERS], step=7.5)
    x0 = page.w / 2 + 13.5
    for f in FINGERS:
        s, k = data['slim']['personal'][f][1], data['knuckle'][f]
        page.text(x0 + (s[0] + k[0]) / 2, 38 + s[1] - 6, f'{abs(s[0] - k[0]):.1f}', 2.6, color=BLUE, anchor='c')
    shift = data['knuckle_shift']
    page.lines(12, 104, [
        'Lower marks are knuckle joint',
        'centres, inside the hand. Blue',
        'numbers are their left-right',
        'offsets in mm. A tracing cannot',
        'show them, so record tips only.',
        '',
        f'Blue circles also sit {min(shift.values()):.1f} to {max(shift.values()):.1f} mm',
        'lower. This design moves those',
        'knuckles toward the wrist and',
        'lengthens each end segment by',
        'as much. Tip reach is unchanged.',
    ], size=2.6, step=3.7)
    page.lines(12, 29, [
        'Marks come from an approximate photo-fitted model built around a 199 mm reach, uncertain by several mm.',
        f'Slim fingertips end level with the circles. Their rounded nose sits about {data["apex"]:.0f} mm toward the back of the hand.',
        'No thumb here, because the model holds it about 5 cm below the finger plane in this pose.',
    ], size=2.6, step=3.8)
    return page


def page_span(data, paper):
    tips, slim = data['personal']['spread'], data['slim']['spread']
    page = flat_page(data, paper, 2, 'Open-span pose, back of right hand', [
        'Same placement. RIGHT hand PALM DOWN, crease on the line, middle finger along the new grey axis.',
        'Open the fingers toward the marks without straining, then mark each tip.',
        "This is the model's named open pose. It is not your widest possible stretch.",
        '* The model thumb tip is 22 mm below the finger plane, so your flat thumb will not match exactly.',
    ], 'spread', 'spread')
    x0, y0 = page.w / 2 + 13.5, 38.0
    a, b = tips['thumb'], tips['little']
    page.line((x0 + a[0], y0 + a[1]), (x0 + b[0], y0 + b[1]), color=GREY, width=0.2, dash=(1, 1))
    legend(page, 12, 134)
    table(page, 12, 118, (14, 19, 27),
          [('digit', 'Slim from +', 'your mark from +')]
          + [(d, f'{hypot(slim[d][4][0] - tips[d][0], slim[d][4][1] - tips[d][1]):.1f} mm', '__________ mm')
             for d in DIGITS], step=6.5)
    page.lines(12, 72, [
        'Thumb tip to little tip (dotted line)',
        f'Personal model {hypot(b[0] - a[0], b[1] - a[1]):.0f} mm on paper, {dist(a, b):.0f} mm in 3D',
        'Yours, at an easy stretch ________ mm',
    ], size=2.7)
    page.lines(12, 29, [
        'Both models are estimates. A match here says nothing about how a printed hand or glove will fit.',
        'The lower blue circles are Slim knuckles, moved toward the wrist. Tip reach is kept.',
    ], size=2.6, step=3.8)
    return page


def extent(tips):
    return (max(p[1] for p in tips.values()), -min(tips[f][2] for f in FINGERS),
            dist(tips['thumb'], tips['little']))


def cap_outline(data, points):
    """The designed middle fingertip cover in side view, as (x, Y, Z) on the posed last bone."""
    dip, tip = points[3], points[4]
    n = dist(dip, tip)
    dy, dz = (tip[1] - dip[1]) / n, (tip[2] - dip[2]) / n
    cap = data['cap']
    side = [(y, back) for y, back, _ in cap] + [(y, palm) for y, _, palm in reversed(cap)]
    return [(0, dip[1] + y * dy - z * dz, dip[2] + y * dz + z * dy) for y, z in side]


def page_curl(data, paper):
    page = Page(*PAPERS[paper])
    x0, y0 = page.w / 2 - 10, 38.0

    def at(p):          # side view from the thumb side: +Z (back of hand) to the right
        return x0 + p[2], y0 + p[1]

    page.heading(data, 3, 'Curled poses, side view of the middle finger', [
        'Optional visual check. Stand your RIGHT hand on its little-finger edge, thumb up, crease on the line.',
        'Palm faces left, back of the hand faces right. Look straight down and compare shapes by eye only.',
        'Blue lines join Slim joint centres. The outlines at the ends are the fingertip cover as modelled.',
        "Black + marks are the photo-model tip points, which lie on the finger's centre line.",
    ])
    crease(page, x0, y0)
    styles = {'personal': None, 'rest': (3, 1.5), 'fist': (0.4, 1.0)}
    for pose, dash in styles.items():
        chain_points = data['slim'][pose]['middle']
        page.line(*map(at, chain_points[1:]), color=BLUE, width=0.4, dash=dash)
        for p in chain_points[1:]:
            page.circle(*at(p), 1.1)
        page.line(*map(at, cap_outline(data, chain_points)), color=BLUE, width=0.2)
    for pose in ('straight', 'rest'):
        page.cross(*at(data['personal'][pose]['middle']), 3.0)
    straight, rest, fist = (data['slim'][p]['middle'][4] for p in styles)
    mcp = data['slim']['personal']['middle'][1]
    page.text(at(mcp)[0] + 3, at(mcp)[1] - 1, 'knuckle', 2.6)
    page.text(at(straight)[0] + 12, at(straight)[1] - 1, f'straight (solid), tip Y {straight[1]:.1f}', 2.8)
    page.text(at(straight)[0] + 12, at(straight)[1] - 5,
              f'nose {data["apex"]:.0f} mm behind the centre line', 2.5)
    page.text(at(rest)[0] - 8, at(rest)[1] + 15, f'rest (dashed), tip Y {rest[1]:.1f}', 2.8)
    page.text(at(rest)[0] - 8, at(rest)[1] + 11, f'{-rest[2]:.0f} mm toward the palm', 2.8)
    page.text(at(fist)[0] - 30, at(fist)[1] - 12, f'fist (dotted), tip Y {fist[1]:.1f}', 2.8)
    page.lines(at(fist)[0] - 30, at(fist)[1] - 16, [
        'A named test pose with no Personal reference.',
        'Not evidence that a hand or print can reach it.',
    ], size=2.5, step=3.6)

    x = page.w / 2 + 6
    page.text(x, 184, 'Tip points, Personal / Slim, mm', 3.0, bold=True)
    rows = [('pose', 'highest tip', 'into palm', 'thumb-little')]
    for name, personal, slim in (('straight', 'straight', 'personal'), ('open', 'spread', 'spread'),
                                 ('rest', 'rest', 'rest'), ('fist', None, 'fist')):
        s = extent({d: data['slim'][slim][d][4] for d in DIGITS})
        p = extent(data['personal'][personal]) if personal else None
        rows.append((name, *(f'{p[i]:.0f} / {s[i]:.0f}' if p else f'none / {s[i]:.0f}' for i in range(3))))
    table(page, x, 177, (15, 21, 20, 21), rows, size=2.6)
    page.lines(x, 143, [
        'Highest tip is measured up from the crease.',
        'Into palm is the deepest of the four fingertips.',
        'Thumb-little is the straight 3D distance.',
        'Pinch poses are solved in CAD only,',
        'never tried on a part, and not drawn.',
        'These are centre-line points, not surfaces.',
    ], size=2.5, step=3.6)
    page.scale_bars(vy=48)
    return page


def page_widths(data, paper):
    page = Page(*PAPERS[paper])
    measured, limits = data['widths'], data['limits']
    powered, passive = measured['robot']['widths'], measured['passive']['widths']
    provisional = measured['status'] != 'final'
    status = ('PROVISIONAL. The powered hand covers are still being revised, so its widths can change.'
              if provisional else 'Powered hand widths come from the full neutral R120 L8 CAD export.')
    page.heading(data, 4, 'Widths to compare and record', [
        status,
        'Widths are from CAD models or photo estimates. No printed or built part has been measured.',
        'Bars are the middle finger at actual width. Hold yours just over them and look straight down.',
    ], extra=f'Widths {data["widths_stamp"]}')

    # One style per thing compared. The words beside every bar repeat it for black and white prints.
    styles = {'YOU': (BLACK, 0.35, None), 'PASSIVE': (ORANGE, 0.9, None),
              'POWERED': (BLUE, 0.35, None), 'GOAL': (BLUE, 0.35, (1.6, 1.0))}

    def bar(x, y, width, name):
        color, weight, dash = styles[name]
        page.line((x, y), (x + width, y), color=color, width=weight, dash=dash)
        for end in (x, x + width):
            page.line((end, y - 1.5), (end, y + 1.5), color=color, width=0.25)

    y = page.h - 37
    for name, words in (
            ('YOU', 'your bare middle finger, estimated from photos, about \u00b10.9 mm'),
            ('PASSIVE', 'the unpowered hand you pose by hand, its PETG pieces in the print set'),
            ('POWERED', 'the planned motor hand with its Plate covers' + (', provisional' if provisional else '')),
            ('GOAL', 'an early width goal for the powered hand, not a requirement')):
        bar(14, y + 0.9, 12, name)
        page.text(30, y, name, 2.9, bold=True, color=styles[name][0])
        page.text(50, y, words, 2.8)
        y -= 4.4

    y -= 3
    for title, band, you in PERSONAL_WIDTHS:
        page.text(14, y, 'Fingertip, widest part' if band == 'pad' else title, 3.0, bold=True)
        rows = (('YOU', you, f'{you:.1f}'),
                ('PASSIVE', passive['middle'][band], f'{passive["middle"][band]:.1f}'),
                ('POWERED', powered['middle'][band], f'{powered["middle"][band]:.1f}'),
                ('GOAL', limits['middle'][band][0], f'{limits["middle"][band][0]:.1f} at most'))
        for i, (name, width, note) in enumerate(rows):
            line = y - 4.4 - 4.0 * i
            bar(14, line, width, name)
            page.text(42, line - 1, f'{name} {note}', 2.7, color=styles[name][0])
        page.text(96, y - 11, 'yours ________ mm', 3.0)
        y -= 23.5

    y -= 2
    page.text(14, y, 'Widest width of each digit, mm', 3.0, bold=True)
    head = ('digit', 'PASSIVE joints', 'PASSIVE tip', 'POWERED joints', 'POWERED tip', 'GOAL tip', 'your tip')
    rows = [head]
    for d in DIGITS:
        joints = ('IP',) if d == 'thumb' else ('MCP', 'PIP', 'DIP')
        rows.append((d + ('*' if d == 'thumb' else ''),
                     f'{max(passive[d][j] for j in joints):.1f}', f'{passive[d]["pad"]:.1f}',
                     f'{max(powered[d][j] for j in joints):.1f}', f'{powered[d]["pad"]:.1f}',
                     f'{limits[d]["pad"][0]:.1f}' if d in limits else 'none', '__________'))
    table(page, 14, y - 5.5, (18, 28, 24, 27, 22, 19, 24), rows, size=2.6, step=5.2)
    y -= 5.5 + 5.2 * len(DIGITS) + 6
    page.lines(14, y, [
        'POWERED joint widths include motors, links, screws and covers. Wires are not included.',
        'PASSIVE widths are the printed pieces with full-length tips. Their screw ends sit inside them.',
        'A tip width counts the end segment alone, at its widest from 35 to 65 % of the way from',
        'the last bend to the skin tip.   * Thumb joints means its end joint only.',
    ], size=2.6, step=3.9)

    y -= 21
    a, b = data['profile']['digits']['thumb']['lengths'][1:]
    page.text(14, y, 'Thumb, the least certain digit', 3.0, bold=True)
    table(page, 14, y - 5.5, (46, 30, 34, 30),
          [('along your thumb, mm', 'powered hand', 'other estimate', 'yours'),
           ('knuckle to end joint', f'{a:.1f}', f'{THUMB_OTHER[0][0]} \u00b1{THUMB_OTHER[0][1]}', '____________'),
           ('end joint to skin tip', f'{b:.1f}', f'{THUMB_OTHER[1][0]} \u00b1{THUMB_OTHER[1][1]}', '____________'),
           ('width at the end joint', f'{powered["thumb"]["IP"]:.1f}', 'none', '____________')], step=5.2)
    page.lines(14, y - 27, [
        'Measure between the centres of the bends. The two length estimates disagree.',
        'Date ____________      Tool used (ruler or calipers) ____________',
    ], size=2.6, step=4.8)
    page.scale_bars()
    return page


def pdf(pages):
    objects = [None, None,
               b'<< /Type /Font /Subtype /Type1 /BaseFont /Helvetica /Encoding /WinAnsiEncoding >>',
               b'<< /Type /Font /Subtype /Type1 /BaseFont /Helvetica-Bold /Encoding /WinAnsiEncoding >>']
    kids = []
    for page in pages:
        stream = '\n'.join(page.ops).encode('cp1252')
        objects.append(b'<< /Length %d >>\nstream\n%s\nendstream' % (len(stream), stream))
        box = f'[0 0 {page.w * MM:.3f} {page.h * MM:.3f}]'
        objects.append(f'<< /Type /Page /Parent 2 0 R /MediaBox {box} /Contents {len(objects)} 0 R '
                       f'/Resources << /Font << /F1 3 0 R /F2 4 0 R >> >> >>'.encode())
        kids.append(f'{len(objects)} 0 R')
    objects[0] = b'<< /Type /Catalog /Pages 2 0 R /ViewerPreferences << /PrintScaling /None >> >>'
    objects[1] = f'<< /Type /Pages /Count {len(kids)} /Kids [{" ".join(kids)}] >>'.encode()
    out, offsets = bytearray(b'%PDF-1.6\n'), []
    for number, body in enumerate(objects, 1):
        offsets.append(len(out))
        out += b'%d 0 obj\n%s\nendobj\n' % (number, body)
    start = len(out)
    out += b'xref\n0 %d\n0000000000 65535 f \n' % (len(objects) + 1)
    out += b''.join(b'%010d 00000 n \n' % o for o in offsets)
    out += b'trailer\n<< /Size %d /Root 1 0 R >>\nstartxref\n%d\n%%%%EOF\n' % (len(objects) + 1, start)
    return bytes(out)


def build(root, out, widths=WIDTHS):
    data = load(root, widths)
    out.mkdir(parents=True, exist_ok=True)
    for paper in PAPERS:
        pages = [f(data, paper) for f in (page_reach, page_span, page_curl, page_widths)]
        (out / f'hand20-size-check-{paper}.pdf').write_bytes(pdf(pages))
    return data


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--root', type=Path, default=HERE.parents[1])
    parser.add_argument('--out', type=Path, default=HERE)
    parser.add_argument('--widths', type=Path, default=WIDTHS)
    args = parser.parse_args()
    build(args.root, args.out, args.widths)
