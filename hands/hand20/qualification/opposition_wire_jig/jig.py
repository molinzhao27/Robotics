"""Printable, unpowered jig for the thumb opposition wire crossing.

Two printed motor backs, 90 degrees apart, and the palm's own thumb brace, which
which the wires pass near the end of the travel. The route under test is written out below,
because slim.wiring.routes does not have it yet. The rest comes from slim: frames from
slim.profile, tap plane and wire row from slim.wiring.routes, brace solid from slim.palm.
Every part prints without supports: nothing reaches more than 1 mm past the layer below,
nut slots have 45 degree roofs, and the arm prints upside down. Small helpers and the wire cap are shared with thumb_wire_jig.

Jig axes are (Y, -Z, -X) of the opposition motor's drive frame: its back faces up
and the joint turns about -Z. Z = 0 is the middle of that motor. Post axes are the
same three axes of the post's own motor, which is also how it prints. In mm.
"""
from __future__ import annotations

from functools import lru_cache

import cadquery as cq
import numpy as np

from qualification.thumb_wire_jig.jig import (
    ARM, CAP_T, CAP_V, FOOT, HEAD_H, HEAD_R, HOLE, J, LIFT, LIP, MOTOR_R, NUT_AF, NUT_H, NUT_ROOF,
    PAD_U, PAD_V, PLATE, ROW, SCREW_U, SIDE, STRIP, TOP, ZONE,
    _box, _cone, _cyl, _hex, cap, matrix, turn)
from slim import palm
from slim.profile import drive_frame
from slim.wiring import routes

JOINT = 'thumb_opposition'
# Candidate from the oppfit165 study, route168 snapshot. The jig is built for it.
CANDIDATE = routes.Route(5.85, 3.93, -.09, -3.92, 4.78, -67.77, 4., -.02)
# The route of dddd930d. Kept as a reference on hold, in its own parts, never on the print plate.
LEGACY = routes.Route(-4.15, 3.93, -.09, -3.92, 4.78, -97.77, 8.97, -.02)
ROUTES = dict(candidate=CANDIDATE, legacy=LEGACY)
TRIM = dict.fromkeys(ROUTES, 0.)                   # taken off every wire, see variant()
PIN_HOLE = HOLE                                    # locating pin, 3.4 for an M3 screw
RINGS = (46., 52.5)
STOPS = {-20: 0, 0: 0, 25: 0, 50: 1, 65: 0, 70: 1, 75: 0, 80: 1, 85: 0}     # angle: ring of its hole
SWING = (-22., 87.)                               # arm slot, a little past the travel

ARM_TOP = -19.
UPSIDE_DOWN = ('arm',)                            # printed on its top face, nut pockets open upward
ARM_LOW, PLATE_LOW = ARM_TOP - ARM, ARM_TOP - ARM - PLATE
NECK_R, COLLAR_R, HUB_IN, HUB_OUT = 10., 12., 10.25, 16.5
WEB, WEB_GAP = 4., .3
HUB_ROOF = 5.7                                    # height of the 45 degree roof over the hub
REAR, OUTER = -31.2, -30.4                        # back and outer side of the fixed post
LIP_TOP = 9.2                                     # lips end level here, wide enough for a real wall
FRONT = -6.5                                      # low end of the moving post, print Z
FIXED_SCREWS = ((-23.4, 9.4), (-23.4, -9.4))
MOVING_SCREWS, MOVING_Y = (-2.6, 5.), 15.2        # across and along the arm
MOVING_END = 19.
LIMIT = ZONE - TOP                                # 1.20, end of the rear zone above the tap face
STEPS = dict(candidate=(LIMIT, LIMIT + .4, LIMIT + .8), legacy=(LIMIT, LIMIT + 1., LIMIT + 2.))

# Brace, in its own axes: S along the outer edge, T out of the palm, U out of the back of the hand.
REACH = 27.                                       # carrier behind the real brace
CARRIER_T = (-7.4, -1.)                            # set back, so only the real edge can touch wires
BRACE_SCREWS = ((-13.6, -4.2), (-22.4, -4.2))
WORD = (13.9, 4.75), 0.                             # middle and turn of the mark on the moving foot, post axes
FLAG = routes.BRACE_GAP                           # 0.55, gap the wire model keeps to the brace
FLAG_S = ((3.5, 5.5), (22., 23.6))
BRACE_NUT = 6.                                    # nut roof below the brace


def route(dress='candidate'):
    return ROUTES[dress]


def variant(route=None, trim=0., pin_hole=None):
    """Set up a third set of parts, for new pin or cut data. It is never an approved one, see export."""
    global PIN_HOLE
    ROUTES['variant'] = routes.Route(*route) if route else CANDIDATE
    TRIM['variant'] = float(trim)
    STEPS['variant'] = STEPS['candidate']
    PIN_HOLE = float(pin_hole or HOLE)
    solids.cache_clear()
    lengths.cache_clear()
    return 'variant'


SEGMENTS = {'0': 'abcdef', '1': 'bc', '2': 'abged', '3': 'abgcd', '4': 'fgbc', '5': 'afgcd', '6': 'afgedc',
            '7': 'abc', '8': 'abcdefg', '9': 'abcdfg', '-': 'g', 'C': 'afed', 'L': 'fed', 'V': 'fedcb'}


def label(text, depth):
    """Block characters around the origin, sunk below Z = 0. Strokes and gaps of 0.8 or more, 4.2 high.

    Only for faces that print upward, where the middle of an 8 stands on solid plastic.
    """
    w, h, t, m = 3.4, 4.2, .8, 1.7                 # width, height, stroke, foot of the middle bar
    bars = dict(a=(0, w, h - t, h), g=(0, w, m, m + t), d=(0, w, 0, t), f=(0, t, m, h), b=(w - t, w, m, h),
                e=(0, t, 0, m + t), c=(w - t, w, 0, m + t))
    cuts, x = [], 0.
    for ch in text:
        wide = 1.5 if ch in '-1' else w
        for k in SEGMENTS[ch]:
            x0, x1, y0, y1 = bars[k]
            if ch == '1':
                x0, x1 = .35, 1.15
            elif ch == '-':
                x1 = wide
            cuts.append(_box(x + x0, x + x1, y0, y1, -depth, 1.))
        x += wide + .9
    whole = cuts[0].fuse(*cuts[1:]) if len(cuts) > 1 else cuts[0]
    return whole.translate((-(x - .9) / 2, -h / 2, 0))


def _slot(x0, x1, z1, half=NUT_AF / 2, high=4.4):
    """Slot for a locknut along X, with a 45 degree roof. The nut rides on its two top edges."""
    flat = .6
    return cq.Workplane('YZ', origin=(x0, 0, 0)).polyline(
        [(-half, z1 - high), (half, z1 - high), (half, z1), (flat, z1 + half - flat),
         (-flat, z1 + half - flat), (-half, z1)]).close().extrude(x1 - x0).val()


def _well(z0, z1, x=0., y=0.):
    """Hex pocket for a locknut, open below, closing at 45 degrees onto the screw hole."""
    wide, narrow = (a / np.cos(np.pi / 6) for a in (NUT_AF, HOLE))
    roof = cq.Workplane(origin=(x, y, z1)).polygon(6, wide).workplane(
        offset=(NUT_AF - HOLE) / 2).polygon(6, narrow).loft(ruled=True).val()
    return [_hex(NUT_AF, z0, z1, x, y), roof]


def _through(r, x, y, z0, z1):
    """Screw or pin hole with a small countersink at the top."""
    return [_cyl(r, z0 - 1, z1 + 1, x, y), cq.Solid.makeCone(r, r + .4, .4, (x, y, z1 - .4))]


def second(q=0.):
    """Moving post in jig axes at joint angle q."""
    A = np.eye(4)
    A[:3, :3] = J
    return A @ routes._relative(JOINT, float(q)) @ A.T


def arm_turn(q):
    """The arm turns the other way round from the joint angle, seen from above."""
    return turn(-q)


def clamp_frame(side, dress='candidate'):
    """Origin at the middle free end, X along the clamped tail, Z out of the motor."""
    r = route(dress)
    if side == 'fixed':
        p, t = routes.start_strip(r, [0.])[0]
        t = -t
    else:
        p, t = routes.strip(r.y, r.z, r.enter, [0.])[0]
    x = J @ t
    T = np.eye(4)
    T[:3, :3] = np.stack((x, np.cross((0, 0, 1), x), (0, 0, 1)), 1)
    T[:3, 3] = [*(J @ p)[:2], 0.]
    return T


def wire_one_side(side, dress='candidate'):
    r, T = route(dress), clamp_frame(side, dress)
    row = routes.start_strip(r) if side == 'fixed' else routes.strip(r.y, r.z, r.enter)
    return float(np.sign(T[:3, 1] @ (J @ (row[0][0] - row[3][0]))))


def brace_frame():
    """Brace axes in jig axes. U = 0 is the palmar face of slim.palm's brace."""
    a, b = (np.array([*p, routes.BRACE_Z[0]]) for p in routes.BRACE_EDGE)
    s = (b - a) / np.linalg.norm(b - a)
    B = np.eye(4)
    B[:3, :3] = np.stack((s, np.cross((0, 0, 1), s), (0, 0, 1)), 1)
    B[:3, 3] = a
    if B[:3, 1] @ (np.array([-25.5, 50., 0]) - B[:3, 3]) > 0:
        raise ValueError('The palm brace no longer lies on the expected side of its edge')
    A = np.eye(4)
    A[:3, :3] = J
    return A @ np.linalg.inv(drive_frame(JOINT)) @ B, B


def _clamp(side, low, dress):
    """Everything around one row of wires, in the clamp frame: what to add, what to cut."""
    end = STRIP + SIDE
    add = [_box(0, PAD_U, -PAD_V, PAD_V, low, TOP),
           *[_box(0, end, min(a, b), max(a, b), TOP - .1, TOP + LIP)
             for a, b in ((ROW / 2, ROW / 2 + SIDE), (-ROW / 2, -ROW / 2 - SIDE))],
           _box(STRIP, end, -ROW / 2, ROW / 2, TOP - .1, TOP + LIP),
           _box(10., PAD_U, -CAP_V, CAP_V, TOP - .1, TOP + LIP),
           _box(10., PAD_U, -1., 1., TOP - .1, TOP + 2.4)]
    for k, h in enumerate(STEPS[dress]):                 # stairs on both sides of the cap, lowest nearest the wires
        add += [_box(.5 + 2.2 * k, .5 + 2.2 * (k + 1), min(a, b), max(a, b), TOP - .1, TOP + h)
                for a, b in ((4.5, PAD_V), (-4.5, -PAD_V))]
    dot = wire_one_side(side, dress) * 3.45
    cut = [_cyl(HOLE / 2, -5.6, TOP + 1, SCREW_U), _cyl(.6, TOP - .6, TOP + 1, 1.2, dot)]
    if side == 'fixed':
        cut.append(_slot(SCREW_U - 3.35, PAD_U + 1, NUT_ROOF))
    else:
        cut += _well(low - 1, NUT_ROOF, SCREW_U)
    return add, cut


def fixed_post(dress='candidate'):
    """Opposition motor back, plus the pillar that carries the brace. The heading is cut into the top of its foot."""
    L, B = matrix(clamp_frame('fixed', dress)), matrix(brace_frame()[0])
    add, cut = _clamp('fixed', ARM_LOW, dress)
    H = ARM_TOP + LIFT
    s = _cyl(MOTOR_R, ARM_LOW, TOP).fuse(
        _cyl(NECK_R, ARM_LOW, H), _cone(NECK_R, COLLAR_R, H, H + 2.), _cyl(COLLAR_R, H + 2., H + 3.),
        _cone(COLLAR_R, MOTOR_R, H + 3., H + 7.), *[a.moved(L) for a in add],
        _box(REAR, -HUB_OUT - .8, OUTER, 13., ARM_LOW, ARM_LOW + FOOT),
        _box(-18.6, -8., -PAD_V, PAD_V, ARM_LOW, -8.))
    # Room for the hub under the rear block, with 45 degree roofs.
    up = HUB_ROOF
    ring = _cyl(HUB_OUT + .4, ARM_LOW, H + up).cut(_cyl(NECK_R, ARM_LOW, H), _cone(NECK_R, NECK_R + up, H, H + up))
    web = cq.Workplane('YZ', origin=(-18., 0, 0)).polyline(
        [(-WEB / 2, ARM_LOW), (WEB / 2, ARM_LOW), (WEB / 2, H), (WEB / 2 + up, H + up),
         (-WEB / 2 - up, H + up), (-WEB / 2, H)]).close().extrude(18.).val()
    # Pillar, cut off by the tilted seat of the brace.
    pillar = _box(REAR, -9.6, OUTER, -15.6, ARM_LOW, 20.).cut(_cyl(HUB_OUT + .4, ARM_LOW - 1, 30))
    above = _box(-60, 60, -60, 60, 0, 60)
    lips = _box(-REACH - 9., 9., CARRIER_T[0] - 9., CARRIER_T[0] - .1, -3., 9.).fuse(
        _box(-REACH - 9., -REACH - .1, CARRIER_T[0] - 9., -.5, -3., 9.))
    keep = _box(REAR, -9.6, OUTER, -15., ARM_LOW, LIP_TOP)
    s = s.cut(ring.cut(web)).fuse(pillar.cut(above.moved(B)), lips.moved(B).intersect(keep))
    nuts = []
    for x, y in BRACE_SCREWS:                     # nuts slide in from the outer side
        nuts += [_cyl(HOLE / 2, -BRACE_NUT - 4., 1., x, y),
                 _slot(-3.35, 16., -BRACE_NUT).rotate((0, 0, 0), (0, 0, 1), -90).translate((x, y, 0))]
    # Seat and slots lean 20 degrees. Level notches stop them from meeting a hole or a wall in a feather edge.
    sill, at = [], lambda *p: brace_frame()[0] @ [*p, 1]
    for x, y in BRACE_SCREWS:
        a, b = at(x, y - 4., -BRACE_NUT - 4.4)[0], NUT_AF / 2 + .1
        sill.append(_box(a - b, a + b, OUTER - 1, OUTER + 1.6, -3., 0.))                 # mouth of the slot
        p, q = at(x, y, 0), at(x, y + 2.9, 0)
        sill.append(_box(p[0] - 1.75, p[0] + 1.75, p[1], -15., np.floor(q[2] / .2) * .2, 12.))  # seat, low side of the hole
        p, q = at(x, y, -3.75), at(x, y - 3.2, -3.75)
        sill.append(_box(q[0] - .9, q[0] + .9, q[1], p[1], q[2] - 3., np.ceil(q[2] / .2) * .2))  # slot roof, high side
    word = label(f'{abs(route(dress).exit):.0f}', .6).translate((-23.4, 0, ARM_LOW + FOOT))
    return s.cut(word, *sill, *[c.moved(L) for c in cut], *[n.moved(B) for n in nuts],
                 *[_cyl(HOLE / 2, ARM_LOW - 1, ARM_LOW + FOOT + 1, x, y) for x, y in FIXED_SCREWS]).clean()


def brace():
    """The palm's thumb brace, unchanged, on a carrier strip. Brace axes, prints as is."""
    own = matrix(np.linalg.inv(brace_frame()[1]))
    real = palm._gussets()[1].moved(own)
    t = real.BoundingBox().zmax
    s = real.fuse(_box(-REACH, 4., *CARRIER_T, 0, t),
                  *[_box(a, b, -2., FLAG, 0, t) for a, b in FLAG_S])
    return s.cut(*[_cyl(HOLE / 2, -1, 9, x, y) for x, y in BRACE_SCREWS]).clean()


def moving_post(dress='candidate'):
    """CMC motor back on its foot, for one arrival heading. The heading is cut into the foot."""
    L, R = matrix(clamp_frame('moving', dress)), second()
    add, cut = _clamp('moving', FRONT, dress)
    to_post, y0 = matrix(np.linalg.inv(R)), R[0, 3]
    slab = _box(y0 - 7., y0 + MOVING_END, -40, 40, ARM_TOP, ARM_TOP + FOOT).moved(to_post)
    neck = _box(y0 - 7., y0 + 7., -40, 40, ARM_TOP, R[2, 3]).moved(to_post)
    keep = _box(-50, 50, -50, 50, FRONT, 9.)
    s = _cyl(MOTOR_R, FRONT, TOP).fuse(*[a.moved(L) for a in add], slab.intersect(keep), neck.intersect(keep))
    below = _box(-60, 60, -60, 60, ARM_TOP - 40, ARM_TOP).moved(to_post)
    holes = [_cyl(HOLE / 2, ARM_TOP - 1, ARM_TOP + FOOT + 1, y0 + MOVING_Y, y).moved(to_post) for y in MOVING_SCREWS]
    room = [_cyl(HEAD_R + .35, ARM_TOP + FOOT, ARM_TOP + 60, y0 + MOVING_Y, y).moved(to_post) for y in MOVING_SCREWS]
    # On the upper side of the foot as printed, between the motor and the screws.
    word = label(f'{abs(route(dress).enter):.0f}', .6).rotate((0, 0, 0), (0, 0, 1), WORD[1]).translate((*WORD[0], 9.))
    return s.cut(below, *holes, *room, word, *[c.moved(L) for c in cut]).clean()


def arm():
    y0 = second()[0, 3]
    s = _cyl(HUB_OUT, ARM_LOW, ARM_TOP).fuse(
        _box(8., y0 + MOVING_END, -8., 10., ARM_LOW, ARM_TOP), _box(y0, RINGS[-1] + 1.5, -5., 5., ARM_LOW, ARM_TOP))
    nose = cq.Workplane(origin=(0, 0, ARM_LOW)).polyline(
        [(RINGS[-1] + 1.4, -5.), (RINGS[-1] + 5., 0), (RINGS[-1] + 1.4, 5.)]).close().extrude(ARM).val()
    s = s.fuse(nose).cut(_cyl(HUB_IN, ARM_LOW - 1, ARM_TOP + 1))
    half = WEB / 2 + WEB_GAP
    a, b = (np.radians(180. + q) for q in SWING)  # web direction seen from the arm
    fan = cq.Workplane(origin=(0, 0, ARM_LOW - 1)).polyline(
        [(0, 0), *[(40 * np.cos(t), 40 * np.sin(t)) for t in np.linspace(a, b, 13)]]).close().extrude(ARM + 2).val()
    slots = [_box(-40, 0, -half, half, ARM_LOW - 1, ARM_TOP + 1).rotate((0, 0, 0), (0, 0, 1), q) for q in SWING]
    cut = [fan, *slots, *[c for r in RINGS for c in _through(PIN_HOLE / 2, r, 0., ARM_LOW, ARM_TOP)]]
    for y in MOVING_SCREWS:
        cut += [*_through(HOLE / 2, y0 + MOVING_Y, y, ARM_LOW, ARM_TOP),
                _hex(NUT_AF, ARM_LOW - 1, ARM_LOW + NUT_H, y0 + MOVING_Y, y)]
    return s.cut(*cut).clean()


def plate():
    def fan(r, a, b, z0, z1, r0=0.):
        t = np.radians(np.linspace(a, b, 2 + int(abs(b - a) / 4)))
        inner = [(r0 * np.cos(u), r0 * np.sin(u)) for u in t[::-1]] if r0 else [(0, 0)]
        return cq.Workplane(origin=(0, 0, z0)).polyline(
            [*inner, *[(r * np.cos(u), r * np.sin(u)) for u in t]]).close().extrude(z1 - z0).val()
    s = fan(65., -98., 33., PLATE_LOW, ARM_LOW).fuse(_cyl(20., PLATE_LOW, ARM_LOW),
                                                     _box(REAR - .5, 0., OUTER - .5, 13.5, PLATE_LOW, ARM_LOW))
    cut = [fan(40., a, b, PLATE_LOW - 1, ARM_LOW + 1, 22.) for a, b in ((-76., -44.), (-24., 16.))]
    for q, ring in STOPS.items():
        t = np.radians(-q)
        cut += _through(PIN_HOLE / 2, RINGS[ring] * np.cos(t), RINGS[ring] * np.sin(t), PLATE_LOW, ARM_LOW)
        word = label(str(q), .8)
        cut.append(word.translate((63.4 - word.BoundingBox().xmax, 0, ARM_LOW)).rotate((0, 0, 0), (0, 0, 1), -q))
    for x, y in FIXED_SCREWS:
        cut += [*_through(HOLE / 2, x, y, PLATE_LOW, ARM_LOW), *_well(PLATE_LOW - 1, PLATE_LOW + NUT_H, x, y)]
    return s.cut(*cut).clean()


@lru_cache(maxsize=None)
def lengths(dress='candidate'):
    """Free length of each wire, and the length to cut."""
    free = np.array([routes.wire_length(JOINT, route(dress), o) for o in routes.OFFSETS]) - TRIM[dress]
    return free, free + 2 * STRIP


def cutter(dress='candidate'):
    """Cutting board with hard stops, one groove per wire. Cut flush at the open end."""
    s, grooves = _box(-14.5, 54., 0., 18., 0, 3.), []
    for i, L in enumerate(lengths(dress)[1]):
        y = 3. + 4. * i
        grooves += [_box(0, L, y - .45, y + .45, 1.8, 4), _box(L, 60, y - 1.4, y + 1.4, 1.8, 4)]
        grooves += [_box(-2. - 1.7 * j, -1.2 - 1.7 * j, y - .9, y + .9, 2.4, 4) for j in range(i + 1)]
    grooves.append(label(dress[0].upper(), .6).translate((-11.2, 9., 3.)))
    return s.cut(*grooves).clean()


BUILD = dict(plate=plate, fixed_post=fixed_post, brace=brace, arm=arm, moving_post=moving_post, cap=cap, cutter=cutter)
ROUTED = dict(fixed_post=fixed_post, moving_post=moving_post, cutter=cutter)  # the only parts that depend on the route
COUNT = {**dict.fromkeys(BUILD, 1), 'cap': 2}


@lru_cache(maxsize=None)
def solids(dress='candidate'):
    out = {} if dress == 'candidate' else dict(solids())
    for name, build in (BUILD if dress == 'candidate' else ROUTED).items():
        s = build(dress) if name in ROUTED else build()
        if len(s.Solids()) != 1:
            raise ValueError(f'{name} came out as {len(s.Solids())} solids')
        out[name] = s.Solids()[0]
    return out


def as_printed(name, s):
    """The part the way it lies on the bed."""
    return s.rotate((0, 0, 0), (1, 0, 0), 180) if name in UPSIDE_DOWN else s


def cap_place(side, q=0., dress='candidate'):
    T = clamp_frame(side, dress)
    T[2, 3] = TOP + routes.OD                     # resting on 0.63 wires
    return T if side == 'fixed' else second(q) @ T


def assembly(q=0., dress='candidate'):
    """Name to placed solid in jig axes. Without the cutting board."""
    s = solids(dress)
    return dict(plate=s['plate'], fixed_post=s['fixed_post'], brace=s['brace'].moved(matrix(brace_frame()[0])),
                arm=s['arm'].moved(matrix(arm_turn(q))),
                moving_post=s['moving_post'].moved(matrix(second(q))),
                cap_fixed=s['cap'].moved(matrix(cap_place('fixed', q, dress))),
                cap_moving=s['cap'].moved(matrix(cap_place('moving', q, dress))))


def screw_places(q=0., dress='candidate'):
    """Name to (length, frame under the head with Z out of the head, nut distance or None)."""
    def at(x, y, z, T=np.eye(4)):
        M = np.eye(4)
        M[:3, 3] = x, y, z
        return T @ M
    y0, t = second()[0, 3], routes.BRACE_Z[1] - routes.BRACE_Z[0]
    out = {f'fixed_{i}': (14, at(x, y, ARM_LOW + FOOT), FOOT + PLATE - NUT_H) for i, (x, y) in enumerate(FIXED_SCREWS)}
    out |= {f'moving_{i}': (14, at(y0 + MOVING_Y, y, ARM_TOP + FOOT, arm_turn(q)), FOOT + ARM - NUT_H)
            for i, y in enumerate(MOVING_SCREWS)}
    out |= {f'brace_{i}': (14, at(x, y, t, brace_frame()[0]), t + BRACE_NUT) for i, (x, y) in enumerate(BRACE_SCREWS)}
    for side in ('fixed', 'moving'):
        out[f'cap_{side}'] = (18, cap_place(side, q, dress) @ at(SCREW_U, 0, CAP_T), TOP + routes.OD + CAP_T - NUT_ROOF)
    if q in STOPS:
        out['pin'] = (18, at(RINGS[STOPS[q]], 0, PLATE_LOW + 18, arm_turn(q)), None)
    return out


def hardware(q=0., dress='candidate'):
    """Nominal screws and locknuts, plain cylinders and hexes."""
    out = {}
    for name, (length, T, nut) in screw_places(q, dress).items():
        out[f'screw_{name}'] = _cyl(1.5, -length, .1).fuse(_cyl(2.75, 0, HEAD_H)).moved(matrix(T))
        if nut is not None:
            n = _hex(5.5, -nut - 4, -nut).cut(_cyl(1.5, -40, 1))
            if name.startswith('brace'):
                n = n.rotate((0, 0, 0), (0, 0, 1), 90)
            out[f'nut_{name}'] = n.moved(matrix(T))
    return out


def place(x):
    """Points in the opposition motor's drive frame, to jig axes."""
    return np.asarray(x) @ J.T
