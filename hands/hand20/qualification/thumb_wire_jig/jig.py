"""Printable, unpowered jig for the thumb CMC wire crossing.

The motors on this joint sit 70 degrees apart, so slim.wiring.coupon cannot lay
the crossing flat. Here both motor backs are printed blocks and an arm turns one
about the other. Every wire datum is read from slim.wiring.routes and
slim.profile (p58). Nothing is typed in again.

Jig axes are (Y, -Z, -X) of the first motor's drive frame: the first motor back
faces up and the joint turns about +Z. Z = 0 is the middle of the first motor.
Post axes are the same three axes of the post's own motor, which is also how it
prints. All lengths in mm.
"""
from __future__ import annotations

from functools import lru_cache

import cadquery as cq
import numpy as np

from slim.wiring import routes

JOINT = 'thumb_cmc'
STOPS = {0: 0, 9: 0, 29: 0, 57: 0, 25: 1, 33: 1, 65: 1}    # angle: ring of its hole
RINGS = (46., 52.5)

TOP = routes.REAR + routes.TERM                   # 10.05, tap face
ZONE = -routes.I['rear_keepout_x'][0]             # 11.25, end of the 1.70 rear zone
MOTOR_R = 8.
STRIP = routes.CLAMP + routes.LAND                # 3.2 behind each free end
ROW = 3 * routes.PITCH + routes.OD + .12
SIDE, LIP = .9, .4                                # row walls and cap heel. Lower than any 0.50 wire

PLATE, ARM = 6., 6.
ARM_TOP = -14.
ARM_LOW, PLATE_LOW = ARM_TOP - ARM, ARM_TOP - ARM - PLATE
FOOT = 8.5                                        # with 6 below it, M3 x 14 ends flush
BOSS_R, HUB_IN, HUB_OUT = 6.5, 6.75, 12.6
LIFT = .3                                         # play above the arm
WEB, WEB_GAP = 4., .3
SWING = (-3., 68.)                                # arm slot, a little past the stops
FRONT = -6.5                                      # low end of the moving post, print Z

HOLE, NUT_AF, NUT_H = 3.4, 5.7, 4.2               # same fits as the passive hand
HEAD_R, HEAD_H = 2.85, 3.
SCREW_U, PAD_U, PAD_V, CAP_T, CAP_V = 7., 12., 5.7, 3., 4.
NUT_ROOF = .2                                     # cap nut bears here, print Z
FIXED_SCREWS = ((-18.6, 9.2), (-18.6, -9.2))
MOVING_SCREWS = (.6, 8.2)                         # across the arm
MOVING_Y = 15.2
FENCE_Y, FENCE_X = (-20., 15.), (-19., -16.)
SCALE_TOP = -routes.WIRE_X                        # scale edge level with the clamped wires

J = np.array([[0., 1, 0], [0, 0, -1], [-1, 0, 0]])


def _box(x0, x1, y0, y1, z0, z1):
    return cq.Solid.makeBox(x1 - x0, y1 - y0, z1 - z0, (x0, y0, z0))


def _cyl(r, z0, z1, x=0., y=0.):
    return cq.Solid.makeCylinder(r, z1 - z0, (x, y, z0))


def _cone(r0, r1, z0, z1):
    return cq.Solid.makeCone(r0, r1, z1 - z0, (0, 0, z0))


def _hex(af, z0, z1, x=0., y=0.):
    """Two flats parallel to X."""
    return cq.Workplane(origin=(x, y, z0)).polygon(6, af / np.cos(np.pi / 6)).extrude(z1 - z0).val()


def _nut_from_below(x, y, z0, roof):
    """Hex pocket. Its roof closes over three layers, so each one only bridges."""
    return [_hex(NUT_AF, z0, roof, x, y),
            _box(x - NUT_AF / 2, x + NUT_AF / 2, y - HOLE / 2, y + HOLE / 2, roof, roof + .2),
            _box(x - HOLE / 2, x + HOLE / 2, y - HOLE / 2, y + HOLE / 2, roof + .2, roof + .4)]


def matrix(T):
    return cq.Location(cq.Plane(origin=tuple(T[:3, 3]), xDir=tuple(T[:3, 0]), normal=tuple(T[:3, 2])))


def turn(q):
    c, s = np.cos(np.radians(q)), np.sin(np.radians(q))
    T = np.eye(4)
    T[:2, :2] = [[c, -s], [s, c]]
    return T


def second(q=0.):
    """Moving post in jig axes at joint angle q."""
    A = np.eye(4)
    A[:3, :3] = J
    return A @ routes._relative(JOINT, float(q)) @ A.T


def clamp_frame(side):
    """Origin at the middle free end, X along the clamped tail, Z out of the motor."""
    r = routes.route(JOINT)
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


def wire_one_side(side):
    """+1 or -1, the clamp Y side where wire 1 lies."""
    r, T = routes.route(JOINT), clamp_frame(side)
    row = routes.start_strip(r) if side == 'fixed' else routes.strip(r.y, r.z, r.enter)
    return float(np.sign(T[:3, 1] @ (J @ (row[0][0] - row[3][0]))))


def _clamp(side, low):
    """Everything around one row of wires, in the clamp frame: what to add, what to cut."""
    end = STRIP + SIDE
    add = [_box(0, PAD_U, -PAD_V, PAD_V, low, TOP),
           *[_box(0, end, min(a, b), max(a, b), TOP - .1, TOP + LIP)
             for a, b in ((ROW / 2, ROW / 2 + SIDE), (-ROW / 2, -ROW / 2 - SIDE))],
           _box(STRIP, end, -ROW / 2, ROW / 2, TOP - .1, TOP + LIP),
           # Heel under the free end of the cap, and a rib that stops it turning.
           _box(10., PAD_U, -CAP_V, CAP_V, TOP - .1, TOP + LIP),
           _box(10., PAD_U, -1., 1., TOP - .1, TOP + 2.4),
           # Fins end at the rear zone limit. Sight along them.
           *[_box(3.5, 9.5, min(a, b), max(a, b), TOP - .1, ZONE) for a, b in ((4.5, 5.7), (-4.5, -5.7))]]
    dot = wire_one_side(side) * 3.45
    cut = [_cyl(HOLE / 2, -5.6, TOP + 1, SCREW_U), _cyl(.6, TOP - .6, TOP + 1, 1.2, dot)]
    if side == 'fixed':                           # nut slides in from the rear
        cut += [_hex(NUT_AF, NUT_ROOF - 4.4, NUT_ROOF, SCREW_U),
                _box(SCREW_U, PAD_U + 1, -NUT_AF / 2, NUT_AF / 2, NUT_ROOF - 4.4, NUT_ROOF)]
    else:                                         # nut goes in from the front face
        cut += _nut_from_below(SCREW_U, 0., low - 1, NUT_ROOF)
    return add, cut


def fixed_post():
    L = matrix(clamp_frame('fixed'))
    add, cut = _clamp('fixed', ARM_LOW)
    s = _cyl(MOTOR_R, ARM_LOW, TOP).fuse(*[a.moved(L) for a in add],
                                         _box(-24., -13.2, -19., 13., ARM_LOW, ARM_LOW + FOOT))
    # Room for the hub, with 45 degree roofs.
    H = ARM_TOP + LIFT
    up = PAD_V - WEB / 2
    ring = _cyl(HUB_OUT + .4, ARM_LOW, H + up).cut(_cyl(BOSS_R, ARM_LOW, H + up))
    pad = cq.Workplane('YZ', origin=(-14., 0, 0)).polyline(
        [(-WEB / 2, ARM_LOW), (WEB / 2, ARM_LOW), (WEB / 2, H), (PAD_V, H + up),
         (-PAD_V, H + up), (-WEB / 2, H)]).close().extrude(14.).val()
    ring = ring.cut(pad, _cone(BOSS_R, BOSS_R + up, H, H + up))
    s = s.cut(ring, *[c.moved(L) for c in cut],
              *[_cyl(HOLE / 2, ARM_LOW - 1, ARM_LOW + FOOT + 1, x, y) for x, y in FIXED_SCREWS])
    # Scale: 5 mm marks along the top edge and up the inner face.
    (y0, y1), (x0, x1) = FENCE_Y, FENCE_X
    fence = _box(y0, y1, x0, x1, ARM_LOW, SCALE_TOP)
    marks = [_box(y - .3, y + .3, x0 + (0 if k % 2 == 0 else 1.2), x1 + 1, SCALE_TOP - .8, SCALE_TOP + 1)
             for k, y in enumerate(np.arange(-15., 11., 5.))]
    marks += [_box(y - .3, y + .3, x1 - .5, x1 + 1, ARM_TOP + 2, SCALE_TOP + 1) for y in np.arange(-10., 11., 5.)]
    marks += [_box(-12., 12., x1 - .5, x1 + 1, z - .3, z + .3) for z in np.arange(-10., 6., 5.)]
    return s.fuse(fence.cut(*marks)).clean()


def moving_post():
    L, R = matrix(clamp_frame('moving')), second()
    add, cut = _clamp('moving', FRONT)
    s = _cyl(MOTOR_R, FRONT, TOP).fuse(*[a.moved(L) for a in add])
    # Foot between the motor and the arm. The arm face is level in jig axes.
    to_post = matrix(np.linalg.inv(R))
    y0 = R[0, 3]
    slab = _box(y0 - 7., y0 + 18.5, -40, 40, ARM_TOP, ARM_TOP + FOOT).moved(to_post)
    neck = _box(y0 - 5., y0 + 5., -40, 40, ARM_TOP, 0).moved(to_post)
    s = s.fuse(slab.intersect(_box(-50, 50, -50, 50, FRONT, 9.)),
               neck.intersect(_box(-50, 50, 0, 50, FRONT, 9.)))
    below = _box(-60, 60, -60, 60, ARM_TOP - 40, ARM_TOP).moved(to_post)
    holes = [_cyl(HOLE / 2, ARM_TOP - 1, ARM_TOP + FOOT + 1, y0 + MOVING_Y, x).moved(to_post) for x in MOVING_SCREWS]
    # Key room above the two heads, only where the clamp block overhangs them.
    room = [_cyl(HEAD_R + .35, ARM_TOP + FOOT, ARM_TOP + FOOT + 30, y0 + MOVING_Y, x).moved(to_post) for x in MOVING_SCREWS]
    return s.cut(below, *holes, *room, *[c.moved(L) for c in cut]).clean()


def arm():
    y0 = second()[0, 3]
    s = _cyl(HUB_OUT, ARM_LOW, ARM_TOP).fuse(
        _box(5., y0 + 19., -8., 13.5, ARM_LOW, ARM_TOP),
        _box(y0, RINGS[-1] + 1.5, -5., 5., ARM_LOW, ARM_TOP))
    nose = cq.Workplane(origin=(0, 0, ARM_LOW)).polyline(
        [(RINGS[-1] + 1.4, -5.), (RINGS[-1] + 5., 0), (RINGS[-1] + 1.4, 5.)]).close().extrude(ARM).val()
    s = s.fuse(nose).cut(_cyl(HUB_IN, ARM_LOW - 1, ARM_TOP + 1))
    # Slot for the web of the fixed post, over the whole swing.
    half = WEB / 2 + WEB_GAP
    a, b = (np.radians(180. - q) for q in SWING[::-1])
    fan = cq.Workplane(origin=(0, 0, ARM_LOW - 1)).polyline(
        [(0, 0), *[(30 * np.cos(t), 30 * np.sin(t)) for t in np.linspace(a, b, 9)]]).close().extrude(ARM + 2).val()
    slots = [_box(-30, 0, -half, half, ARM_LOW - 1, ARM_TOP + 1).rotate((0, 0, 0), (0, 0, 1), -q) for q in SWING]
    cut = [fan, *slots, *[_cyl(HOLE / 2, ARM_LOW - 1, ARM_TOP + 1, r) for r in RINGS]]
    for x in MOVING_SCREWS:
        cut += [_cyl(HOLE / 2, ARM_LOW - 1, ARM_TOP + 1, y0 + MOVING_Y, x),
                *_nut_from_below(y0 + MOVING_Y, x, ARM_LOW - 1, ARM_LOW + NUT_H)]
    return s.cut(*cut).clean()


def plate():
    r, a = 65., np.radians(np.linspace(-14., 78., 24))
    fan = cq.Workplane(origin=(0, 0, PLATE_LOW)).polyline(
        [(0, 0), *[(r * np.cos(t), r * np.sin(t)) for t in a]]).close().extrude(PLATE).val()
    s = fan.fuse(_cyl(15., PLATE_LOW, ARM_LOW), _box(-25., 0, -20., 14., PLATE_LOW, ARM_LOW),
                 _box(-1., 16., -20., 0, PLATE_LOW, ARM_LOW))
    cut = []
    for q, ring in STOPS.items():
        t = np.radians(q)
        cut.append(_cyl(HOLE / 2, PLATE_LOW - 1, ARM_LOW + 1, RINGS[ring] * np.cos(t), RINGS[ring] * np.sin(t)))
        word = cq.Workplane(origin=(0, 0, ARM_LOW - .6)).text(str(q), 3.6, 2., kind='bold', combine=False)
        cut += [w.translate((61., 0, 0)).rotate((0, 0, 0), (0, 0, 1), q) for w in word.vals()]
    for x, y in FIXED_SCREWS:
        cut += [_cyl(HOLE / 2, PLATE_LOW - 1, ARM_LOW + 1, x, y),
                *_nut_from_below(x, y, PLATE_LOW - 1, PLATE_LOW + NUT_H)]
    return s.cut(*cut).clean()


def cap():
    """Flat, same for both rows. The slit shows the last 1.2 of wire at the stop."""
    s = _box(0, PAD_U, -CAP_V, CAP_V, 0, CAP_T)
    return s.cut(_cyl(HOLE / 2, -1, 9, SCREW_U), _box(9.7, 20, -1.2, 1.2, -1, 9),
                 _box(routes.CLAMP, STRIP, -ROW / 2, ROW / 2, -1, 9)).clean()


@lru_cache(maxsize=1)
def lengths():
    """Free length of each wire, and the length to cut. Read from the solved wires."""
    from slim.wiring import shapes
    x = shapes._data()[f'{JOINT}.nodes'][0]
    free = np.linalg.norm(np.diff(x, axis=1), axis=2).sum(1)
    return free, free + 2 * STRIP


def cutter():
    """Cutting board with a hard stop. Cut each wire flush at the open end."""
    cut = lengths()[1]
    s = _box(-4., 48., -8., 8., 0, 3.)
    grooves = []
    for i, L in enumerate(cut):
        y = (i - 1.5) * 4.
        grooves += [_box(0, L, y - .45, y + .45, 1.8, 4), _box(L, 60, y - 1.6, y + 1.6, 1.8, 4)]
        grooves += [_box(-3.2 + .75 * k, -2.8 + .75 * k, y - .8, y + .8, 2.4, 4) for k in range(i + 1)]
    return s.cut(*grooves).clean()


BUILD = dict(plate=plate, fixed_post=fixed_post, arm=arm, moving_post=moving_post, cap=cap, cutter=cutter)
COUNT = {**dict.fromkeys(BUILD, 1), 'cap': 2}


@lru_cache(maxsize=1)
def solids():
    out = {}
    for name, build in BUILD.items():
        s = build()
        if len(s.Solids()) != 1:
            raise ValueError(f'{name} came out as {len(s.Solids())} solids')
        out[name] = s.Solids()[0]
    return out


def cap_place(side, q=0.):
    T = clamp_frame(side)
    T[2, 3] = TOP + routes.OD                     # resting on 0.63 wires
    return T if side == 'fixed' else second(q) @ T


def assembly(q=0.):
    """Name to placed solid in jig axes. Without the cutting board."""
    s = solids()
    return dict(plate=s['plate'], fixed_post=s['fixed_post'], arm=s['arm'].moved(matrix(turn(q))),
                moving_post=s['moving_post'].moved(matrix(second(q))),
                cap_fixed=s['cap'].moved(matrix(cap_place('fixed'))),
                cap_moving=s['cap'].moved(matrix(cap_place('moving', q))))


def screw_places(q=0.):
    """Name to (length, frame under the head with Z out of the head, nut distance or None)."""
    def at(x, y, z, T=np.eye(4)):
        M = np.eye(4)
        M[:3, 3] = x, y, z
        return T @ M
    out = {f'fixed_{i}': (14, at(x, y, ARM_LOW + FOOT), FOOT + PLATE - NUT_H) for i, (x, y) in enumerate(FIXED_SCREWS)}
    y0 = second()[0, 3]
    out |= {f'moving_{i}': (14, at(y0 + MOVING_Y, x, ARM_TOP + FOOT, turn(q)), FOOT + ARM - NUT_H)
            for i, x in enumerate(MOVING_SCREWS)}
    for side in ('fixed', 'moving'):
        out[f'cap_{side}'] = (18, cap_place(side, q) @ at(SCREW_U, 0, CAP_T), TOP + routes.OD + CAP_T - NUT_ROOF)
    if q in STOPS:
        # The pin stands on the table, so its head sits a little above the arm.
        out['pin'] = (18, at(RINGS[STOPS[q]], 0, PLATE_LOW + 18, turn(q)), None)
    return out


def hardware(q=0.):
    """Nominal screws and locknuts, plain cylinders and hexes."""
    out = {}
    for name, (length, T, nut) in screw_places(q).items():
        s = _cyl(1.5, -length, .1).fuse(_cyl(2.75, 0, HEAD_H))
        out[f'screw_{name}'] = s.moved(matrix(T))
        if nut is not None:
            out[f'nut_{name}'] = _hex(5.5, -nut - 4, -nut).cut(_cyl(1.5, -40, 1)).moved(matrix(T))
    return out


def place(x, q=0., side='fixed'):
    """Points in the first motor's drive frame, to jig axes. For 'moving', the second motor's."""
    y = np.asarray(x) @ J.T
    if side == 'fixed':
        return y
    T = second(q)
    return y @ T[:3, :3].T + T[:3, 3]
