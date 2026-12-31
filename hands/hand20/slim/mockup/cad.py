"""HAND20 Slim passive fit mockup: 20 hand-moved hinges on the real Slim axes.

Every hinge is a printed fork and tongue on one M3 screw and locknut. Stops are
part of the slot floor. Nothing here takes a motor, a wire or a metal part.
Shapes are local to their Slim link frame (mm, +Y distal, +Z dorsal) and are
placed by frames.py. fit.json holds the print fits.
"""
from __future__ import annotations

import json
from dataclasses import dataclass, field
from functools import lru_cache
from math import cos, hypot, pi, radians, sin, sqrt

import cadquery as cq
import numpy as np
from OCP.gp import gp_Trsf
from OCP.OSD import OSD_Parallel, OSD_ThreadPool

import frames as K

# One core is plenty, OpenCascade would otherwise take all of them.
OSD_Parallel.SetUseOcctThreads_s(True)
OSD_ThreadPool.DefaultPool_s().Init(1)

FIT = json.loads((K.HERE / 'fit.json').read_text())
W, RI, RC, RP = (FIT[k] for k in ('half_width', 'inradius', 'circumradius', 'pocket_radius'))
TH = FIT['tongue'] / 2
SH = TH + FIT['side_gap']
DISC, TAB = FIT['disc'], FIT['tab']
B = 70.                       # larger than any link, for cutting tools
FOOT = 8.4                    # flat end of a knuckle that prints standing
WEDGE_SLACK = 4.              # degrees left between bodies at the stop
HEAD_SEAT, NUT_SEAT = 6.6, 5.2          # bend hinges, |x| of the clamped faces
BASE_HEAD, BASE_NUT = 4.2, 3.6          # base pivots, above and below the lap
BACK, FRONT = 10.2, -10.5               # palm skin planes, as the Slim palm
WRIST_Y = (-25., 3.2)
JOIN_X, JOIN_HEAD, JOIN_NUT = 14., -4., 7.6
STAND_T = 6.
LETTER = dict(index='I', middle='M', ring='R', little='L', thumb='T')


@dataclass
class Piece:
    name: str
    link: str
    shape: cq.Shape
    down: np.ndarray          # rotation that puts the print face on the bed
    mark: str = ''
    note: str = ''


@dataclass
class Screw:
    """M3 socket screw. Local +Z runs from the head seat to the tip."""
    name: str
    link: str                 # link that holds head and nut (nut link in nut_link)
    T: np.ndarray
    length: float
    nut: float                # distance from head seat to nut seat
    nut_link: str = ''
    joint: str = field(default='')
    washer: float = 0.        # under-head DIN 433 washer thickness (0.50 mm on 15 flexion hinges)


# ---- small solids ----------------------------------------------------------

def place(s: cq.Shape, T: np.ndarray) -> cq.Shape:
    t = gp_Trsf()
    t.SetValues(*np.asarray(T, float)[:3].ravel().tolist())
    return s.moved(cq.Location(t))


def box(x0, x1, y0, y1, z0, z1):
    return cq.Solid.makeBox(x1 - x0, y1 - y0, z1 - z0, cq.Vector(x0, y0, z0))


def cx(r, x0, x1, y=0., z=0.):
    return cq.Solid.makeCylinder(r, x1 - x0, cq.Vector(x0, y, z), cq.Vector(1, 0, 0))


def cz(r, z0, z1, x=0., y=0.):
    return cq.Solid.makeCylinder(r, z1 - z0, cq.Vector(x, y, z0), cq.Vector(0, 0, 1))


def prism(pts, x0, x1):
    """Polygon in (y, z), extruded along x."""
    return cq.Workplane('YZ', origin=(x0, 0, 0)).polyline(pts).close().extrude(x1 - x0).val()


def plan(pts, z0, z1, r=0.):
    w = cq.Wire.makePolygon([cq.Vector(x, y, z0) for x, y in pts], close=True)
    if r:
        w = w.fillet2D(r, w.Vertices())
    return cq.Solid.extrudeLinear(w, [], cq.Vector(0, 0, z1 - z0))


def hexagon(af, z0, z1, turn=0.):
    r = af / sqrt(3)
    return plan([(r * cos(radians(turn + 60 * i)), r * sin(radians(turn + 60 * i))) for i in range(6)], z0, z1)


def sector(a0, a1, x0, x1, r=12.):
    n = max(2, int((a1 - a0) / 30) + 1)
    a = np.radians(np.linspace(a0, a1, n + 1))
    k = r / cos((a[1] - a[0]) / 2)
    return prism([(0, 0), *((k * cos(t), k * sin(t)) for t in a)], x0, x1)


def ring_sector(r0, r1, a0, a1, z0, z1):
    """Angles in the XY plane from +X."""
    n = max(2, int((a1 - a0) / 30) + 1)
    a = np.radians(np.linspace(a0, a1, n + 1))
    k = (r1 + 1) / cos((a[1] - a[0]) / 2)
    pie = plan([(0, 0), *((k * cos(t), k * sin(t)) for t in a)], z0, z1)
    return pie.intersect(cz(r1, z0, z1)).cut(cz(r0, z0 - 1, z1 + 1))


def one(s: cq.Shape, name='part') -> cq.Shape:
    solids = [x for x in s.clean().Solids()]
    if len(solids) != 1:
        raise ValueError(f'{name}: {len(solids)} solids, volumes {[round(x.Volume(), 2) for x in solids]}')
    return solids[0]


# ---- outer form ------------------------------------------------------------

def section(y, a, p=RI, bed=1, roll=0.):
    """Closed XZ outline. The bed side has a 45 degree facet that runs into an
    arc, so it prints without support. The other side has plain round corners."""
    d = RI
    s = min(1., a / 9., (d + p) / 15.)
    c, rd, rp, q = 1.2 * s, 8. * s, 7. * s, sqrt(.5)
    z1, zo = d - c - q * rd, -p
    e = radians(22.5)
    half = [(a - c - (1 - q) * rd, d), (a - (1 - q) * rd, d - c),
            (a - rd + rd * cos(e), z1 + rd * sin(e)), (a, z1),
            (a, zo + rp), (a - rp * (1 - q), zo + rp * (1 - q)), (a - rp, zo)]
    t = radians(roll)

    def P(x, z):
        z *= bed
        return cq.Vector(x * cos(t) + z * sin(t), y, -x * sin(t) + z * cos(t))

    R, L = [P(x, z) for x, z in half], [P(-x, z) for x, z in half]
    line, arc = cq.Edge.makeLine, cq.Edge.makeThreePointArc
    return cq.Wire.assembleEdges([
        line(L[0], R[0]), line(R[0], R[1]), arc(R[1], R[2], R[3]), line(R[3], R[4]),
        arc(R[4], R[5], R[6]), line(R[6], L[6]), arc(L[6], L[5], L[4]), line(L[4], L[3]),
        arc(L[3], L[2], L[1]), line(L[1], L[0])])


def loft(rows, ruled=True):
    return cq.Solid.makeLoft(rows, ruled)


def smooth(t):
    t = min(max(t, 0.), 1.)
    return t * t * t * (t * (6 * t - 15) + 10)


# ---- hinge -----------------------------------------------------------------
# Hinge frame: axis on X, fork body toward -Y, tongue body toward +Y, palm -Z.

def lobe(x0, x1, facets):
    """Round knuckle, flattened to the bone depth. facets are bed-side corners."""
    end = FOOT if len(facets) == 2 else RC       # two facets: this end stands on the bed
    s = cx(RC, x0, x1).intersect(box(x0, x1, -RC, end, -RI, RI))
    for sy, sz, *deep in facets:
        k = deep[0] if deep else RI + sqrt(RC**2 - RI**2)
        s = s.cut(prism([(sy * k, 0), (sy * B, 0), (sy * B, sz * B), (0, sz * B), (0, sz * k)], x0 - 1, x1 + 1))
    return s


def wedge(side, alpha, x0, x1):
    """Palm-side space next to a body whose palm face leaves the axis at alpha."""
    a = radians(alpha)
    return prism([(0, 0), (side * B * cos(a), -B * sin(a)), (side * B, -B * 1.2), (0, -B * 1.2)], x0, x1)


def fork(s, alpha, head, facets, vertex=90., far=0.):
    """Cut the fork half of a hinge into a body that lies toward -Y."""
    a0, a1 = FIT['stop_sector_deg']
    end = box(-B, B, 0, B, -B, B)
    ears = end.fuse(wedge(-1, alpha, -B, B)).cut(lobe(-B, B, facets))
    keep = box(-SH, SH, -B, B, -B, B)
    s = s.cut(ears.cut(keep))
    tooth = sector(a0, a1, -SH, SH).cut(cx(FIT['stop_inner'] + FIT['stop_gap'], -SH - 1, SH + 1))
    slot = end.fuse(wedge(-1, alpha, -B, B), cx(RP, -B, B)).intersect(keep).cut(tooth)
    s = s.cut(slot)
    # Axle, head recess and nut pocket. The nut points a corner at the roof.
    s = s.cut(cx(FIT['hole'] / 2, -B, B))
    X = np.array([[0, 0, 1, 0], [1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 0, 1.]])     # local z -> x
    nut = place(hexagon(FIT['nut_af'], NUT_SEAT, B, vertex), X)
    bore = cx(FIT['head_bore'] / 2, HEAD_SEAT, B)
    return s.cut(flip(bore) if head < 0 else bore).cut(nut if head < 0 else flip(nut))


def flip(s):
    return s.mirror('YZ')


def tongue(s, alpha, limits, facets):
    """Cut the tongue half into a body that lies toward +Y."""
    lo, hi = limits
    a0, a1 = FIT['stop_sector_deg']
    m = FIT['stop_past_limit_deg']
    keep = box(-TH, TH, -B, B, -B, B)
    end = box(-B, B, -B, 0, -B, B).fuse(wedge(1, alpha, -B, B))
    s = s.cut(end.fuse(cx(RP, -B, B)).cut(keep))
    notch = sector(a0 + lo - m, a1 + hi + m, -TH, TH).cut(cx(FIT['stop_inner'], -TH - 1, TH + 1))
    mid = end.intersect(keep).cut(lobe(-B, B, facets)).fuse(notch)
    return s.cut(mid).cut(cx(FIT['hole'] / 2, -B, B))


def split(limits, fork_max=90., tongue_max=60.):
    """Share the palm-side opening of one hinge between fork and tongue."""
    room = 180 - limits[1] - FIT['stop_past_limit_deg'] - WEDGE_SLACK
    f = min(room / 2, fork_max)
    t = min(room - f, tongue_max)
    return min(room - t, fork_max), t


def limits(j):
    return tuple(K.JOINTS[j]['limits'])


def head_side(digit):
    """Screw heads face away from the middle of the hand."""
    return 1 if digit in ('ring', 'little') else -1


TURN = K.rot((0, 0, 1), 180)
DORSAL_DOWN, PALM_DOWN, STAND_UP = K.rot((0, 1, 0), 180), np.eye(4), K.rot((1, 0, 0), 90)


def mark(s, text, digit, y, z=0., size=4.2):
    """ID on the nut side, cut 0.5 deep into the vertical print wall."""
    x = -head_side(digit)
    t = cq.Workplane('XY').text(text, size, 1.2, combine=False).val()
    # Text +Y runs along the bone, face normal along +-X.
    R = np.array([[0, 0, x, x * (W - .5)], [0, 1, 0, y], [-x, 0, 0, z], [0, 0, 0, 1.]])
    return s.cut(place(t, R))


# ---- finger and thumb links ------------------------------------------------

def bone(digit, near, far):
    """Bend to bend. Tongue at the near axis, fork at the far one."""
    i = {'mcp': 0, 'pip': 1}[near.split('_')[1]] if digit != 'thumb' else 1
    span = K.DATA['lengths'][digit][i]
    waist = .9 * min(1., max(0., (span - 28.) / 16.))
    rows = []
    ramp = np.linspace(8., min(18., span / 2), 6)
    ys = [-11., *ramp, *(span - ramp), span + 11.] if waist else [-11., span + 11.]
    for y in sorted({round(float(y), 6) for y in ys}):
        rows.append(section(y, W - waist * smooth((min(y, span - y) - 8.) / 10.)))
    s = loft(rows)
    s = tongue(s, split(limits(near), 45. if near.endswith('mcp') and digit != 'thumb' else 90.)[1], limits(near), [(-1, 1)])
    s = place(s, K.shift(0, -span, 0))
    s = fork(s, split(limits(far))[0], head_side(digit), [(1, 1)])
    s = place(s, K.shift(0, span, 0))
    text = f"{LETTER[digit]}{2 if near.endswith('mcp') and digit != 'thumb' else 3}"
    return mark(s, text, digit, (RP + span - 3.6) / 2), text


PAD = dict(index=8.2, middle=8.3, ring=8.0, little=7.7, thumb=8.8)


def _superellipse_wire(y: float, hw: float, z_dn: float, z_up: float,
                       n_dorsal: float = 2.2, n_palmar: float = 2.1, samples: int = 28) -> cq.Wire:
    """Closed smooth XZ cross-section wire at station y (reuses slim.mechanical_shell when available)."""
    try:
        from slim.mechanical_shell import soft_ellipse_wire
        return soft_ellipse_wire(y, -hw, hw, z_dn, z_up, n_dorsal=n_dorsal, n_palmar=n_palmar, samples=samples)
    except Exception:
        zm = 0.5 * (z_dn + z_up)
        rz = max(0.14, 0.5 * (z_up - z_dn))
        rx = max(0.30, hw)
        pts = []
        for k in range(samples):
            th = 2.0 * pi * k / samples
            c, s = cos(th), sin(th)
            n = n_dorsal if s >= 0 else n_palmar
            x = (1.0 if c >= 0 else -1.0) * rx * (abs(c) ** (2.0 / n))
            z = zm + (1.0 if s >= 0 else -1.0) * rz * (abs(s) ** (2.0 / n))
            pts.append(cq.Vector(x, y, z))
        return cq.Wire.makePolygon(pts, close=True)


def _tip_option_c(digit: str, near: str, short: float = 0.):
    """Option C swept finger tip: reuses qualification/passive_tips tongue/flare/bed geometry past y<=10.6,
    lofts verified Option C outer silhouette past y~11 mm for support-free upright printing."""
    prof = K.DATA['tip_profile_c'][digit]
    L_ref = float(prof['L3_mm'])
    L = K.DATA['lengths'][digit][2] - short
    apex_z = float(prof['apex_z_mm'])
    y_root = 11.0
    scale_y = (L - y_root) / max(1.0, L_ref - y_root)

    first_st = prof['stations'][0]
    wires = [
        _superellipse_wire(8.5, first_st[3], first_st[2], first_st[1]),
    ]
    for y_s, zd, zp, hw in prof['stations']:
        y_mapped = y_root + (y_s - y_root) * scale_y
        if y_mapped >= L - 0.05:
            continue
        wires.append(_superellipse_wire(y_mapped, hw, zp, zd))
    wires.append(_superellipse_wire(L, 0.35, apex_z - 0.14, apex_z + 0.14))

    body = cq.Solid.makeLoft(wires, ruled=True)
    # Reuse qualification/passive_tips/cad.py _apply_tongue (identical DIP hinge, stops, Ø3.4 bore,
    # 49-deg self-supporting proximal flank flare, and flat BED_Y=-6.05 land for upright printing).
    try:
        from qualification.passive_tips.cad import _apply_tongue
        s = _apply_tongue(body, near)
    except Exception:
        # Standalone fallback matching qualification/passive_tips/cad.py
        tongue_blank = lobe(-TH, TH, [(-1, 1)]).fuse(box(-TH, TH, 0.0, 10.6, -RI + 0.5, RI - 1.2))
        s = body.fuse(tongue_blank)
        s = tongue(s, split(limits(near))[1], limits(near), [(-1, 1)])
        y_base, slope = RP - 0.05, 1.15
        for sx in (1.0, -1.0):
            pts = [(sx * TH, y_base), (sx * TH, -B), (sx * B, -B), (sx * B, y_base + (B - TH) / slope)]
            s = s.cut(cq.Workplane('XY', origin=(0, 0, -B)).polyline(pts).close().extrude(2 * B).val())
        s = s.cut(box(-B, B, -B, -6.05, -B, B))
    return s, f'{LETTER[digit]}4'


def tip(digit, near, short=0.):
    """Last bone. Uses verified Option C silhouette on live Option C fingers; preserves thumb & historic s0.2."""
    if digit != 'thumb' and K.DATA and 'tip_profile_c' in K.DATA and digit in K.DATA['tip_profile_c']:
        return _tip_option_c(digit, near, short)
    L = K.DATA['lengths'][digit][2] - short
    pad, nose, y0 = PAD[digit] - .3 * short, 6.5, 9.

    def at(y, v=1.):
        # One straight taper into a round nose, no waist behind the pad.
        u = max(0., (y - y0) / (L - y0))
        a, p = 10.7 + (pad - 3.1 - 10.7) * u, 8.2 + (4.9 - 8.2) * u
        return section(y, 3.6 + (a - 3.6) * v, 1.4 + (p - 1.4) * v)

    s = loft([at(-11.), at(y0), *(at(L - nose * (1 - sin(radians(t))), cos(radians(t)))
                                  for t in (0, 10, 20, 30, 40, 50, 60, 69, 77, 84, 90))])
    s = s.cut(prism([(L - 7.6, RI), (L + 6, RI - 13.6), (L + 6, RI + 2), (L - 7.6, RI + 2)], -B, B))
    s = tongue(s, split(limits(near))[1], limits(near), [(-1, 1)])
    return mark(s, f'{LETTER[digit]}4', digit, 13.6, size=4.), f'{LETTER[digit]}4'


# ---- base pivots, shared by the four spreads and the opposition --------------

def lap(joint):
    """Height of the lap face above the pivot frame origin."""
    if joint.startswith('thumb'):
        return 2.
    return min(2., BACK - 3.3 - BASE_HEAD - np.array(K.JOINTS[joint]['origin'])[2, 3])


def peg_angle(joint):
    return 270.


def tab_tools(joint, z):
    """Groove for the stop peg, axle and nut pocket below lap height z."""
    lo, hi = limits(joint)
    r0, r1, h = FIT['peg']
    w, m, a = FIT['peg_half_deg'], FIT['stop_past_limit_deg'], peg_angle(joint)
    groove = ring_sector(r0 - .3, r1 + .3, a - w + lo - m, a + w + hi + m, z - h - .4, z + 1)
    nut = hexagon(FIT['nut_af'], z - B, z - BASE_NUT)
    return groove, cz(FIT['hole'] / 2, z - B, z + B), nut


def bridge(D, d, z, up):
    """Two thin steps so the small hole starts on bridges, not in the air."""
    s = box(-D / 2, D / 2, -d / 2, d / 2, 0, .2).fuse(box(-d / 2, d / 2, -d / 2, d / 2, 0, .4))
    if up < 0:
        s = s.mirror('XY')
    return place(s, K.shift(0, 0, z))


def knuckle(digit):
    """Spread link: lap tab under the palm shelf, fork for the MCP."""
    j, z = f'{digit}_spread', lap(f'{digit}_spread')
    y = K.DATA['spread_offset']
    s = loft([section(t, W, bed=-1) for t in (5., y + 11.)])
    s = s.cut(cz(DISC + .4, z, B))
    s = place(s, K.shift(0, -y, 0))
    s = fork(s, split(limits(f'{digit}_mcp'), 45.)[0], head_side(digit), [(1, -1)])
    s = place(s, K.shift(0, y, 0))
    s = s.fuse(cz(TAB, -RI, z), box(-TAB, TAB, 0, 12.5, -RI, z))
    for t in tab_tools(j, z):
        s = s.cut(t)
    s = s.cut(bridge(FIT['nut_af'], FIT['hole'], z - BASE_NUT, 1))
    return mark(s, f'{LETTER[digit]}1', digit, 9.2, -1., 4.), f'{LETTER[digit]}1'


def opposition():
    """Thumb base link: lap tab under the thumb shelf, tongue for the CMC."""
    j = 'thumb_opposition'
    z = lap(j)
    _, y, dz = K.DATA['cmc_offset']
    al = split(limits('thumb_cmc'), 45., 60.)[1]
    lift = z - dz                       # bed plane seen from the CMC axis
    env = loft([section(t, W, bed=1) for t in (-11., 24.)])
    env = env.cut(box(-B, B, y - dz, B, -B, B))
    # Hinge frame has the tongue body on +Y, here it points back to the palm.
    root = env.fuse(box(-TAB, TAB, 4.65, 24., 0, lift))
    k = 11.2        # deeper bed facet, clears the cross link at full extension
    t = tongue(root, al, limits('thumb_cmc'), [(-1, 1, k)])
    # The foot carries that facet down to the bed.
    t = t.fuse(prism([(4.65, lift), (lift - k, lift), (8. - k, 8.), (4.65, 8.)], -TH, TH))
    s = place(t, K.shift(0, y, dz) @ TURN)
    s = s.intersect(box(-B, B, 0, B, -B, z))
    s = s.fuse(cz(TAB, z - 10.5, z))
    for tool in tab_tools(j, z):
        s = s.cut(tool)
    return mark(s, 'T1', 'thumb', 9.5, -3.4, 4.), 'T1'


def cross():
    """T2. Form the distal fork in the physical MCP frame, including its fixed lift."""
    span = K.DATA['lengths']['thumb'][0]
    M = np.array(K.JOINTS['thumb_mcp']['origin'])
    far = 14.4 - span

    def distal_section(y):
        return place(section(y, W), M)

    # The CMC ears stay square to the print bed. Blend into the inclined
    # far fork without touching either hinge's axle, stops or nut seat.
    s = loft([section(-11., W), section(10., W), distal_section(far), distal_section(11.)])
    f, _ = split(limits('thumb_cmc'), 45., 60.)
    s = place(fork(place(s, TURN), f, -head_side('thumb'), [(1, 1), (1, -1)], vertex=0.), TURN)
    s = place(s, np.linalg.inv(M))
    s = fork(s, split(limits('thumb_mcp'))[0], head_side('thumb'), [], vertex=0.)
    s = place(s, M)
    return mark(s, 'T2', 'thumb', 8.0, 0, 4.), 'T2'


# ---- palm, wrist, stand ----------------------------------------------------

OUTLINE_BASE = [(-30, 3.2), (30, 3.2), (35.5, 13), (41, 27), (45.5, 40), (48., 52), (38.2, 53.5),
                (26., 55), (15.2, 63.5), (-8.3, 68), (-31.7, 65.5), (-42.2, 65), (-41., 50), (-37.5, 37), (-36, 14)]
GUARD_XY_BASE = ((-22., 3.2), (23., 3.2), (-21., 44.), (30., 31.))  # baseline Slim cover screws
_BASE_SPREAD_Y0 = {
    'index_spread': 68.55,
    'middle_spread': 70.763655,
    'ring_spread': 66.268653,
    'little_spread': 55.435120,
}


def finger_dy() -> dict[str, float]:
    """Signed Y shift (mm) of each finger spread base vs s0.2 baseline (matches slim/palm.py)."""
    if K.DATA and 'finger_dy' in K.DATA:
        return {k: float(v) for k, v in K.DATA['finger_dy'].items()}
    out = {}
    for joint, y0 in _BASE_SPREAD_Y0.items():
        dy = float(K.JOINTS[joint]['origin'][1][3]) - y0
        out[joint] = 0. if abs(dy) < 1e-4 else round(dy, 4)
    return out


def guard_xy() -> tuple[tuple[float, float], ...]:
    """Four dorsal guard screw centres (world XY mm); tracks slim/palm.py guard_xy() parametrically."""
    if K.DATA and 'guard_xy' in K.DATA:
        return tuple((float(x), float(y)) for x, y in K.DATA['guard_xy'])
    g0, g1, g2, (x3, y3) = GUARD_XY_BASE
    g4_dy = round(max(-3.5, min(0., finger_dy()['little_spread'])), 4)
    return (g0, g1, g2, (x3, round(y3 + g4_dy, 4)))


def palm_outline() -> list[tuple[float, float]]:
    """Palm plan outline; distal knuckle ridge tracks proximal finger-spread rack shifts."""
    dy = finger_dy()
    di, dm, dr, dl = dy['index_spread'], dy['middle_spread'], dy['ring_spread'], dy['little_spread']
    return [
        (-30, 3.2), (30, 3.2), (35.5, 13), (41, 27), (45.5, 40),
        (48., 52 + dl), (38.2, 53.5 + dl), (26., 55 + dl),
        (15.2, 63.5 + dr), (-8.3, 68 + dm), (-31.7, 65.5 + di), (-42.2, 65 + di),
        (-41., 50), (-37.5, 37), (-36, 14),
    ]


OUTLINE = OUTLINE_BASE
GUARD_XY = GUARD_XY_BASE


def base_frames():
    return {n: np.array(j['origin']) for n, j in K.JOINTS.items() if j['parent'] == 'palm'}


def palm():
    s = plan(palm_outline(), FRONT, BACK, 4.)
    bases = base_frames()
    for n, T in bases.items():
        z = lap(n)
        shelf = cz(DISC, z, 24.)
        if not n.startswith('thumb'):
            shelf = shelf.fuse(box(-10.6, 10.6, -12, 0, z, 24.))
        s = s.fuse(place(shelf, T).intersect(box(-B, B, -B, 2 * B, FRONT, BACK)))
    # Dorsal rim, 45 degrees, prints on the bed.
    s = s.clean()
    rim = [e for e in s.Edges() if abs(e.BoundingBox().zmin - BACK) < 1e-4 and abs(e.BoundingBox().zmax - BACK) < 1e-4]
    s = s.chamfer(1.6, None, rim)
    for n, T in bases.items():
        z = lap(n)
        if n.startswith('thumb'):
            lo, hi = limits(n)
            # Link direction is +Y at zero and turns toward +X with opposition.
            a0, a1 = 90 - hi - 38, 90 - lo + 38
            free = ring_sector(1., 60., a0, a1, -B, z)
            near = ring_sector(1., 21., a0 - 24, a1 + 24, -B, z)
            # The palm rises with the thumb when the CMC bends backward.
            rise, r0 = 14., 23.
            lift = ring_sector(r0, 62., a0, a1, z - .01, z + rise).cut(
                cq.Solid.makeCone(r0, r0 + rise / .32, rise, cq.Vector(0, 0, z), cq.Vector(0, 0, 1)))
            # Only the radial strip gives way. The Slim palm box stays whole.
            strip = lambda x: place(box(-B, x, -B, 2 * B, -B, B), np.linalg.inv(T))
            cut = cz(12.9, -B, z).fuse(free.fuse(near).intersect(strip(-12.)), lift.intersect(strip(-12.)))
        else:
            cut = cz(TAB + .6, -B, z).fuse(box(-11.9, 11.9, 0, 30, -B, z))
        s = s.cut(place(cut, T))
        s = s.cut(place(cz(FIT['hole'] / 2, -B, B).fuse(cz(FIT['head_bore'] / 2, z + BASE_HEAD, B)), T))
        if not n.startswith('thumb'):
            s = s.cut(place(bridge(FIT['head_bore'], FIT['hole'], z + BASE_HEAD, -1), T))
        r0, r1, h = FIT['peg']
        a, w = peg_angle(n), FIT['peg_half_deg']
        s = s.fuse(place(ring_sector(r0, r1, a - w, a + w, z - h, z + 1), T))
    for sx in (-1, 1):
        s = s.cut(place(cz(FIT['hole'] / 2, 0, 20), K.shift(sx * JOIN_X, 0, 0) @ K.rot((1, 0, 0), -90)))
        a = FIT['nut_af'] / 2
        slot = [(-a, -B), (a, -B), (a, a / sqrt(3)), (0, 2 * a / sqrt(3)), (-a, a / sqrt(3))]
        w = cq.Workplane('XZ', origin=(sx * JOIN_X, JOIN_NUT, 0)).polyline(slot).close().extrude(-4.4).val()
        s = s.cut(w)
    for x, y in guard_xy()[2:]:
        s = s.cut(cz(.85, BACK - 5, BACK + 1, x, y))
    t = cq.Workplane('XY').text('FIT ONLY', 7., 2., combine=False).val().mirror('YZ')
    s = s.cut(place(t, K.shift(8., 29., FRONT - 1.4)))
    t = cq.Workplane('XY').text('NO MOTORS', 5., 2., combine=False).val().mirror('YZ')
    return s.cut(place(t, K.shift(8., 20., FRONT - 1.4)))


def rounded(y0, y1, w, h, r):
    p = cq.Workplane('XZ', origin=(0, y0, 0)).rect(w, h).extrude(-(y1 - y0))
    return p.edges('|Y').fillet(r).val()


def wrist():
    """Crease outline 60 x 29 R9.5 and the four-screw arm face of the Slim palm."""
    y0, y1 = WRIST_Y
    s = rounded(y0, y1, 60., 29., 9.5)
    rim = [e for e in s.Edges() if e.BoundingBox().ymin > y1 - 1e-4]
    s = s.chamfer(2.2, None, rim)
    Y = K.rot((1, 0, 0), -90)           # local +z -> +y
    for sx in (-1, 1):
        s = s.cut(place(cz(FIT['hole'] / 2, -B, B), K.shift(sx * JOIN_X, 0, 0) @ Y))
        s = s.cut(place(cz(FIT['head_bore'] / 2, y0 - 1, JOIN_HEAD), K.shift(sx * JOIN_X, 0, 0) @ Y))
        s = s.cut(place(bridge(FIT['head_bore'], FIT['hole'], JOIN_HEAD, 1), K.shift(sx * JOIN_X, 0, 0) @ Y))
        for sz in (-1, 1):
            s = s.cut(place(cz(FIT['hole'] / 2, y0 - 1, y0 + 14), K.shift(sx * 18, 0, sz * 8) @ Y))
            a = FIT['nut_af'] / 2
            s = s.cut(box(sx * 18 - a, sx * 18 + a, y0 + 4.4, y0 + 8.8, *sorted((sz * (8 - 2 * a / sqrt(3)), sz * 20))))
    return s


def stand():
    """Desk foot on the same four-screw arm pattern."""
    y1 = WRIST_Y[0]
    s = rounded(y1 - STAND_T, y1, 110., 90., 14.)
    Y = K.rot((1, 0, 0), -90)
    for x in (-18, 18):
        for z in (-8, 8):
            s = s.cut(place(cz(FIT['hole'] / 2, y1 - 20, y1 + 1).fuse(cz(FIT['head_bore'] / 2, y1 - 20, y1 - 2.6)), K.shift(x, 0, z) @ Y))
    for sx in (-1, 1):                  # keep the wrist screws reachable
        s = s.cut(place(cz(FIT['head_bore'] / 2, y1 - 20, y1 + 1), K.shift(sx * JOIN_X, 0, 0) @ Y))
    return s


GAUGE_SLOTS, GAUGE_NUTS, GAUGE_HOLES = (6.6, 6.8, 7.0), (5.6, 5.7, 5.8), (3.3, 3.4, 3.5)


def gauge():
    """Three tongue slots above three nut pockets, small to large from the dot."""
    s = box(-33, 33, -6, 6, 0, 21)
    X = K.rot((1, 0, 0), 90)            # local +z -> -y, the front face
    for i, (w, af, h) in enumerate(zip(GAUGE_SLOTS, GAUGE_NUTS, GAUGE_HOLES)):
        x = -21. + 21 * i
        s = s.cut(box(x - w / 2, x + w / 2, -7, 7, 11, 22))
        s = s.cut(place(cz(h / 2, -7, 7).fuse(hexagon(af, 1.8, 7, 90)), K.shift(x, 0, 5.4) @ X))
    return s.cut(cz(1.5, 20.4, 22, -29.))


# ---- whole kit --------------------------------------------------------------

def _tip_down(digit: str) -> np.ndarray:
    """Print orientation for tip: upright (+Y -> +Z) for swept Option C fingers, dorsal-down for historic/thumb."""
    if digit != 'thumb' and K.DATA and 'tip_profile_c' in K.DATA and digit in K.DATA['tip_profile_c']:
        return STAND_UP
    return DORSAL_DOWN


def makers():
    """name -> (link, builder, print rotation, note)."""
    out = {'palm': ('palm', palm, DORSAL_DOWN, ''), 'wrist': ('palm', wrist, STAND_UP, ''),
           'stand': ('palm', stand, K.rot((1, 0, 0), -90), 'optional'),
           'gauge': ('palm', gauge, np.eye(4), 'gauge')}
    for d in K.FINGERS:
        out[f'{d}_1_knuckle'] = f'{d}_spread', lambda d=d: knuckle(d), PALM_DOWN, ''
        out[f'{d}_2_proximal'] = f'{d}_mcp', lambda d=d: bone(d, f'{d}_mcp', f'{d}_pip'), DORSAL_DOWN, ''
        out[f'{d}_3_middle'] = f'{d}_pip', lambda d=d: bone(d, f'{d}_pip', f'{d}_dip'), DORSAL_DOWN, ''
        out[f'{d}_4_tip'] = f'{d}_dip', lambda d=d: tip(d, f'{d}_dip'), _tip_down(d), ''
    out['thumb_1_base'] = 'thumb_opposition', opposition, DORSAL_DOWN, ''
    out['thumb_2_cross'] = 'thumb_cmc', cross, STAND_UP, ''
    out['thumb_3_proximal'] = 'thumb_mcp', lambda: bone('thumb', 'thumb_mcp', 'thumb_ip'), DORSAL_DOWN, ''
    out['thumb_4_tip'] = 'thumb_ip', lambda: tip('thumb', 'thumb_ip'), DORSAL_DOWN, ''
    for d in K.DIGITS:
        last = 'thumb_ip' if d == 'thumb' else f'{d}_dip'
        out[f'{d}_4_short'] = last, lambda d=d, last=last: tip(d, last, K.DATA['tip_allowance']), _tip_down(d), 'optional'
    return out


def piece(name) -> Piece:
    link, make, down, note = makers()[name]
    made = make()
    shape, text = made if isinstance(made, tuple) else (made, '')
    return Piece(name, link, one(shape, name), down, text, note)


def screws() -> tuple[Screw, ...]:
    """Every fastener in its holding link's frame (matches approved bom.csv: 18+0.5w / 14 / 18 / 12)."""
    out = []
    DOWN = K.rot((1, 0, 0), 180)
    for n, j in K.JOINTS.items():
        d = j['digit']
        if j['parent'] == 'palm':
            T = np.array(j['origin']) @ K.shift(0, 0, lap(n) + BASE_HEAD) @ DOWN
            out.append(Screw(f'{n}_screw', 'palm', T, 14., BASE_HEAD + BASE_NUT, n, n, washer=0.))
            continue
        # The fork holds screw and nut. It is the parent, except at the CMC.
        side = head_side(d)
        T = K.rot((0, 1, 0), -90 * side)
        T = K.shift(side * HEAD_SEAT, 0, 0) @ T
        link = n if n == 'thumb_cmc' else j['parent']
        if link != n:
            T = np.array(j['origin']) @ T
        spin = K.rot((0, 0, 1), 90 if n in ('thumb_cmc', 'thumb_mcp') else 0)
        out.append(Screw(f'{n}_screw', link, T @ spin, 18., HEAD_SEAT + NUT_SEAT, link, n, washer=0.50))
    Y = K.rot((1, 0, 0), -90)
    for sx in (-1, 1):
        out.append(Screw(f'wrist_screw_{"ab"[sx > 0]}', 'palm', K.shift(sx * JOIN_X, JOIN_HEAD, 0) @ Y @ K.rot((0, 0, 1), 90), 18., JOIN_NUT - JOIN_HEAD, 'palm', washer=0.))
        for sz in (-1, 1):
            out.append(Screw(f'stand_screw_{"ab"[sx > 0]}{"ab"[sz > 0]}', 'palm',
                             K.shift(sx * 18, WRIST_Y[0] - 2.6, sz * 8) @ Y @ K.rot((0, 0, 1), 90), 12., 7.0, 'palm', washer=0.))
    return tuple(out)


def screw_solids(s: Screw):
    """Head plus shank (with optional DIN 433 under-head washer), and DIN 985 nut."""
    w = s.washer
    bolt = cz(2.75, -3. - w, -w).fuse(cz(1.5, -w, s.length - w))
    if w > 0.:
        bolt = bolt.fuse(cz(3.0, -w, 0.).cut(cz(1.6, -w - .1, .1)))
    nut = hexagon(5.5, s.nut, s.nut + 4.).cut(cz(1.55, s.nut - 1, s.nut + 5))
    return place(bolt, s.T), place(nut, s.T)
