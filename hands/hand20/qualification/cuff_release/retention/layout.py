"""Study only: an open skirt in two strips and a drawcord with free ends for the unchanged wrist collar.

Nothing here is a production part. No build imports it, and it changes neither the collar nor the palm. Palm world mm,
+Y to the fingers, +Z back of the hand, thumb at -X.
"""
from __future__ import annotations
from functools import lru_cache
import cadquery as cq
import numpy as np
from .. import collar as C
from ..pattern import GUARD, LOOP

HERE = C.HERE / 'retention'
CORD, SKIRT, THREAD = .8, C.SKIRT, .15                 # drawcord, one layer of skirt under light pressure, thread on each face (assumed)
NEEDLE = (-3.2, -2.)                                   # Y of the zigzag's two needle rows, both inside the groove
BUNDLE = CORD + SKIRT + 2 * THREAD                     # cord on the palm side of the skirt's raw edge, thread over both
CHANNEL, SLOT = C.FLOOR_IN - C.HOLD, C.NECK_IN - C.RIM # depth of the closed groove, height of the slot out of it
FACE = C.NECK_IN - SKIRT                               # the skirt lies on the palm's neck: its outer face, inward from the 60 x 29 outline
Y_CORD, INSET = sum(C.GROOVE) / 2, C.NECK_IN + CORD / 2        # cord centre in the palm groove
X_CORD, Z_CORD = C.W / 2 - INSET, C.H / 2 - INSET
OPEN_Y = 45.                                           # both wrist openings end here. At 40 the cloth above them has to stretch too far, see opening.py
END, TAIL = 60., 15.                                   # each cord end past the knot when cut, and after trimming the tied knot
BOND_Y = 7.5                                           # middle of the skirt's bond line inside the glove
ENDS = dict(back=(3.65, 2.), palm=(-4.2, -2.))         # z where each strip's cord edge ends, at the thumb side and little-finger side
CUT_BACK = (3., -11.)                                  # from this Y outward the palm strip's thumb end starts at this z, clear of cord ends and knot
# Free cord ends after the strips: along the key slot, behind the tongue, past the collar's edge at Y 3.2, into the pocket for the knot.
LOWER = ((-X_CORD, Y_CORD, -4.2), (-X_CORD, Y_CORD, -3.3), (-27.9, -2.35, -2.75), (-27.95, -1.7, -2.5), (-28.03, -.8, -2.5), (-28.08, .2, -2.6), (-28.08, .9, -3.3), (-28.08, 1.5, -4.2), (-28.05, 2.1, -5.), (-27.95, 2.85, -5.6), (-28., 3.6, -6.1), (-28.2, 4.5, -7.))
UPPER = ((-X_CORD, Y_CORD, 3.65), (-X_CORD, Y_CORD, 1.5), (-X_CORD, Y_CORD, .2), (-27.85, -2.35, -.7), (-27.75, -1.7, -1.15), (-27.6, -.8, -1.3), (-27.4, .2, -1.35), (-27.35, .9, -1.95), (-27.35, 1.6, -2.5), (-27.45, 2.3, -3.1), (-27.8, 2.9, -4.1), (-28.3, 3.75, -4.9), (-29.0, 4.1, -5.7), (-29.5, 4.5, -6.6))
KNOT = ((-30.5, -27.), (4.2, 7.4), (-10., -6.))        # room for a flat knot, palm side of the thumb wall
# Trimmed tails: out of the knot, back over the collar's edge and flat along its outside toward the arm, side by side under the closed flap.
TAILS = tuple(((-29.6 + d, 5.2, z), (x, 4.3, z), (x - .1, 3.3, z), (x, 2., z), (x, -2., z), (x, -5.5, z), (x, -9., z)) for x, z, d in ((-30.45, -7.2, 0.), (-30.12, -8.6, .3)))


def spline(points): return cq.Wire.assembleEdges([cq.Edge.makeSpline([cq.Vector(*p) for p in points])])
def tube(path, d):
    t = path.tangentAt(0); return cq.Workplane(cq.Plane(origin=path.startPoint().toTuple(), xDir=(t.y, t.z, t.x), normal=t.toTuple())).circle(d / 2).sweep(cq.Workplane(obj=path), transition='round').val()


def pieces():
    """Straight and round pieces of the cord line in the groove, from the thumb side over the back: length and a function of the position on each."""
    a, b, r = X_CORD, Z_CORD, C.R - INSET; q = np.pi * r / 2; line = lambda x, z, dx, dz: (lambda s: (x + dx * s, z + dz * s)); arc = lambda cx, cz, t0: (lambda s: (cx + r * np.cos(np.radians(t0) - s / r), cz + r * np.sin(np.radians(t0) - s / r)))
    return [(b - r, line(-a, 0, 0, 1)), (q, arc(r - a, b - r, 180)), (2 * (a - r), line(r - a, b, 1, 0)), (q, arc(a - r, b - r, 90)), (2 * (b - r), line(a, b - r, 0, -1)), (q, arc(a - r, r - b, 0)), (2 * (a - r), line(a - r, -b, -1, 0)), (q, arc(r - a, r - b, -90)), (b - r, line(-a, r - b, 0, 1))]


@lru_cache(maxsize=1)
def groove(n=4001):
    """Position along that line and its x, z."""
    P = pieces(); ends = np.cumsum([0] + [L for L, _ in P]); u = np.linspace(0, ends[-1], n); k = np.clip(np.searchsorted(ends, u, 'right') - 1, 0, len(P) - 1); return u, np.array([P[i][1](s - ends[i]) for s, i in zip(u, k)])


def along(side, z):
    """Position along the groove at height z on the thumb side ('thumb') or the little-finger side ('little')."""
    u, P = groove(); k = np.flatnonzero(P[:, 0] < 0 if side == 'thumb' else P[:, 0] > 0); return float(u[k[np.argmin(np.hypot(P[k, 1] - z, 9 * (abs(P[k, 0]) - X_CORD)))]])


def run(part):
    """Start and end of a strip's cord edge along the groove."""
    a, b = along('thumb', ENDS[part][0]), along('little', ENDS[part][1]); return (a, b) if part == 'back' else (b, a)


def groove_wire(s0, s1):
    """The line between two positions as exact edges."""
    at, out = 0., []
    for i, (L, f) in enumerate(pieces()):
        lo, hi = max(s0 - at, 0), min(s1 - at, L); at += L
        if hi - lo > 1e-6: p = [cq.Vector(x, Y_CORD, z) for x, z in (f(lo), f((lo + hi) / 2), f(hi))]; out.append(cq.Edge.makeThreePointArc(*p) if i % 2 else cq.Edge.makeLine(p[0], p[2]))
    return cq.Wire.assembleEdges(out)


def sector(part):
    """Block that keeps one strip's share of a ring round the wrist."""
    z0, z1 = ENDS[part]; s = 1 if part == 'back' else -1; pts = [(-40, z0), (-20, z0), (20, z1), (40, z1), (40, s * 40), (-40, s * 40)]
    return cq.Solid.extrudeLinear(cq.Wire.makePolygon([(x, -10, z) for x, z in pts], close=True), [], (0, 30, 0))


def _ring(y0, y1, a, b): return C.tube(y0, y1, a).cut(C.tube(y0 - 1, y1 + 1, b))


@lru_cache(maxsize=1)
def solids():
    """Nominal cord and the two strips at rest, up to the end of the palm's neck. Cloth is drawn unsqueezed."""
    a, b = run('back')[0], run('palm')[1]; edge = _ring(-3.3, 0., FACE, C.NECK_IN); lands = [C.box(x - 4.5, x + 4.5, C.GROOVE[1], 1, -16, -10) for x, _ in C.SP.CUFF_XY]
    return dict(cord=tube(groove_wire(a, b), CORD), end_upper=tube(spline(UPPER), CORD), end_lower=tube(spline(LOWER), CORD), strip_back=edge.intersect(sector('back')), strip_palm=edge.intersect(sector('palm')).cut(*lands))


def block(b): return C.box(*b[0], *b[1], *b[2])
def knot(): return block(KNOT)


# ---- how much must stretch ------------------------------------------------------------------------------------------
def skirt_stretch(loop, top=None, v=180., drop=BOND_Y - Y_CORD):
    """Stretch of the skirt's cord edge to pass a hand girth `loop`. The two strips open over their free height `drop`, the glove's openings add
    their height above the bond. A V of angle v gives 2 sin(v / 2) of the height on each side. Without `top` skirt and glove are closed."""
    high = 0. if top is None else 2 * (drop + max(top - GUARD - BOND_Y, 0)); return round(max((loop - 2 * np.sin(np.radians(v / 2)) * high) / float(groove()[0][-1]) - 1, 0), 3)


def turning(points):
    p = np.array(points); p = p[np.r_[True, np.linalg.norm(np.diff(p, axis=0), axis=1) > 1e-6]]; d = np.diff(p, axis=0); d /= np.linalg.norm(d, axis=1)[:, None]; return float(np.arccos(np.clip((d[1:] * d[:-1]).sum(1), -1, 1)).sum())


def cord_length(free=END):
    a, b = run('back')[0], run('palm')[1]; return round(b - a + spline(UPPER).Length() + spline(LOWER).Length() + 2 * free, 0)
