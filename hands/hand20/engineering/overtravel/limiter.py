"""Travel limiters for the Slim bend joints (drive-local mm, +X output, +Y distal, +Z dorsal).

Two add-on parts, both pinched between flat metal faces that already exist:

* `arch`  stops a joint going past straight. It bridges the top of the motor
  barrel, from the parent end face at Y -8.40 to the child face at Y +8.50. Its
  outer surface follows the tightest fitted fabric, stored in room.json.
* `bar`   stops PIP folding too far. It fills part of the 16 degree gap between
  the two palmar facets. A dovetail foot in a changed MCP cheek holds it.

The screw and the dovetail only keep the parts in place. Neither carries the
stop load. Everything is in the frame of the parent, which owns both parts.
"""
from __future__ import annotations

import json
from functools import lru_cache
from math import atan, cos, degrees, radians, sin
from pathlib import Path

import cadquery as cq
import numpy as np

from slim import links
from slim.architecture import stack
from slim.profile import joints

LIMITS = {j.name: j.limits for j in joints()}
PARENT_Y, CHILD_Y = -links.GAP, links.START     # the two existing metal faces
EAR_FRONT = 2.25                                # purchased motor, front of the ears
BARREL = 8.

PAST = 3.0                  # degrees past the limit once every gap has closed
SEAT = .05                  # assembly gap from each part to the parent face
INNER = BARREL + .08        # never rests on the motor
SHIFT = .55                 # extra room under the far leg, which moves in when loaded
CROWN = 8.95                # top of the arch, the seat plate itself reaches 8.90
UNDER = .03                 # below the fabric's inner face, see room.json
ARCH_END = {'mcp': 6.50, 'pip': 7.75, 'dip': 7.50}      # front face, the knit rounds in here
LAND_X = {'mcp': 3.40, 'pip': 5.00, 'dip': 4.80}   # the land starts here. It must
#   overlap the parent face, which ends near X 5.8, or the arch pivots out
LAND_TALL, RELIEF = 1.40, .15
TAP = 1.25 / 2              # M1.6x0.35 core drill
NEAR_EAR, FAR_EAR = stack.EAR_YZ[1], stack.EAR_YZ[0]    # both dorsal
ROOM = json.loads((Path(__file__).parent / 'room.json').read_text())

BAR_X = (-5.5, 7.6)
BAR_LAND = 2.60             # the child facet is touched only outward of here
BAR_R = (9.7, 15.3)         # radius along the parent facet
BAR_FLOOR = -8.35           # stays above the inside of the knit
BAR_ROUND, BAR_RISE = 5.2, .72      # and slopes up from here to its front end
FOOT_R, FOOT_NECK, FOOT_WIDE, FOOT_DEEP = 13.3, 1.8, 2.8, 1.5
SLOT = .15                  # print gap round the foot


def stop_angle(joint: str, side: int) -> float:
    """Where the joint rests on its limiter with every gap closed."""
    return LIMITS[joint][0] - PAST if side < 0 else LIMITS[joint][1] + PAST


def _rot(y, z, a):
    c, s = cos(radians(a)), sin(radians(a))
    return c * y - s * z, s * y + c * z


def _prism(points, x0, x1):
    return (cq.Workplane('YZ', origin=(x0, 0, 0)).polyline(points).close()
            .extrude(x1 - x0).val())


def kind(joint: str) -> str:
    return joint.split('_')[1]


def ear(joint: str) -> tuple[float, float]:
    """The ear whose screw holds the arch."""
    return NEAR_EAR


def outer(joint: str, x: float, deg) -> np.ndarray:
    """Radius allowed at station X. The smallest room any fitted fabric leaves."""
    t = ROOM['joints'][kind(joint)]
    r = np.array(t)
    i = np.interp(x, ROOM['x_mm'], np.arange(len(ROOM['x_mm'])))
    k = min(int(i), len(r) - 2)
    row = r[k] + (i - k) * (r[k + 1] - r[k])
    return np.interp(deg, ROOM['direction_deg'], row) - UNDER


def contour(joint: str, x: float, deg) -> np.ndarray:
    """Outer surface of the arch: the fabric line, but never above Z 8.95."""
    deg = np.asarray(deg, float)
    flat = CROWN / np.maximum(np.sin(np.radians(deg)), 1e-3)
    return np.minimum(outer(joint, x, deg), np.minimum(flat, 13.))


def child_top(joint: str) -> float:
    """Highest flat Z of the child face at Y 8.50."""
    if kind(joint) == 'dip':
        return links._tip_sizes(links.lengths(joint.split('_')[0])[2])[2]
    return links.NECK_TOP


def far_face(joint: str, past: float = PAST, back: float = 0.):
    """Origin, normal and up direction of the arch's far face in Y, Z.

    It is the child face turned to the stop angle, moved distally by the seat
    gap, which closes first.
    """
    a = -(LIMITS[joint][0] - past)
    n, u = _rot(1., 0., a), _rot(0., 1., a)
    o = _rot(CHILD_Y - back, 0., a)
    return (o[0] + SEAT, o[1]), n, u


def land_top(joint: str, x: float, past: float = PAST) -> float:
    """Upper edge of the contact land at station X, in child Z."""
    o, _, u = far_face(joint, past)
    z = np.linspace(2., child_top(joint) - .15, 400)
    y, h = o[0] + z * u[0], o[1] + z * u[1]
    ok = np.hypot(y, h) <= outer(joint, x, np.degrees(np.arctan2(h, y)))
    return float(z[ok].max())


@lru_cache(maxsize=16)
def arch(joint: str, inner: float = INNER, past: float = PAST, proud: float = 0.) -> cq.Shape:
    """Straightening stop, pinched between the parent end and the child face.

    `proud` lifts the outer surface above the fabric line. It is zero for the hand.
    """
    x0, x1 = EAR_FRONT, ARCH_END[kind(joint)]
    back = PARENT_Y + SEAT
    o, n, u = far_face(joint, past)
    on = lambda z, d=0.: (o[0] + z * u[0] + d * n[0], o[1] + z * u[1] + d * n[1])
    low = land_top(joint, x1, past) - LAND_TALL
    foot = 3.6 if kind(joint) != 'mcp' else 4.6
    body = _prism([(back, foot), (back, 14.), on(14.), on(low), on(low - .5, -.8), (0., 2.)], x0, x1)
    # Outer surface, straight from station to station under the fabric.
    turn = np.r_[0., 15., np.arange(30., 151., 10.), 165., 180.]
    wires = []
    for x in [x0 - .5, *[v for v in ROOM['x_mm'] if x0 < v < x1], x1 + .5]:
        r = contour(joint, min(max(x, x0), x1 + .5), turn) + proud
        pts = [cq.Vector(x, q * cos(radians(t)), q * sin(radians(t))) for q, t in zip(r, turn)]
        wires.append(cq.Wire.makePolygon(pts, close=True))
    body = body.intersect(cq.Solid.makeLoft(wires, ruled=True))
    start = LAND_X[kind(joint)]
    body = body.cut(_prism([on(-2., -RELIEF), on(14., -RELIEF), on(14., 3.), on(-2., 3.)], x0 - 1, start))
    floor = land_top(joint, start, past) - LAND_TALL
    body = body.cut(_prism([on(-2., -RELIEF), on(floor, -RELIEF), on(floor, 3.), on(-2., 3.)], start - 1, x1 + 1))
    body = body.cut(stack.axial(x0 - 1, x1 + 1, inner), stack.axial(x0 - 1, x1 + 1, inner, SHIFT))
    # Stock screws at both dorsal ears may stand 0.24 proud of them.
    for e in (NEAR_EAR, FAR_EAR):
        if e != ear(joint):
            body = body.cut(stack.axial(x0 - 1, x0 + .5, 1.1, *e))
            # Nothing useful is left above that notch on MCP.
            if kind(joint) == 'mcp':
                body = body.cut(links._box(x0 - 1, x0 + .5, e[0], 20, e[1], 20))
    depth = x0 + 2.9 if ear(joint) == FAR_EAR else x1 + 1.
    return links._solid(body.cut(stack.axial(x0 - 1, depth, TAP, *ear(joint))))


def arch_screw(joint: str) -> cq.Shape:
    """M1.6x6 in place of one M1.6x4 ear screw. Its tip reaches X 4.25."""
    return stack._screw(6., stack.SEAT_BACK, False).translate((0, *ear(joint)))


def replaced_screw(joint: str) -> str:
    return f'{joint}_ear_screw_{stack.EAR_YZ.index(ear(joint)) + 1}'


def facets(joint: str) -> tuple[float, float]:
    """Directions of the parent and child palmar facets at the bend limit."""
    a = degrees(atan(links._relief(joint)))
    return 180. + a, 360. - a - LIMITS[joint][1]


def bar(joint: str = 'middle_pip', past: float = PAST) -> cq.Shape:
    """Folding stop. A wedge pinched flat between the two metal facets."""
    parent, child = facets(joint)
    child -= past
    p = lambda r, a: (r * cos(radians(a)), r * sin(radians(a)))
    n = p(1., parent + 90.)                     # away from the parent metal
    off = lambda q: (q[0] + SEAT * n[0], q[1] + SEAT * n[1])
    r0, r1 = BAR_R
    pad = _prism([off(p(r0, parent)), off(p(r1, parent)), off(p(r1, child)), off(p(r0, child))], *BAR_X)
    pad = pad.intersect(links._box(-20, 20, -30, 0, BAR_FLOOR, 5))
    x1, z1 = BAR_X[1] + .1, BAR_FLOOR + BAR_RISE     # the knit rounds in at the front
    pad = pad.cut(cq.Workplane('XZ', origin=(0, 0, 0)).polyline(
        [(BAR_ROUND, BAR_FLOOR - 1.), (BAR_ROUND, BAR_FLOOR), (x1, z1), (x1, BAR_FLOOR - 1.)])
        .close().extrude(30.).val())
    lift = p(RELIEF, child + 90.)               # step back where the lever is long
    shift = lambda q: (q[0] - lift[0], q[1] - lift[1])
    pad = pad.cut(_prism([shift(p(5., child)), shift(p(25., child)), p(25., child + 8), p(5., child + 8)],
                         BAR_X[0] - 1, BAR_LAND))
    # Clear the seat lug, the ear and the ear screw head beside the facet.
    pad = pad.cut(stack.axial(stack.SEAT_BACK - .9, EAR_FRONT + .3, stack.I['seat_radius'] + .3))
    pad = pad.cut(stack.axial(BAR_X[0] - 1, BAR_X[1] + 1, INNER))
    return links._solid(pad.fuse(_foot(joint, 0.)))


def _foot(joint: str, gap: float) -> cq.Shape:
    """Dovetail that enters the cheek. `gap` grows it into the slot tool."""
    parent = facets(joint)[0]
    t = (cos(radians(parent)), sin(radians(parent)))
    n = (sin(radians(parent)), -cos(radians(parent)))       # into the parent body
    q = lambda r, d: (r * t[0] + d * n[0], r * t[1] + d * n[1])
    a, b, d = FOOT_NECK / 2 + gap, FOOT_WIDE / 2 + gap, FOOT_DEEP + gap
    pts = [q(FOOT_R - a, -.3), q(FOOT_R - a, 0), q(FOOT_R - b, d),
           q(FOOT_R + b, d), q(FOOT_R + a, 0), q(FOOT_R + a, -.3)]
    front = links.SPLIT - (.10 if gap == 0. else -.5)
    return _prism(pts, BAR_X[0] - gap, front)


def trial_cheek(joint: str = 'middle_pip', release: cq.Shape | None = None) -> cq.Shape:
    """The released parent cheek with one blind dovetail slot, in the PIP frame."""
    parent = next(j.parent for j in joints() if j.name == joint)
    span = links._BY_NAME[joint].origin[1, 3]
    body = release or links._cheek(parent, joint).translate((0, -span, 0))
    return links._solid(body.cut(_foot(joint, SLOT)))
