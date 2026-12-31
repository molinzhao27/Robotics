"""Two steel clips that stop the thumb CMC, one for each direction (thumb_cmc drive frame, mm).

+X output, +Y along the straight thumb, +Z dorsal. Bending turns the child toward -Z.

Each clip hooks over two neighbouring edges of the square seat plate, which is part of
the released `thumb_opposition_yoke`. Grooves grip both faces of the plate. The clip
bows round the motor in front of its ears and never bears on the motor. Its horn
reaches forward to one of the two flat Y 6.60 end faces of the released `thumb_cmc_yoke`.

* `back` hooks the dorsal and the far edge and slides on from the dorsal side.
* `bend` is its mirror image with another stop angle and slides on from the palm side.

Every stop push drives a clip onto its two edges. One longer ear screw reaches
into a clear blind hole in each clip, so the clip cannot come off again.

Shapes are built in a mirrored frame where the stop always turns counterclockwise.
"""
from __future__ import annotations

import json
from functools import lru_cache
from math import atan2, cos, degrees, radians, sin
from pathlib import Path

import cadquery as cq
import numpy as np

from slim.architecture import stack
from slim.profile import joints

JOINT, SIDES = 'thumb_cmc', ('back', 'bend')
LO, HI = next(j.limits for j in joints() if j.name == JOINT)
PAST = 2.5                          # degrees past the limit, every gap closed
SIGN = {'back': 1, 'bend': -1}      # Z of the clip, and minus the joint's direction

FLAT = stack.I['seat_flat']         # 8.90, edge of the seat plate
SEAT_X = stack.SEAT_BACK, stack.SEAT_FRONT              # -1.75, 0.75
SEAT = .05                          # gap to each plate edge and face
CHILD_Y = 6.60                      # end faces of the child cheek, X 4.60 to 9.95, |Z| 5.36 to 7
BARREL = 8.0
INNER = 8.12
SPRUNG = 8.25                       # bore of the bend clip near its horn, which springs toward the motor
FRONT = 2.45, 4.35                  # clear of the ears behind and the child web ahead
HORN_X = 7.40
LIP = 1.20                          # thickness behind the plate
SWEPT, CROWN = 11.80, 10.80         # inside the child web at radius 12.0, and outside its arc
FAR = .30, 6.8                      # Z of the tab on the far edge, to the end of its straight part
NEAR = -6.6, 4.6                    # Y of the tab in front of the plate, dorsal or palmar edge
HOOK = {'back': (-5.2, 2.5), 'bend': (0., 4.6)}     # Y where the covers leave a real wall round the edge
ROOF = .45                          # least wall of the bend clip outside the plate edge, where its push lands
ROOF_X, ROOF_Y = (-.6, 2.45), (-5.0, 3.5)
TAIL = {'back': 125., 'bend': 158.} # direction where the horn ends behind its land
PARENT_Y = -8.35                    # the parent end face is at -8.60
PIN, HOLE_X = .95, 3.40             # clear blind hole for a 1.6 screw end
UNDER = .10                         # below the inner face of the fabric
ROOM = json.loads((Path(__file__).parent / 'room.json').read_text())


def limit(side: str) -> float:
    return LO if side == 'back' else HI


def stop_angle(side: str, past: float = PAST) -> float:
    return LO - past if side == 'back' else HI + past


def rot(y, z, a):
    c, s = cos(radians(a)), sin(radians(a))
    return c * y - s * z, s * y + c * z


def prism(points, x0, x1):
    return cq.Workplane('YZ', origin=(x0, 0, 0)).polyline(points).close().extrude(x1 - x0).val()


def box(x0, x1, y0, y1, z0, z1):
    return cq.Solid.makeBox(x1 - x0, y1 - y0, z1 - z0, cq.Vector(x0, y0, z0))


def outer(side: str, x0: float, x1: float, deg) -> np.ndarray:
    """Outside radius between two stations, mirrored frame: under every fabric, inside the child web.

    room.json holds the minimum within 5 degrees, so the average of neighbours is
    still inside the measured room.
    """
    r, xs = np.array(ROOM['radius_mm']), np.array(ROOM['x_mm'])
    at = np.unique(np.clip(np.r_[x0, xs[(xs > x0) & (xs < x1)], x1], xs[0], xs[-1]))
    row = np.min([[np.interp(x, xs, c) for c in r.T] for x in at], axis=0)
    row = (np.roll(row, 1) + row + np.roll(row, -1)) / 3
    d = np.array([*ROOM['direction_deg'], 360.])
    deg = np.asarray(deg, float)
    cap = np.interp(deg % 360, [0., 45., 62., 300., 359.], [SWEPT, SWEPT, CROWN, CROWN, SWEPT])
    return np.minimum(np.interp(deg * SIGN[side] % 360, d, np.r_[row, row[0]]) - UNDER, cap)


def envelope(side: str) -> cq.Shape:
    """Straight milled outlines, one each for the lip, the plate, the bow and the horn."""
    a, b = SEAT_X[0] - SEAT, SEAT_X[1] + SEAT
    turn, solid = np.arange(0., 360., 5.), None
    for x0, x1 in ((a - LIP, a), (a, b), (b, FRONT[1]), (FRONT[1], HORN_X)):
        ring = [(q * cos(radians(t)), q * sin(radians(t))) for q, t in zip(outer(side, x0, x1, turn), turn)]
        part = prism(ring, x0, x1)
        solid = part if solid is None else solid.fuse(part)
    if side == 'bend':
        solid = solid.fuse(box(*ROOF_X, *ROOF_Y, FLAT - 1., FLAT + SEAT + ROOF))
    return solid


def turned(side: str, past: float = PAST) -> float:
    """Angle of the child in the mirrored frame when it rests on the horn."""
    return abs(stop_angle(side, past)) if side == 'bend' else -LO + past


def land(side: str, past: float = PAST):
    """Origin, push direction and up direction of the horn's end face, mirrored frame.

    The clip slides home by SEAT onto each of its two edges, so the face starts
    that much further out.
    """
    a = turned(side, past)
    o = rot(CHILD_Y, 0., a)
    return (o[0] + SEAT, o[1] + SEAT), rot(-1., 0., a), rot(0., 1., a)


@lru_cache(maxsize=32)
def mirrored(side: str, past: float = PAST, inner: float = INNER, room: bool = True) -> cq.Shape:
    x0, x1, e = SEAT_X[0] - SEAT - LIP, FRONT[1], FLAT + SEAT
    o, n, u = land(side, past)
    at = lambda h, d: (o[0] + h * u[0] + d * n[0], o[1] + h * u[1] + d * n[1])
    ray = lambda t: (30. * cos(radians(t)), 30. * sin(radians(t)))
    tail = TAIL[side]
    # Bow in front of the ears, from the far tab round to the tail.
    bow = prism([(0., FAR[0]), (30., FAR[0]), (30., 30.), ray(max(tail, 100.)), (0., 0.)], FRONT[0], x1)
    # Horn: everything behind the end face, out to the tail.
    horn = prism([at(0., 0.), at(30., 0.), ray(tail), (0., 0.)], FRONT[0], HORN_X)
    tabs = box(e - FLAT + SEAT_X[1], x1, *NEAR, inner, SWEPT).fuse(
        box(x0, x1, *HOOK[side], inner, SWEPT), box(x0, x1, inner, SWEPT, *FAR))
    if side == 'bend':
        tabs = tabs.fuse(box(ROOF_X[0], x1, *ROOF_Y, inner, SWEPT))
    body = bow.fuse(horn, tabs).cut(stack.axial(x0 - 1, HORN_X + 1, inner))
    body = body.cut(box(SEAT_X[0] - SEAT, SEAT_X[1] + SEAT, -20., e, -20., e))
    body = body.cut(box(x0 - 1, HORN_X + 1, -30., PARENT_Y, -30., 30.))
    if side == 'bend':
        body = body.cut(stack.axial(x0 - 1, HORN_X + 1, SPRUNG).intersect(box(x0 - 1, HORN_X + 1, -20., 0., -20., 20.)))
    y, z = stack.EAR_YZ[0]
    body = body.cut(stack.axial(x0 - 1, HOLE_X, PIN, y, z))
    # The stock screw in the ear on the parent's side may stand 0.24 proud.
    body = body.cut(stack.axial(x0 - 1, FRONT[0] + .4, 1.1, -y, z))
    # The knit and the swept child web set the outside.
    body = body.intersect(stack.axial(x0 - 1, HORN_X + 1, SWEPT))
    if room:
        body = body.intersect(envelope(side))
    solids = sorted(body.clean().Solids(), key=lambda s: -s.Volume())
    if sum(s.Volume() for s in solids[1:]) > .5:
        where = [(round(p.Volume(), 2), tuple(round(v, 1) for v in p.Center().toTuple())) for p in solids]
        raise ValueError(f'{side} clip fell into pieces: {where}')
    return solids[0]


def clip(side: str, past: float = PAST, **k) -> cq.Shape:
    s = mirrored(side, past, **k)
    return s if side == 'back' else s.mirror('XY')


def ear(side: str) -> tuple[float, float]:
    """The ear on the far side of the motor, whose screw also pins this clip."""
    y, z = stack.EAR_YZ[0]
    return y, SIGN[side] * z


def pin(side: str) -> cq.Shape:
    """M1.6x5 in place of one M1.6x4 ear screw. Its end reaches X 3.25."""
    return stack._screw(5., stack.SEAT_BACK, False).translate(cq.Vector(0, *ear(side)))


def replaced(side: str) -> str:
    near = [abs(y - ear(side)[0]) + abs(z - ear(side)[1]) for y, z in stack.EAR_YZ]
    return f'{JOINT}_ear_screw_{near.index(min(near)) + 1}'


def reach_deg(side: str) -> float:
    """Direction of the middle of the land, for notes and drawings."""
    y, z = rot(CHILD_Y, 6.2, turned(side))
    return SIGN[side] * degrees(atan2(z, y))
