"""Second pair of thumb CMC clips: plate-shaped outside, stiffer, set to the joint by hand (thumb_cmc drive frame, mm).

+X output, +Y along the straight thumb, +Z dorsal. Bending turns the child toward -Z.

Same idea as engineering/overtravel/cmc: each clip hooks two edges of the released
square seat plate and its horn meets a flat end of the released CMC yoke. New here:

* The outside follows the seat plate, flats and corner radius, with a turned nose.
  It uses the room under the final covers, so the clip is thicker and has no facets.
* The dorsal or palmar edge is hooked on both sides of the motor, not on one.
* Only the outer strip of the yoke face is met, for the longest arm that face allows.
* The end face is left 0.15 mm long and stoned down on the joint, so machining errors
  do not add up. `GAP` is the finished size.

Shapes are built in a mirrored frame where the stop always turns counterclockwise.
"""
from __future__ import annotations

from functools import lru_cache
from math import atan2, cos, degrees, radians, sin

import cadquery as cq

from slim.architecture import stack
from slim.profile import joints

JOINT, SIDES = 'thumb_cmc', ('back', 'bend')
LO, HI = next(j.limits for j in joints() if j.name == JOINT)
SIGN = {'back': 1, 'bend': -1}      # Z of the clip, and minus the joint's direction

FLAT = stack.I['seat_flat']         # 8.90, edge of the seat plate
SEAT_X = stack.SEAT_BACK, stack.SEAT_FRONT              # -1.75, 0.75
SEAT = .05                          # gap to each plate edge, clip not yet pushed home
PLAY = .015                         # gap to each plate face, groove cut to the measured plate
CHILD_Y, CHILD_Z = 6.60, 7.00       # end faces of the released CMC yoke, |Z| 5.36 to 7
STRIP = .80                         # width of the outer strip that is met
PLAY_MAX = .025                     # largest that may be accepted, by feeler
GAP = .05, .15                      # feeler that passes / does not pass at the joint limit
STOCK = .15                         # left on the end face by the machinist
ARM = CHILD_Z - STRIP / 2
PAST = degrees(sum(GAP) / 2 / ARM)  # finished stop, clip pushed home, degrees past the limit

CORNER = stack.I['seat_radius']       # 11.20, corners of the seat plate
BARREL, INNER = 8.0, 8.25
SPRUNG = INNER                      # name used by the shared load screen
FRONT = 2.45, 4.35                  # clear of the ears behind and the child web ahead
HORN_X = 7.40
# Outside: the outline of the seat plate itself, grown. Flat height and corner radius by X.
# Under every final cover, inside the child web at 12.0. Smaller corners would let a stop
# push twist the clip off the plate, because the far contacts sit in them.
PLATE = (-3.00, -1.80, 9.95, 10.90), (-1.80, 2.45, 10.20, 11.20), (2.45, 4.35, 10.00, 10.80)
# The horn in front is turned round the joint axis: radius by X.
HORN = {'back': ((4.35, 10.30), (6., 9.70), (HORN_X, 9.30)), 'bend': ((4.35, 10.30), (6., 9.80), (HORN_X, 9.55))}
FAR, NEAR = .30, -6.6               # the clip starts here along the far edge (Z) and the near edge (Y)
EAR_FREE, HEAD_FREE = 4.25, 5.30    # ears start at 4.48 and end at 8.00, screw heads at 5.59 and 7.99
POCKET_R = .40                      # inside corners round the ears, Ø0.8 ball cutter
TAIL = {'back': 150., 'bend': 158.} # direction where the horn ends behind its land
PARENT_Y = -8.35                    # the parent end face is at -8.60
PIN, HOLE_X = .95, 3.75             # clear blind hole, free of an M1.6x5 at its longest (3.49)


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


def blank(side: str) -> cq.Shape:
    """Plate outline behind, turned nose in front, bored round the motor."""
    pts = [(FRONT[1], 0.), *HORN[side], (HORN_X, 0.)]
    out = cq.Workplane('XY').polyline(pts).close().revolve(360, (0, 0), (1, 0)).val()
    for x0, x1, flat, r in PLATE:
        out = out.fuse(stack.axial(x0, x1, r).intersect(box(x0, x1, -12., 12., -flat, flat)))
    return out.cut(stack.axial(-4., HORN_X + 1., INNER))


def pocket(x0, x1, low, sy, front) -> cq.Shape:
    """Room for one ear (floor in front) or one screw head (floor against the plate, open behind)."""
    y = (low, INNER) if sy > 0 else (-INNER, -low)
    tool = cq.Workplane(obj=box(x0, x1, *y, -20., INNER))
    tool = tool.edges('|X and >Z').fillet(POCKET_R)
    return (tool.faces('>X').edges().fillet(POCKET_R - .01) if front else tool).val()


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
def mirrored(side: str, past: float = PAST) -> cq.Shape:
    a, b, e = SEAT_X[0] - PLAY, SEAT_X[1] + PLAY, FLAT + SEAT      # the groove
    x0, x1 = PLATE[0][0], FRONT[1]
    o, n, u = land(side, past)
    at = lambda h, d: (o[0] + h * u[0] + d * n[0], o[1] + h * u[1] + d * n[1])
    ray = lambda t: (30. * cos(radians(t)), 30. * sin(radians(t)))
    tail = TAIL[side]
    # Bow in front of the ears, from the far tab round to the tail.
    bow = prism([(0., FAR), (30., FAR), (30., 30.), ray(max(tail, 100.)), (0., 0.)], FRONT[0], x1)
    # Horn: everything behind the end face, out to the tail. Below the strip it stands back.
    low = CHILD_Z - STRIP
    horn = prism([at(0., .2), at(low, .2), at(low, 0.), at(30., 0.), ray(tail), (0., 0.)], FRONT[0], HORN_X)
    # Two slabs hold the plate between them. Pockets clear the ears in front and the screw
    # heads behind. They stay open toward the joint axis, because the clip slides on that way.
    slabs = box(x0, x1, NEAR, 12., FAR, 12.)
    body = bow.fuse(horn, slabs).intersect(blank(side))
    for sy in (1, -1):
        for x, w in (((b - 2., FRONT[0]), EAR_FREE), ((x0 - 2., a), HEAD_FREE)):
            body = body.cut(pocket(*x, w, sy, front=w == EAR_FREE))
    body = body.cut(box(a, b, -20., e, -20., e))
    body = body.cut(box(x0 - 1, HORN_X + 1, -30., PARENT_Y, -30., 30.))
    # Behind the land the horn is hardly loaded, so the blind hole for the longer screw is there.
    y, z = stack.EAR_YZ[0]
    body = body.cut(stack.axial(x0 - 1, HOLE_X, PIN, -y, z))
    # The stock screw in the far ear may stand 0.24 proud of it.
    body = body.cut(stack.axial(x0 - 1, FRONT[0] + .20, 1.0, y, z))
    solids = sorted(body.clean().Solids(), key=lambda s: -s.Volume())
    if sum(s.Volume() for s in solids[1:]) > .01:
        where = [(round(p.Volume(), 2), tuple(round(v, 1) for v in p.Center().toTuple())) for p in solids]
        raise ValueError(f'{side} clip fell into pieces: {where}')
    return solids[0]


def clip(side: str, past: float = PAST) -> cq.Shape:
    s = mirrored(side, past)
    return s if side == 'back' else s.mirror('XY')


def ear(side: str) -> tuple[float, float]:
    """The ear on the parent's side of the motor, whose screw also keeps this clip on."""
    y, z = stack.EAR_YZ[0]
    return -y, SIGN[side] * z


def pin(side: str) -> cq.Shape:
    """M1.6x5 in place of one M1.6x4 ear screw. Its end reaches X 3.25."""
    return stack._screw(5., stack.SEAT_BACK, False).translate(cq.Vector(0, *ear(side)))


def replaced(side: str) -> str:
    near = [abs(y - ear(side)[0]) + abs(z - ear(side)[1]) for y, z in stack.EAR_YZ]
    return f'{JOINT}_ear_screw_{near.index(min(near)) + 1}'
