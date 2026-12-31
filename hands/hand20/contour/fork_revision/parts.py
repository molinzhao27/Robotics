"""The three replaced parts of each finger: distal_fork, distal_tip, tip_screw (DIP frame, mm)."""
from __future__ import annotations
from functools import lru_cache
import cadquery as cq
import numpy as np
from .form import FINGERS, M, SPLIT, cap_end, cap_station, fork_station

cyl, box = M.cyl, M.box

# ---- one interface for all four fingers ---------------------------------------------------------
FLOOR = 2.70                           # clamped land: tang underside on slot floor
SLOT_X, SLOT_Y, SLOT_R = 3.20, 12.70, 1.00
TANG_AIR, TANG_END = .08, .15          # per side, and at the proximal end
NOSE_X, NOSE_END, NOSE_LOW, NOSE_R = 2.20, 17.30, -.15, .80
NOSE_AIR, NOSE_BEVEL = .10, .55
SCREW_Y = 15.60                        # vertical M1.6, under the nail
SEAT = 3.80                            # 1.10 mm of cap under the head
HEAD_D, HEAD_K, LENGTH, HEX = 3.00, 1.60, 3.00, 1.50   # ISO 4762 M1.6 x 3, maximum head
POCKET_R, HOLE_R, MOUTH = 1.65, .90, .20               # head pocket, clearance hole, 45 degree break for the head fillet
TAP_FULL, TAP_PILOT = .50, .15         # full thread down to; flat hole bottom, see README
PILOT_R, LEAD = .625, .20              # thread lead-in at the slot floor
FILLET_R = 1.00                        # largest ISO 4762 M1.6 transition under the head


def _loft(rows, ys):
    from contour.tip.build_tips import _section_wire
    return cq.Workplane(obj=cq.Solid.makeLoft([_section_wire(y, r[0], r[1], r[2], r[3], r[4], r[5], r[6], n_pts=48) for y, r in zip(ys, rows)], ruled=False))


def _cone(z, r, h):
    """45 degree cone, radius r at height z, going down h."""
    return cq.Workplane(obj=cq.Solid.makeCone(r, r - h, h, cq.Vector(0, SCREW_Y, z), cq.Vector(0, 0, -1)))


def _tongue(x, y0, y1, r):
    """Slot or tang plan with rounded proximal corners, tall enough to cut through the dorsal surface."""
    return box(-x, x, y0, y1, FLOOR, 12).edges('|Z and <Y').fillet(r)


def _nose(g):
    """Short key below the slot floor. It surrounds the thread; `g` grows it into the cap socket."""
    b = box(-NOSE_X - g, NOSE_X + g, SPLIT - .6, NOSE_END + g, NOSE_LOW - g, FLOOR).edges('|Z and >Y').fillet(NOSE_R + g)
    edge = NOSE_END - NOSE_LOW - NOSE_BEVEL + g * 2 ** .5         # 45 degree relief under the distal end
    return b.cut(cq.Workplane('YZ', origin=(-9, 0, 0)).polyline([(edge - 5, -5), (edge + 5, 5), (edge + 5, -5)]).close().extrude(18))


@lru_cache(None)
def fork(d):
    """Contour v4.2 fork with its long tenon and cross tap left out, and the slot, nose and vertical tap added."""
    body = M.distal(M.digit(d)).intersect(box(-20, 20, -20, SPLIT, -20, 20))
    body = body.cut(_tongue(SLOT_X, SLOT_Y, 20, SLOT_R)).union(_nose(0))
    tap = cyl('Z', .80, TAP_FULL, 8, (0, SCREW_Y, 0)).union(cyl('Z', PILOT_R, TAP_PILOT, 8, (0, SCREW_Y, 0)))
    return body.cut(tap).cut(_cone(FLOOR, .80 + LEAD, LEAD))


@lru_cache(None)
def cap(d):
    y1 = cap_end(d); y0 = SPLIT - .55
    ys = [y0 + f * (y1 - y0) for f in (0, .10, .20, .31, .42, .53, .64, .74, .82, .885, .935, .970, .990, .998)]
    b = _loft([cap_station(d, y) for y in ys], ys).intersect(box(-20, 20, SPLIT, 40, -20, 20))
    yt = np.linspace(SLOT_Y - .6, SPLIT + .5, 7)
    tang = _loft([cap_station(d, y) for y in yt], yt).intersect(_tongue(SLOT_X - TANG_AIR, SLOT_Y + TANG_END, SPLIT + .3, SLOT_R + .05))
    b = b.union(tang)
    b = b.cut(_nose(NOSE_AIR))
    b = b.cut(cyl('Z', HOLE_R, 0, 9, (0, SCREW_Y, 0))).cut(cyl('Z', POCKET_R, SEAT, 12, (0, SCREW_Y, 0)))
    return b.cut(_cone(SEAT, HOLE_R + MOUTH, MOUTH))


def screw(d=None):
    at = (0, SCREW_Y, 0)
    s = cyl('Z', HEAD_D / 2, SEAT, SEAT + HEAD_K, at).union(cyl('Z', .79, SEAT - LENGTH, SEAT + .01, at))
    s = s.union(_cone(SEAT, FILLET_R, FILLET_R - .79))          # generous stand-in for the under-head fillet
    hexagon = cq.Workplane('XY', origin=(0, SCREW_Y, SEAT + HEAD_K - .70)).polygon(6, HEX / np.cos(np.pi / 6)).extrude(2)
    return s.cut(hexagon)


def driver(length=30.):
    """1.5 mm hex key and hand clearance straight up from the head."""
    return cyl('Z', 1.5, SEAT + HEAD_K, SEAT + HEAD_K + length, (0, SCREW_Y, 0))


PARTS = {'distal_fork': fork, 'distal_tip': cap, 'tip_screw': screw}
