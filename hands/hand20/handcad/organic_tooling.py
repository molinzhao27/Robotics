"""Printable tooling that makes the Pearl skin a real process, not a prop.

`former` is the inside of the skin as a dipping last. `fingertip` is the small
proof to make first: a two part cavity, a core and four pins that cast the
last bone of one finger at the true wall. Both come from the same surfaces as
the glove, so a changed fit changes the tools.
"""
from __future__ import annotations

import cadquery as cq
import numpy as np

from . import organic
from .core import place
from .organic_hand import baseline

SHRINK = 1.004                  # linear, platinum silicone 0.1 to 0.6 %, measure yours
TRIM = 6.0                      # cast past the trim line, holds gate and gutter
WALL, FLANGE = 7.0, 6.0         # block around the cavity, core plate
PIN = 4.0


def _box(x0, x1, y0, y1, z0, z1):
    return cq.Solid.makeBox(x1 - x0, y1 - y0, z1 - z0, (x0, y0, z0))


def _rod(r, start, along, length):
    return cq.Solid.makeCylinder(r, length, cq.Vector(*start), cq.Vector(*along))


def former(hand=None, pose="open", scale=SHRINK) -> cq.Shape:
    """One piece last for the whole glove, on a flat foot with a M8 spindle.

    The wrist end runs 12 past the lip, so the cuff can be rolled off it.
    """
    body = organic.inside(hand or baseline(), pose, scale)
    foot = _box(-200, 200, -200, -12., -200, 200)
    bore = _rod(4.2, (0, -60, 0), (0, 1, 0), 85.)
    return body.cut(foot, bore).Solids()[0]


def fingertip(hand=None, digit="index", start=9.5, scale=SHRINK) -> dict[str, cq.Shape]:
    """Tooling for one tip in the distal link frame: Y to the tip, Z to the nail.

    `start` is the trim line past the last hinge. The part line follows the
    side of the finger, so no witness mark crosses the pad.
    """
    hand = hand or baseline()
    joint = f"{digit}_ip" if digit == "thumb" else f"{digit}_dip"
    back = np.linalg.inv(hand.skeleton.frames("open")[joint])
    end = hand.skeleton.lengths(digit)[2] * scale
    y0 = start - TRIM
    keep = _box(-40, 40, y0, end + 20, -40, 40)
    outer = place(organic.outside(hand, "open", 1.), back)
    inner = place(organic.inside(hand, "open", 1.), back)
    outer, inner = (max(q.scale(scale).intersect(keep).Solids(), key=lambda s: s.Volume())
                    for q in (outer, inner))
    b = outer.BoundingBox()
    x0, x1, z0, z1 = b.xmin - WALL - 3, b.xmax + WALL + 3, b.zmin - WALL, b.zmax + WALL
    top = b.ymax + WALL
    zp = .5 * (b.zmin + b.zmax) + 1.0       # part line above centre, off the pad
    xm = .5 * (b.xmin + b.xmax)

    # Gutter around the trim zone feeds the thin wall evenly from one gate.
    gutter = _box(b.xmin - 1.6, b.xmax + 1.6, y0, y0 + 2.4, b.zmin - 1.6, b.zmax + 1.6)
    gate = _rod(2.0, (x1 + 1, y0 + 1.2, zp), (-1, 0, 0), x1 - b.xmax + 1)
    funnel = cq.Solid.makeCone(4.0, 2.0, 5., cq.Vector(x1 + .01, y0 + 1.2, zp), cq.Vector(-1, 0, 0))
    vents = [_box(xm - w / 2, xm + w / 2, y, top + 1, zp - d, zp)
             for w, d, y in ((1.2, .25, b.ymax - .6), (3., 1., b.ymax + 2.))]
    block = _box(x0, x1, y0, top, z0, z1)
    pins = [(x, y) for x in (x0 + 4.2, x1 - 4.2) for y in (y0 + 8., top - 5.)]
    holes = [_rod(PIN / 2 + .10, (x, y, zp - 6.), (0, 0, 1), 12.) for x, y in pins]
    # Two M4 clamp screws per side sit between the pins.
    clamp = [_rod(2.2, (x, .5 * (y0 + 8. + top - 5.), z0 - 1), (0, 0, 1), z1 - z0 + 2)
             for x in (x0 + 4.2, x1 - 4.2)]
    cavity = block.cut(outer, gutter, gate, funnel, *vents, *holes, *clamp)
    nail = cavity.intersect(_box(-99, 99, -99, 99, zp, 99)).Solids()[0]
    pad = cavity.intersect(_box(-99, 99, -99, 99, -99, zp)).Solids()[0]

    # The core plate closes the open end. Four dowels fix its position.
    plate = _box(x0, x1, y0 - FLANGE, y0, z0, z1)
    seat = [(x, z) for x in (x0 + 4.2, x1 - 4.2) for z in (z0 + 3.4, z1 - 3.4)]
    dowels = [_rod(1.5 + .10, (x, y0 - FLANGE - 1, z), (0, 1, 0), FLANGE + 7.) for x, z in seat]
    core = inner.fuse(plate).cut(*dowels).clean().Solids()[0]
    nail, pad = (h.cut(*dowels).Solids()[0] for h in (nail, pad))
    return {"cavity_nail": nail, "cavity_pad": pad, "core": core,
            "cast": outer.cut(inner).Solids()[0]}


def check(tool) -> dict[str, float]:
    """Volumes and the clashes that would ruin a cast, mm3."""
    clash = lambda a, b: round(tool[a].intersect(tool[b]).Volume(), 4)
    return {
        "cast_ml": round(tool["cast"].Volume() / 1e3, 3),
        "nail_core": clash("cavity_nail", "core"), "pad_core": clash("cavity_pad", "core"),
        "halves": clash("cavity_nail", "cavity_pad"),
        "cast_nail": clash("cast", "cavity_nail"), "cast_core": clash("cast", "core"),
        "valid": all(q.isValid() and len(q.Solids()) == 1 for q in tool.values()),
    }
