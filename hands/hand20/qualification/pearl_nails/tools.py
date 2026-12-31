"""Pearl versions of the printed form and gauge.

Shapes come from the shared `seam_nails.tools`. Pearl tools also carry a P, so
a Seam gauge, which looks the same but is cut for another finger shape, cannot
be picked up by mistake.
"""
from __future__ import annotations

import manifold3d as md
import numpy as np
from shapely import affinity
from shapely.geometry import LineString

from qualification.seam_nails import tools as t
from qualification.seam_nails.tools import FORM_BACK, Tip, centre, gauge_print, mesh  # noqa: F401

from .film import fine

P = [(-1, -1), (-1, 1), (.5, 1), (1, .7), (1, .15), (.5, -.15), (-1, -.15)]        # wide, so its eye prints
EASE = 5                        # steps at the rear edge of the form


def _p(high, at):
    k = high / 2 - .45
    return affinity.translate(LineString(np.array(P) * [k * .8, k]).buffer(.45), *at)


def form(tip, ch):
    """Plug in print position. P left and the finger's letter right of the dowel hole, upright when the nail side is up.

    The shared form puts its letter above the hole, where it runs off the edge of a Pearl finger.
    """
    up = tip.inside.transform(t.UPRIGHT).translate([0, 0, -t.BACK])
    foot = t.area(up.slice(.02))
    body = up.trim_by_plane([0, 0, 1], EASE * t.STEP)
    for k in range(EASE):                       # small steps instead of a sharp first layer
        body += t.prism(foot.buffer(-t.STEP * (EASE - k)), k * t.STEP, (k + 1) * t.STEP) ^ up
    x, y, r = foot.centroid.x, foot.centroid.y, t.DOWEL / 2
    body -= (md.Manifold.cylinder(t.DOWEL_DEEP, r, quality=64)
             + md.Manifold.cylinder(r - .4, r, .4, quality=64).translate([0, 0, t.DOWEL_DEEP])).translate([x, y, 0])
    # Seen from behind the finger: x right, nail side up. On the bed the nail side is at -y.
    face = foot.buffer(-t.STEP * EASE - .8)
    for shape in (_p(4.6, (x - r - 3.2, -y)), t.letter(ch, 4.6, (x + r + 3.2, -y))):
        shape = affinity.scale(shape, 1, -1, origin=(0, 0))
        if not face.contains(shape):
            raise ValueError("no room for the letters on the form")
        body -= t.prism(shape, 0, .48)
    return body


def gauge(tip, rim, ch):
    """Gauge in finger position. Finger letter right of the rear notch, P left of it."""
    rim = fine(rim)
    body, info = t.gauge(tip, rim, ch)
    y0 = rim[:, 1].min() - t.WINDOW - t.BAR
    mark = _p(3.6, (centre(rim)[0][0] - 4.6, y0 + 2.5))
    top = float(body.bounding_box()[5])
    return body - t.prism(mark, top - .48, top + 1), info
