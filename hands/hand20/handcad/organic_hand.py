"""Pearl inputs for the baseline mechanism, plus shared keep-out primitives."""
from __future__ import annotations

from functools import lru_cache
from types import SimpleNamespace

import cadquery as cq
import numpy as np

from . import skeleton
from .organic_shape import Hand

SQUARE = 5.2                    # side flatness that spans the screw head corners


def box(q, lo, hi, r=0.):
    lo, hi = np.asarray(lo, float) + r, np.asarray(hi, float) - r
    d = np.maximum(lo - q, q - hi)
    return np.linalg.norm(np.maximum(d, 0), axis=1) + np.minimum(d.max(1), 0) - r


def disc(q, x0, x1, r, y=0., z=0.):
    d = np.stack([np.hypot(q[:, 1] - y, q[:, 2] - z) - r,
                  np.maximum(x0 - q[:, 0], q[:, 0] - x1)], 1)
    return np.linalg.norm(np.maximum(d, 0), axis=1) + np.minimum(d.max(1), 0)


_I, _TAIL = skeleton.CONFIG["interface"], skeleton.CONFIG["interface"]["flat_tail"]
_HALF = _I["motor_length"] / 2
_REAR = -_HALF - _TAIL["shoe_depth"] - _TAIL["thickness"]
_FRONT = _I["arm_x"][1] + _TAIL["nominal_head_height"]


def _drives():
    r = _I["output_pcd"] / 2
    heads = [(r * np.cos(a), r * np.sin(a)) for a in np.radians(_I["output_angles"])]
    return [
        (lambda q: disc(q, -_HALF, _HALF, _I["motor_diameter"] / 2), False, False),
        (lambda q: box(q, (_REAR, -4., -6.1), (-9.5, 4., 6.1)), False, True),
        (lambda q: disc(q, 9.4, _I["arm_x"][1], _I["boss_diameter"] / 2), True, True),
        *[(lambda q, y=y, z=z: disc(q, 12., _FRONT, 1.3, y, z), True, True) for y, z in heads],
        (lambda q: box(q, (-1.75, -9.4, -9.4), (.75, 9.4, 9.4), 2.9), False, False),
    ]


def _section(hand, digit, bone, s):
    """Half width -X, +X, dorsal, palmar, exponent. One straight taper per
    digit: joints get no swell, waist, fold or ring of their own."""
    (left, right), d = hand.sides, hand.depth
    c = hand.skeleton.lengths(digit)[2]
    if bone == 2 and s > 9.:                            # almond tip, flat pad
        k = 1.07 if digit == "thumb" else 1.
        at = lambda *v: float(np.interp((c - s) / (c - 8.5), [0., .13, .32, .62, 1.], v))
        r = at(4., 7.0, 10.0, 11.4, right)
        # The returning arm still stands on +X here, whatever the bone length.
        if s < 11.2:
            r = max(r, 11.5)
        return (at(4., 7.0, 9.8, 11.2, left) * k, r * k, at(3., 5.3, 7.8, 8.9, d + .7) * k,
                at(3.4, 5.9, 8.4, 9.4, d + .8) * k, at(2.4, 2.5, 2.7, 3.2, SQUARE))
    if bone:
        return left, right, d + .95, d + 1.0, SQUARE
    return left, right, d + 1.2, d + 1.3, 3.5


def _parts():
    from . import fingers, thumb
    return [*fingers.build(), *thumb.build()]


def _palm():
    from .palm import build, cuff_tongue
    guard = cq.Solid.makeBox(59., 40., 8.6, (-29.5, 4., 9.))
    return [guard, cuff_tongue(), *(q.shape for q in build() if q.name == "palm_frame"
                     or q.name.endswith("_seat") or "shield" in q.name)]


def _cuff():
    from .palm import CUFF_XY, cuff_tongue
    return SimpleNamespace(tongue=cuff_tongue(), bore=(63.2, 31.2, 8.6), screws=CUFF_XY,
                           land=-17., lane=2.2)


PALM = np.array([
    [2.6, 35.0, 35.0, 19.0, 19.6, 4.8],
    [6.8, 36.8, 37.0, 20.2, 19.0, 4.6],
    [13., 38.8, 39.6, 20.3, 18.0, 3.9],
    [22., 42.6, 44.2, 20.4, 17.2, 3.6],
    [32., 46.4, 48.8, 20.2, 17.0, 3.4],
    [42., 49.6, 51.8, 19.7, 17.0, 3.3],
    [52., 51.8, 52.8, 18.4, 16.8, 3.2],
    [63., 53.0, 53.6, 17.0, 16.0, 3.1],
    [74., 53.6, 54.0, 15.8, 14.8, 3.0],
    [86., 53.8, 54.0, 14.0, 13.4, 2.9],
    [100., 53.8, 53.8, 12.0, 12.2, 2.8],
])
THENAR = ((-9.5, 12.5, -64, -45, 19.5, 19.0, 28., .35, .02),
          (-5.5, 6.0, -52, -45, 16.8, 16.0, 24., .7, .04),
          (-1.5, 1.6, -34, -48, 14.6, 13.4, 17.5, 1., .08),
          (4.0, 0., -14, -53, 13.9, 12.2, 13.2, 1., .3),
          (10.5, 0., 0, -57, 13.2, 11.3, 11.4, 1., .4))


@lru_cache(maxsize=1)
def baseline() -> Hand:
    from .mounts import seat
    return Hand(skeleton, _REAR, _FRONT, seat().BoundingBox().zmax, .50, .10, .50, _section,
                (.62, .32, .13), (99., 110.5, 109.5, 98.2, 90.5), PALM, THENAR,
                _drives, _parts, _palm, _cuff)
