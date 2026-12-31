"""A Seam proportions and keep-outs for the released HAND20 drive stack."""
from __future__ import annotations

from pathlib import Path

import numpy as np

from . import palm, skeleton
from .balanced_shape import CLEAR, CLEAR_SIDE, KNIT, KNIT_SIDE, Profile, Rig
from .core import Part

# y, -X, +X, dorsal, palmar half sizes, exponent
PALM = np.array([
    [2.6, 34.1, 34.1, 17.9, 18.6, 4.6],
    [6.8, 38.0, 37.9, 20.1, 18.6, 4.4],
    [13., 41.4, 40.3, 20.7, 17.8, 4.1],
    [22., 45.6, 43.0, 20.7, 17.2, 3.7],
    [32., 48.2, 45.8, 20.4, 16.8, 3.5],
    [42., 50.2, 48.4, 19.8, 16.4, 3.3],
    [52., 51.6, 50.6, 18.2, 15.8, 3.1],
    [63., 52.8, 52.4, 16.6, 15.0, 3.0],
    [74., 53.4, 53.4, 15.4, 14.0, 2.9],
    [86., 53.6, 53.8, 13.4, 12.8, 2.8],
    [100., 53.0, 53.0, 11.6, 11.8, 2.7],
])

_I, _TAIL = skeleton.CONFIG["interface"], skeleton.CONFIG["interface"]["flat_tail"]
REAR = -_I["motor_length"] / 2 - _TAIL["shoe_depth"] - _TAIL["thickness"]
FRONT = _I["arm_x"][1] + _TAIL["nominal_head_height"]
SEAT = 9.4
DATA = Path(__file__).resolve().parents[1] / "gloves" / "balanced"


def _fixed():
    """Lid, its screws, load frame, cuff hoop, cuff screws and shield posts."""
    return (
        ("box", (-29.5, 4, 9), (29.5, 44, 17.6), 1.5),
        ("box", (-28.4, 5.1, 9), (28.4, 42.9, 18.8), 1.),
        ("box", (-31.5, -1, -5), (31.5, 45, 4), 3.),
        ("box", (-33., -4, -17.), (33., 3.4, 17.), 9.8),
        *[("post", x, y, 1.9, -18.4, 0.) for x, y in palm.CUFF_XY],
        *[("post", x, y, 3., -3.5, 12.) for x, y in palm.SHIELD_XY],
    )


RIG = Rig(
    name="baseline", sk=skeleton, rear=REAR, front=FRONT,
    boss=(9.4, _I["arm_x"][1], _I["boss_diameter"] / 2), heads=(FRONT, 1.3), seat_flat=SEAT,
    profile=Profile(left=-REAR + CLEAR_SIDE + KNIT_SIDE, right=FRONT + CLEAR_SIDE + KNIT_SIDE,
                    back=SEAT + CLEAR + KNIT + .1, pad=SEAT + CLEAR + KNIT + .2, tip=1.05),
    web=(98., 109., 108., 97., 89.), palm=PALM, contacts=DATA / "contacts_baseline.npz",
    fixed=_fixed(), part=Part,
    cuff=palm.cuff_tongue, tip_floor=-5.4)
