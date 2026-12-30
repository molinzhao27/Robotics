"""Kinematics of the fixed finger and hinged hook. Distances in mm."""

import math

import numpy as np

from .geometry import CLAW_END, CX, CZ, ECC, GAP_MAX, GAP_MIN, gap, opening_angle, rotate
from .geometry import translate as T

AXIS = T(CX, ECC, CZ)
CROSS = AXIS @ np.array([[0.0, 1, 0, 0], [0, 0, 1, 0], [1, 0, 0, 0], [0, 0, 0, 1]])
TIP = CLAW_END
LIMITS = tuple(np.degrees(opening_angle(w)) for w in (GAP_MIN, GAP_MAX))


def swing(degrees):
    return AXIS @ rotate("z", math.radians(degrees)) @ np.linalg.inv(AXIS)


def nominal_gap(degrees):
    return gap(math.radians(degrees))
