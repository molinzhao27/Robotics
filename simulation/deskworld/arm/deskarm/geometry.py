"""Physical design datums in millimetres and radians. +X forward, +Y left, +Z up.

Math and CAD use the same frame at each joint. Positive pitch lifts the distal
link, i.e. rotation about -Y. The final joint is the swing of the directly driven hook.
"""

from __future__ import annotations

import os
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

SOURCE = Path(__file__).resolve().parents[1]
PROFILE_NAME = "talon"
if os.environ.get("DESKARM_VARIANT", PROFILE_NAME) != PROFILE_NAME:
    raise ValueError("Talon is the only arm. Unset DESKARM_VARIANT to use it.")
ROOT = SOURCE / PROFILE_NAME
ASSEMBLIES = ("Deskarm-Talon",)
TURNTABLE = 64.0  # underside of rotating deck
SHOULDER = TURNTABLE + 7 + 62
UPPER, FORE = (210.0, 258.0)
ROLL_X = 48.5  # measured from wrist pitch
CX, CZ = 103.0, -4.5  # transverse J6 axis point in the neutral hand
ECC = 11.781  # J5 offset and J6 pivot Y, relative to symmetric palm
# The angled contact is a round cap. Its working centre and the extreme
# plastic coordinate are different. The pivot is offset from the centre.
ROUND_CENTRE = (166.0, 15.0)
ROUND_RADIUS = 3.0
TIP = ROUND_CENTRE[0]
CLAW_END = 167.4
POKE = (TIP + ROUND_RADIUS, -ROUND_CENTRE[1], 0.0)
END = POKE[0]
MID_GAP = 24.0
GAP_MIN, GAP_MAX = 2.0, (48.0)
ARM = TIP - CX
OFF = ROUND_CENTRE[1] - ECC
_FIXED = -ROUND_CENTRE[1] - ECC
_RADII = (np.hypot(ARM, OFF), np.hypot(ARM, _FIXED))
_NEUTRAL = np.arctan2(OFF, ARM) - np.arctan2(_FIXED, ARM)


def opening_angle(width):
    """Positive, non-crossing branch of the aperture measured between contacts."""
    a, b = _RADII
    chord = np.asarray(width) + 2 * ROUND_RADIUS
    return np.arccos((a * a + b * b - chord * chord) / (2 * a * b)) - _NEUTRAL


def gap(q6):
    dx = ARM * (np.cos(q6) - 1) - OFF * np.sin(q6)
    dy = ARM * np.sin(q6) + OFF * np.cos(q6) - _FIXED
    return np.hypot(dx, dy) - 2 * ROUND_RADIUS


HM_SPAN = 40.50  # horn mounting planes on the vendor STEP version
H_FRONT = 19.50  # provisional H centre to installed main horn
H_REAR = 16.0  # provisional H centre to rear case mounting land
CHEEK = 22.25  # unchanged seating plane on socket 09
WRIST_CHEEK = 26.5  # clear of the eccentric roll flange
PLATE = 3.75  # pitch cheek thickness at horn
FORE_FACE = CHEEK + PLATE
UPPER_FACE = FORE_FACE + 4.20  # widen the upper pair across the elbow
FOLD_GAP = 1.25  # mm per side between nested surfaces


def link_name(name, sign):
    """Positive Y is left when looking along the extended arm from its base."""
    return name + ("_L" if sign > 0 else "_R") if name.startswith(("06_", "07_")) else name


NAMES = ("yaw", "shoulder", "elbow", "pitch", "roll", "claw")
MODELS = ("HX-35HM",) * 4 + ("HX-35H",) * 2
AXES = ((0, 0, 1), (0, -1, 0), (0, -1, 0), (0, -1, 0), (1, 0, 0), (0, 0, 1))
# These are design windows. The Cartesian product contains collisions.
LOW = np.r_[np.radians([-82, 12, -150, -100, -84]), opening_angle(GAP_MIN)]
HIGH = np.r_[np.radians([82, 115, -12, 52, 84]), opening_angle(GAP_MAX)]
OPEN = 37.0
EXAMPLE = np.radians([-6, 111, -108, -74, 78, 6])
REACHING = np.radians([0, 111, -93, -46, 44, 10])  # clear side view in the interactive assembly
PROFILE = np.r_[np.radians([0, 113, -85, -28, 27]), np.radians(11)]


def translate(x=0.0, y=0.0, z=0.0):
    result = np.eye(4)
    result[:3, 3] = (x, y, z)
    return result


def rotate(axis: str, angle: float):
    result = np.eye(4)
    result[:3, :3] = Rotation.from_euler(axis, angle).as_matrix()
    return result


def frames(q):
    """Transforms from local part frames to the fixed bench, including the moving finger."""
    yaw, shoulder, elbow, pitch, roll, grip = q
    b = rotate("z", yaw)
    u = b @ translate(z=SHOULDER) @ rotate("y", -shoulder)
    f = u @ translate(UPPER) @ rotate("y", -elbow)
    w = f @ translate(FORE) @ rotate("y", -pitch)
    h = w @ translate(y=ECC) @ rotate("x", roll) @ translate(y=-ECC)
    return dict(
        base=np.eye(4),
        turret=b,
        upper=u,
        fore=f,
        wrist=w,
        hand=h,
        hook=h @ translate(CX, ECC, CZ) @ rotate("z", grip) @ translate(-CX, -ECC, -CZ),
    )


def tcp(q, reach=TIP):
    """Hand datum centred between the pads at the nominal 24 mm grip (mm)."""
    frame = frames(q)["hand"]
    return frame[:3, 3] + reach * frame[:3, 0]


def inverse(x, y, z, tilt=-np.pi / 2, roll=0.0, width=OPEN, reach=TIP):
    """Elbow-down solution for a radial tool pitch. Never clip an unreachable goal."""
    if not np.isfinite([x, y, z, tilt, roll, width, reach]).all():
        raise ValueError("non-finite goal")
    side = ECC * (1 - np.cos(roll))
    up = -ECC * np.sin(roll)
    rho = np.hypot(x, y)
    if rho <= side:
        raise ValueError("target too close to yaw axis")
    az = np.arctan2(y, x) - np.arcsin(side / rho)
    r = np.sqrt(rho**2 - side**2) - reach * np.cos(tilt) + up * np.sin(tilt)
    h = z - SHOULDER - reach * np.sin(tilt) - up * np.cos(tilt)
    cosine = (r * r + h * h - UPPER**2 - FORE**2) / (2 * UPPER * FORE)
    if abs(cosine) > 1 + 1e-10:
        raise ValueError("wrist outside the two-link workspace")
    elbow = -np.arccos(np.clip(cosine, -1, 1))
    shoulder = np.arctan2(h, r) - np.arctan2(FORE * np.sin(elbow), UPPER + FORE * np.cos(elbow))
    q = np.array([az, shoulder, elbow, tilt - shoulder - elbow, roll, opening_angle(width)])
    invalid = (q < LOW - 1e-9) | (q > HIGH + 1e-9)
    if np.any(invalid):
        raise ValueError("joint window exceeded: " + ", ".join(np.array(NAMES)[invalid]))
    return q
