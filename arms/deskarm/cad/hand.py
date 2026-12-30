"""Reversed J5 mounted by the stationary horn. The motor shell turns with the claw."""

import cadquery as cq

from deskarm.geometry import ECC, H_FRONT, H_REAR, ROLL_X
from deskarm.geometry import WRIST_CHEEK as CHEEK

from .common import (
    BLACK,
    M2,
    M3,
    PILOT,
    T,
    X,
    Y,
    bore,
    box,
    cyl,
    drill_horn,
    rot,
    subtract,
    union,
)
from .links import ROLL_LUGS

# The rear J5 cup, carrier and service ring are shared by the two fingers.
UNIT = T(y=ECC) @ rot("x", -90)
J5_FLIP = T(ROLL_X) @ UNIT @ rot("z", 180)
TIE = [(y, z) for y in (-16.15, 16.15) for z in (-25.4, 1.5)]
POSTS = [(z + ECC, -y) for y, z in TIE]
REAR = -H_REAR - 3.5
HALF = 20.8
LENGTH = 25.6
BLEND = 13.0
SKIN = 1.55
J5_LAND = ROLL_X - H_FRONT
MID_START = ROLL_X - REAR
MID_END = MID_START + 14.5


def yoke():
    # 3.5 mm material at the J5 horn. First fasten to the unpowered
    # servo, then connect the two 08 cheeks to the side bores.
    face = J5_LAND
    p = box(face - 9, face, -CHEEK, CHEEK, -14.65, 14.65, 3.5, "X")
    p = cq.Workplane(obj=p).faces("<X").edges().chamfer(0.65).val()
    p = drill_horn(p, X, face - 10, face + 1, ECC, 0)
    p = subtract(p, cyl(9.75, face - 10, face - 3.5, X, ECC, 0))
    for s in (-1, 1):
        p = subtract(
            p, *[bore(PILOT, *sorted((19.1 * s, 28 * s)), Y, ROLL_X + x, z) for x, z in ROLL_LUGS]
        )
    return p


def shell(a, b, inset=0):
    """Cross section centred on the wrist and claw cradle."""
    w = HALF - inset
    h = LENGTH - inset
    return box(a, b, -w, w, -ECC - h, -ECC + h, BLEND - inset, "X")


def motor_wall():
    # Open rear around the existing port surround. The 00b coupon is
    # taken directly from this wall and checks the attachment screws.
    cut = [
        bore(10.6, REAR - 1, -H_REAR + 1, X),
        box(REAR - 1, -H_REAR + 1, -11.05, 11.05, -19.8, -10.7, 0.65, "X"),
        box(REAR - 1, -H_REAR + 1, -9.85, 9.85, -30.56, -16.85, 0.65, "X"),
    ]
    cut += [
        bore(M2, REAR - 1, -H_REAR + 1, X, y, z) for z in (-8.3, -32.8) for y in (-10.25, 10.25)
    ]
    return cut


def rear():
    """A close-fitting socket, printed closed end first. Part 12 faces the wrist."""
    lip = 16.2
    p = shell(REAR, lip)
    p = cq.Workplane(obj=p).faces("<X").edges().chamfer(0.62).val()
    p = subtract(p, shell(-H_REAR, lip + 1, SKIN))
    # Two continuous rails locate the motor body and back the screw seats.
    for s in (-1, 1):
        for z in (-18, -5.9):
            rail = box(
                -H_REAR - 0.5, lip, *sorted((s * 12.78, s * 21.0)), z - 3.35, z + 3.35, 0.8, "X"
            )
            p = union(p, rail.intersect(shell(REAR, lip, 0.65)))
    for y, z in TIE:
        post = cyl(3.27, REAR, -10.2, X, y, z)
        p = union(p, post)
        p = subtract(p, bore(PILOT, REAR - 1, -11.0, X, y, z))
    # Narrow radial vents on the lower return. Clean top arc.
    p = subtract(p, *[box(a, a + 2, -7, 7, -41, -34.9, 0.95, "Z") for a in (-6, -1, 4)])
    return subtract(p, *motor_wall())


def middle():
    """Tie sleeve with side exit. There is a common chamber between the plugs."""
    a, b = MID_START, MID_END
    tube = shell(a, b, 0.3)
    tube = cq.Workplane(obj=tube).faces("|X").edges().chamfer(0.55).val()
    tube = subtract(tube, shell(a - 1, b + 1, 2.85))
    for y, z in TIE:
        tube = union(tube, cyl(3.38, a, b, X, y, z))
        tube = subtract(tube, bore(M3, a - 1, b + 1, X, y, z))
    # Local relief for the eight case screw heads on the hidden faces.
    for start, end in ((a - 0.2, a + 2.1), (b - 2.1, b + 0.2)):
        tube = subtract(
            tube, *[cyl(2.33, start, end, X, y, z) for y in (-10.25, 10.25) for z in (-32.8, -8.3)]
        )
    return subtract(tube, box(a + 2, b - 2, -31, -14, -20.15, -5.15, 3.25, "Y"))


def collar():
    """Flush annulus on the J5 side, with a short internal locating lip."""
    p = shell(16.2, 18.2)
    p = cq.Workplane(obj=p).faces(">X").edges().chamfer(1.45).val()
    p = subtract(p, bore(23.0, 16, 19, X))
    for side in (-1, 1):
        # Locate on the inside of the roll shell, clear of the motor nose.
        lip = subtract(shell(12.25, 16.6, SKIN + 0.18), shell(11.5, 17, SKIN + 1.7))
        p = union(p, lip.intersect(box(12, 17, *sorted((side * 13, side * 31)), -30, -22.6)))
    return p


def hand(design):
    def piece(name, body, part, up, pose, note=""):
        design.add(name, body, part, BLACK, pose=pose, up=up, group="hand", note=note)

    piece(
        "11_yoke",
        "wrist",
        yoke(),
        "-X",
        T(),
        "Fixed to J5 horn before the wrist cheeks. Recess up.",
    )
    piece(
        "12_roll_cup",
        "hand",
        rear(),
        "+X",
        J5_FLIP,
        "J5 points back toward the wrist. Rear face on bed.",
    )
    piece(
        "29_band",
        "hand",
        middle(),
        "+X",
        UNIT,
        "Side window on local +Z for the servo bus. Check plugs before fastening.",
    )
    piece(
        "23_collar",
        "hand",
        collar(),
        "-X",
        J5_FLIP,
        "Show face down. Fit over the J5 horn before part 11.",
    )
