"""Two-piece direct-drive claw and key contact on the fixed finger.

The stationary finger and transverse J6 cradle print as one continuous part.
All dimensions use the neutral hand frame with both soft contacts fitted.
"""

from __future__ import annotations

import cadquery as cq
import numpy as np

from deskarm.geometry import (
    ECC,
    H_FRONT,
    H_REAR,
)

# Local servo X goes to +Z, Y to +X and Z to +Y. Locate the long side over
# the same centreline as the roll stage, leaving a 1.45 mm driver corridor.
from deskarm.pivot import CX, CZ

from .common import (
    BLACK,
    M2,
    M3,
    STEEL,
    X,
    Z,
    bore,
    box,
    cyl,
    drill_horn,
    poly,
    subtract,
    union,
)
from .edge import HEAD_H, HEAD_R
from .hand import MID_END, POSTS
from .hardware import button

SEAT = CZ - H_REAR
BELLY = SEAT - 3.5
ROOT = CZ + H_FRONT
BACK = MID_END + 3.5


def profile(points, lo, hi, r=1.25):
    return (
        cq.Workplane("XY", origin=(0, 0, lo))
        .polyline(points)
        .close()
        .extrude(hi - lo)
        .edges("|Z")
        .fillet(r)
        .val()
    )


def cradle():
    # Build on the wide, flat back. The deep screw stations pass right through
    # to the J5 socket and remain accessible until the transverse motor drops in.
    p = box(MID_END, 119.6, -26.0, 26.0, BELLY, 12.35, 5.2, "Z")
    p = union(p, box(MID_END, BACK, -25.6, 25.6, BELLY, 20.8, 5.95, "X"))
    p = subtract(p, box(BACK, 116, -23.8, 22.55, SEAT, 24, 1.8, "Z"))
    # Remove the last few tenths of material in the insertion path.
    p = subtract(p, box(CX - 12.98, CX + 12.98, -23.88, 22.65, SEAT, 24, 1.6, "Z"))
    # The rear sockets and the unused idler boss protrude below the feet.
    p = subtract(
        p,
        bore(10.6, BELLY - 1, SEAT + 1, Z, CX, ECC),
        box(CX - 11.05, CX + 11.05, ECC - 19.8, ECC - 10.7, BELLY - 1, SEAT + 1, 0.65),
        box(CX - 9.85, CX + 9.85, ECC - 30.56, ECC - 16.85, BELLY - 1, SEAT + 1, 0.65),
        *[
            bore(M2, BELLY - 1, SEAT + 1, Z, CX + u, ECC - v)
            for u in (-10.25, 10.25)
            for v in (8.3, 32.8)
        ],
    )
    from .talon import still

    fixed = still(BELLY)
    p = union(p, fixed)
    p = subtract(
        p,
        *[bore(M3, MID_END - 0.5, BACK + 0.5, X, y, z) for y, z in POSTS],
        *[bore(6.55, BACK, 172, X, y, z) for y, z in POSTS],
    )
    # The long circular driver path at the bottom of the fixed finger would
    # start an isolated line in mid-air near Z=11.1 on the print bed. Use a
    # pitched roof with the apex past the inner jaw face. The screw and tool
    # keep the full circular clearance, and each new layer grows off the last.
    y, z = min(POSTS)  # negative Y and negative Z
    rise = 6.55 / np.sqrt(2.0)
    roof = poly(
        [
            (y - 2.5, z),
            (y - 2.5, z + rise - 2.5),
            (y + 1.30, z + rise + 1.30),
            (y + 3.25, z + 1.3),
            (y + 3.25, z),
        ],
        BACK + 0.02,
        171,
        X,
    )
    return subtract(p, roof)


def moving():
    # Broad top face prints down. A recessed boss keeps the same 3.5 mm web
    # as the common servo horn coupon.
    top = ROOT + 5.55
    disc = cyl(12.4, ROOT, top, Z, CX, ECC)
    from .talon import hook

    finger = hook(profile, disc, ROOT, top)
    finger = drill_horn(finger, Z, ROOT - 1, top + 1, CX, ECC)
    # Keep material between the 4 counterbores. The horn screws seat
    # on the same 3.5 mm land without a 19.8 mm interrupted bridge.
    finger = subtract(
        finger,
        *[
            bore(5.2, ROOT + 3.5, top + 1, Z, CX + dx, ECC + dy)
            for dx, dy in ((7, 0), (-7, 0), (0, 7), (0, -7))
        ],
    )
    return finger


def claw(d):
    d.add(
        "36_cradle",
        "hand",
        cradle(),
        BLACK,
        up="+Z",
        group="claw",
        note="Pocket up. Clean supports from the tongue and both snap bumps. Fit one sleeve.",
    )
    d.add(
        "37_hook",
        "hook",
        moving(),
        BLACK,
        up="-Z",
        group="claw",
        note="Recesses down. Clean both snap bumps. Fit one sleeve with its longer edge inside.",
    )
    from .talon import contact_parts

    contact_parts(d)

    # Original H mounting screws. Local poses follow the rotated J6 case.
    for y, z in POSTS:
        d.add("claw_tie", "hand", button(HEAD_R, BACK, BACK + HEAD_H, X, y, z), STEEL, grams=1.9)
    for dy, dx in ((0.0, 7.0), (0.0, -7.0), (-7.0, 0.0), (7.0, 0.0)):
        d.add(
            "hook_head",
            "hook",
            button(1.9, ROOT + 3.5, ROOT + 4.9, Z, CX + dx, ECC + dy),
            STEEL,
            grams=0.12,
        )
