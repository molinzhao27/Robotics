"""Original simplified envelopes. These are reference components and are never sliced."""

import cadquery as cq
import numpy as np

from deskarm.geometry import (
    ECC,
    FORE,
    H_FRONT,
    H_REAR,
    HM_SPAN,
    PLATE,
    ROLL_X,
    SHOULDER,
    UPPER,
    WRIST_CHEEK,
)
from deskarm.pivot import CROSS

from .base import BOLT_R, HOLD, KEEP_SEAT, POST, STRAP_SEAT, YAW_Z
from .channel import SOCKET_SEAT
from .common import (
    BRASS,
    COPPER,
    INK,
    METAL,
    SHELL,
    STEEL,
    T,
    X,
    Y,
    Z,
    bore,
    box,
    cyl,
    drill_horn,
    poly,
    rot,
    subtract,
    transform,
    union,
)
from .edge import HEAD_H, HEAD_R
from .hand import REAR, UNIT
from .links import HORN_SEAT, LUGS, ROLL_LUGS


def hardware(d):
    # HM parts use the mount mid-plane as origin (shift of 0.80 vs vendor STEP).
    # Keep projections on the two lower face panels out of the linear slide paths.
    hp = union(
        box(-35.11, 10.11, -14.75, 14.25, -12.36, 12.36, 2.0, "Y"),
        box(-34.5, -6.5, -16.25, 15.75, -12.2, 12.2, 1.9, "Y"),
        box(-33.65, -10, -17.35, -15.85, -6.8, 6.8, 1.75, "Y"),
        box(-29, -19.7, 15.5, 17.65, -8.75, 8.75, 1.1, "Y"),
    )
    hp = subtract(hp, box(-16.3, -11.5, 10, 18, -9.55, 9.55))
    for z in (-10.25, 10.25):
        hp = subtract(
            hp,
            bore(1.64, 10, 17, Y, -32.75, z),
            bore(1.64, 10, 17, Y, -8.3, z),
            bore(1.64, -17, -11, Y, -8.3, z),
        )
    # Heads supplied flush to the two factory recesses, before attaching anything.
    hp = union(hp, *[cyl(1.49, -17.19, -16.1, Y, -32.75, z) for z in (-10, 10)])
    strip = box(-35.14, 10.14, -8.48, 3.99, -12.39, 12.39, 2.05, "Y")
    hp = subtract(hp, box(-40, 12, -8.48, 3.99, -15, 15))
    # Horn geometry follows the moving link. Passive disk is not a second actuator.
    for i, (body, carrier, post, other) in enumerate(
        (
            ("base", "turret", T(z=YAW_Z) @ rot("x", -90), T(z=YAW_Z) @ rot("x", -90)),
            ("turret", "upper", T(z=SHOULDER) @ rot("y", -90), np.eye(4)),
            ("upper", "fore", T(UPPER), np.eye(4)),
            ("fore", "wrist", T(FORE), np.eye(4)),
        ),
        start=1,
    ):
        d.add(f"J{i}_HX-35HM", body, hp, INK, pose=post, grams=45)
        d.add("HM_belt", body, strip, COPPER, pose=post, grams=21 if i > 1 else 23)
        for z in [-4.9, 4.9]:
            d.add(
                "5264",
                body,
                box(-16.15, -11.65, 10, 14.25, z - 4.6, z + 4.6, 0.35, "Y"),
                SHELL,
                pose=post,
                grams=0,
            )
        r = HM_SPAN / 2
        for side in [-1] if i == 1 else [-1, 1]:
            face = side * r
            a, b = sorted((face, face - side * 3.5))
            disk = drill_horn(cyl(10, a, b, Y), Y, a - 1, b + 1, centre=3.2)
            d.add(f"J{i}_horn", carrier, disk, METAL, pose=other, grams=2.5)
            hub = union(
                cyl(3.0, *sorted(((14.75 if side < 0 else 14.25) * side, side * (r - 3.50))), Y),
                cyl(1.45, *sorted(((r - 3.6) * side, r * side)), Y),
                cyl(3.05, *sorted((r * side, side * (r + 1.3))), Y),
            )
            d.add("shaft", carrier, hub, BRASS, pose=other, grams=0)
    for j, body, child, origin, orientation in [
        (5, "hand", "wrist", ROLL_X, 180),
        (6, "hand", "hook", 0, 0),
    ]:
        p = T(origin) @ UNIT @ rot("z", orientation) if j == 5 else CROSS
        case = union(
            box(-14.5, 14.5, -12.35, 12.35, -35, 10, 1.9, "X"),
            box(-H_REAR, 16, -12.25, 12.25, -34.9, -6.2, 1.8, "X"),
            box(-18.1, -15.7, -9.3, 9.3, -30.05, -17.4, 0.7, "X"),
            cyl(3, -18.5, -14, X),
        )
        case = subtract(case, box(-19, -10, -9.5, 9.5, -16.5, -11.5))
        case = subtract(
            case, *[bore(1.7, -18, -11, X, y, z) for y in (-10.25, 10.25) for z in (-8.3, -32.8)]
        )
        d.add(f"J{j}_HX-35H", body, case, INK, pose=p, grams=49)
        for y in (-4.9, 4.9):
            d.add(
                "5264",
                body,
                box(-14.5, -10, y - 4.5, y + 4.5, -16.3, -11.7, 0.6, "X"),
                SHELL,
                pose=p,
                grams=0,
            )
        disk = drill_horn(cyl(10, H_FRONT - 3.3, H_FRONT, X), X, 15, 22, centre=3.2)
        front = T(ROLL_X) @ UNIT @ rot("z", 180) if j == 5 else CROSS
        d.add(f"J{j}_horn", child, disk, METAL, pose=front, grams=3)
        d.add(
            "shaft",
            child,
            union(
                cyl(2.95, 14.5, H_FRONT - 3.3, X),
                cyl(1.5, 16, H_FRONT, X),
                cyl(3.05, H_FRONT, H_FRONT + 1.3, X),
            ),
            BRASS,
            pose=front,
            grams=0,
        )
    screw_heads(d)


def button(radius, start, end, axis, a, b):
    """Illustrative low head with a recessed hex. The shank lives in the joint spec."""
    # Negative-side screws face outwards too.
    sign = -1 if axis == Y and start < 0 else 1
    face = end if sign == 1 else start
    cut = sorted((face + 0.2 * sign, face - 0.72 * sign))
    socket = [
        (a + radius * 0.40 * np.cos(t), b + radius * 0.40 * np.sin(t))
        for t in np.arange(6) * np.pi / 3
    ]
    return subtract(cyl(radius, start, end, axis, a, b), poly(socket, *cut, axis))


def screw_heads(d):
    """Indicative external heads. Lengths are specified in the assembly notes."""
    # Batched per rigid frame to keep rendering inexpensive.
    for body, length in (("upper", UPPER), ("fore", FORE), ("wrist", None)):
        heads = []
        for s in [-1, 1]:
            seat = SOCKET_SEAT if length else WRIST_CHEEK + PLATE
            mount = LUGS if length else ROLL_LUGS
            for x, z in mount:
                heads.append(
                    button(
                        HEAD_R,
                        *sorted((seat * s, (seat + HEAD_H) * s)),
                        Y,
                        x + (length or ROLL_X),
                        z,
                    )
                )
            for x, z in ((7, 0), (-7, 0), (0, 7), (0, -7)):
                heads.append(button(1.9, *sorted((HORN_SEAT * s, (HORN_SEAT + 1.4) * s)), Y, x, z))
        d.add("fork_heads", body, cq.Compound.makeCompound(heads), STEEL, grams=6 if length else 12)

    for x in HOLD:
        for y in (-16.6, 16.6):
            d.add(
                "strap_head",
                "base",
                button(HEAD_R, STRAP_SEAT, STRAP_SEAT + HEAD_H, Z, x, y),
                STEEL,
                grams=1.0,
            )
    for p in POST:
        d.add(
            "keeper_head",
            "base",
            button(HEAD_R, KEEP_SEAT, KEEP_SEAT + HEAD_H, Z, BOLT_R, 0),
            STEEL,
            grams=1,
            pose=p,
        )
    for body, frame in (
        ("turret", T(z=SHOULDER) @ rot("y", -90)),
        ("upper", T(UPPER)),
        ("fore", T(FORE)),
    ):
        bolts = []
        for z in (-10.25, 10.25):
            bolts.extend(
                [button(1.86, -21.26, -19.86, Y, -8.3, z), button(1.86, 19.45, 20.85, Y, -32.75, z)]
            )
        d.add("case_heads", body, cq.Compound.makeCompound(bolts), STEEL, grams=0, pose=frame)
    # Retaining M2s for the H cases. Face the hex sockets toward the previous joint.
    for body, pos, angle in (("hand", ROLL_X, 180), ("hand", 0, 0)):
        bolts = []
        for y in (-10.25, 10.25):
            for z in (-8.3, -32.8):
                bolts.append(transform(button(1.9, -REAR, -REAR + 1.4, X, y, -z), rot("y", 180)))
        d.add(
            "back_heads",
            body,
            cq.Compound.makeCompound(bolts),
            STEEL,
            grams=0,
            pose=T(pos) @ UNIT @ rot("z", angle) if pos else CROSS,
        )
    for y, z in ((7, 0), (-7, 0), (0, 7), (0, -7)):
        d.add(
            "flange_head",
            "wrist",
            button(1.9, ROLL_X - H_FRONT - 4.9, ROLL_X - H_FRONT - 3.5, X, y + ECC, z),
            STEEL,
            grams=0,
        )
        d.add("disc_head", "turret", button(1.9, 67.5, 68.9, Z, y, z), STEEL, grams=0)
