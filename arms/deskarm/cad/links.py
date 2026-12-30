"""Sleeves and flat fork plates for the three magnetic pitch joints."""

import cadquery as cq
import numpy as np

from deskarm.geometry import (
    CHEEK,
    FORE,
    FORE_FACE,
    HM_SPAN,
    PLATE,
    ROLL_X,
    SHOULDER,
    UPPER,
    UPPER_FACE,
    WRIST_CHEEK,
    link_name,
)

from .common import (
    BLACK,
    HORN_BCD,
    M2,
    M3,
    PILOT,
    WHITE,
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

LUGS = [(-50.5, 0.0)]
ROLL_LUGS = [(-24.0, -10.55), (-24.0, 10.55)]
REAR_HM = 15.92
FRONT_HM = 16.46
SOCKET = 12.67
# 3.55 mm of material under each head. A 23.8 mm seat puts the white
# recess on layer 11 of 07 and layer 32 of 06. The radial pattern is unchanged.
HORN_SEAT = 23.8
HORN_RECESS = 4.6


def key(length=0.0, female=False):
    """17 x 20 load key. The pocket is open to the plate, with a printable roof."""
    from .common import poly

    x = length + LUGS[0][0]
    e = 0.20 if female else 0.0
    stop = CHEEK - 3.25
    p = box(x - 8.5 - e, x + 8.5 + e, stop - e, CHEEK + 0.5, -10 - e, 10 + e, 2.3 + e, "Y")
    return subtract(
        p,
        poly(
            [
                (x + 4.75 + 2 * e, stop - 0.5),
                (x + 9.5 + 2 * e, CHEEK + 1.0),
                (x + 13, CHEEK + 1.0),
                (x + 13, stop - 0.5),
            ],
            -15,
            15,
        ),
    )


def sleeve(shoulder=False):
    """Motor slips in tail first. Z rails react case torque. Leave both face bulges free."""
    if shoulder:
        # The foot and yaw rotor are printed together. Leave the central
        # channel open for all four J1 horn screws before installing J2.
        part = cyl(26.95, -62, -52.4, X)
        part = union(part, box(-56.5, -35.4, -20, 19.4, -16.6, 16.6, 4.6, "X"))
    else:
        from .common import poly

        body = poly(
            [
                (-66, 14.45),
                (-52, 16.15),
                (-35.4, 16.6),
                (-35.4, -16.6),
                (-52, -16.15),
                (-66, -14.45),
            ],
            -CHEEK,
            CHEEK,
            Y,
        )
        part = subtract(
            body,
            key(female=True),
            key(female=True).mirror("XZ"),
            bore(PILOT, -24, 24, Y, LUGS[0][0], 0),
        )
    # Perimeter stops locate the tail without a broad internal bridge. Relieve the central core from the print bed end.
    part = subtract(part, box(-68, -34.9, -11.5, 11.5, -10.8, 10.8, 3, "X"))
    for side in [-1, 1]:
        a, b = sorted((SOCKET * side, 16.6 * side))
        c, e = sorted((7.85 * side, 16.6 * side))
        sidewall = box(-36.0, -5, -19.86, 19.45, a, b)
        front = box(-36, -5, -19.86, -FRONT_HM, c, e)
        back = box(-36, -23.8, REAR_HM, 19.45, c, e)
        part = union(part, sidewall, front, back)
    # Close the smooth side while clearing the raised case label. The back stays open.
    part = union(part, box(-35.8, -8.2, -19.86, -17.90, -8.45, 8.45))
    part = subtract(part, box(-12.35, -4.7, -21, -18.15, -17, 17))
    part = subtract(part, cyl(10.65, -25, 25, Y), box(-29.9, -18, 15.84, 18.04, -9.65, 9.65))
    for z in [-10.25, 10.25]:
        # The fitted case screws project 0.94 mm on the HM STEP. Their heads
        # must pass the whole rail during insertion, not only the final seat.
        groove = box(-35.32, -4, -17.55, -16.00, *sorted((np.sign(z) * 8.03, np.sign(z) * 11.97)))
        part = subtract(
            part, groove, bore(M2, -22, -15, Y, -8.3, z), bore(M2, 14, 21, Y, -32.75, z)
        )
    return part


def crown():
    outer = box(-9.5, 13.8, -19.86, 15.25, -16.6, 16.6, 8.8, "Y")
    interior = box(-16, 11.8, -21, 16, -14.5, 14.5, 6.8, "Y")
    p = subtract(outer, interior, box(-15, -4.65, -22, 17, -18, 18))
    for side in (-1, 1):
        tab = box(-12.0, 3.0, -19.86, -18.35, *sorted([side * 7.85, side * 16.6]))
        p = union(p, tab)
    return subtract(
        p, cyl(10.65, -21, 17, Y), *[bore(M2, -22, -16, Y, -8.3, z) for z in [-10.25, 10.25]]
    )


def fork(length):
    from .surface import wrist_face

    if length:
        from .channel import channel

        end = UPPER_FACE if length == UPPER else FORE_FACE
        floor = end - PLATE
        # A small lead-in keeps the outer edge away from the crown as the disc turns.
        contact = HM_SPAN / 2
        arm = union(
            channel(length, LUGS),
            cyl(10.35, contact + 0.60, floor + 0.06, Y),
            cq.Solid.makeCone(9.9, 10.35, 0.60, (0, contact, 0), Y),
        )
        if length == UPPER:
            # Buttress the extended shoulder boss above the motor case heads.
            arm = union(arm, cq.Solid.makeCone(10.35, 12.85, 2.6, (0, floor - 2.6, 0), Y))
        return drill_horn(arm, Y, 19, end + 1)

    end = WRIST_CHEEK + PLATE
    p = wrist_face(WRIST_CHEEK, end)
    p = subtract(
        p,
        *[bore(M3, WRIST_CHEEK - 1, end + 1, Y, x + ROLL_X, z) for x, z in ROLL_LUGS],
    )
    return drill_horn(p, Y, WRIST_CHEEK - 1, end + 1)


def links(design):
    carrier = sleeve()
    arch = crown()
    for parent, mount in (
        ("turret", T(z=SHOULDER) @ rot("y", -90)),
        ("upper", T(UPPER)),
        ("fore", T(FORE)),
    ):
        design.add(
            "25_crown",
            parent,
            arch,
            BLACK,
            pose=mount,
            up="+Y",
            group="skins",
            note="Fit after seating the servo. Share the two front case screws.",
        )
    for name, body, length in (
        ("06_upper", "upper", UPPER),
        ("07_forearm", "fore", FORE),
        ("08_wrist", "wrist", None),
    ):
        if length:
            design.add(
                "09_socket",
                body,
                carrier,
                BLACK,
                pose=T(length),
                up="+X",
                group="arms",
                note="Common keyed J3/J4 socket. Pre-thread one M3 pilot per side.",
            )
        outside = UPPER_FACE if length == UPPER else FORE_FACE if length else WRIST_CHEEK + PLATE
        arm = fork(length)
        if not length:
            arm = union(arm, drill_horn(cyl(10.35, HM_SPAN / 2, WRIST_CHEEK, Y), Y, 19, 28))
        r = HORN_BCD / 2
        arm = subtract(
            arm,
            *[
                bore(HORN_RECESS, HORN_SEAT, outside + 1, Y, x, z)
                for x, z in ((r, 0), (-r, 0), (0, r), (0, -r))
            ],
        )
        for sign in (1, -1):
            # Keep the same bed orientation and assembly frame for both hands.
            side = arm.mirror("XY") if length and sign < 0 else arm
            design.add(
                link_name(name, sign),
                body,
                side,
                WHITE if length else BLACK,
                pose=rot("x", 0 if sign > 0 else 180),
                up="-Y",
                group="arms",
                note=(
                    "Matched L/R pair. Both slotted edges face away from the fold. "
                    if length
                    else ""
                )
                + "Outside face down. Clear four head recesses. Four M2 x 6 per plate. Horn boss up.",
            )
