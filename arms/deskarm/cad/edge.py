"""Wraparound desk saddle. All distances in mm relative to the desk surface.

The kinematic chain is independent of desktop thickness. For the reference
assembly only, the MDF/wood top would occupy X>=EDGE, -THICK<=Z<=0.
"""

import math

import cadquery as cq

from .common import (
    BLACK,
    ELASTOMER,
    M3,
    METAL,
    PETG,
    PILOT,
    STEEL,
    T,
    X,
    Y,
    Z,
    bore,
    box,
    cyl,
    poly,
    rot,
    subtract,
    transform,
    union,
)

EDGE = -38.0
THICK = 20.0  # example only
MINIMUM, MAXIMUM = 12.0, 32.0
FACE = 14.0
FLOOR = 19.0
# Raised seats in the deck take M3 x 25. Nut, washer and 3.5 mm tip height
# are those of an M3 x 16 on the bare floor.
SEAT = FLOOR + 9.0
SCREW_X = -18.0
REAR = -60.0
POD_Z = -26.0
BOLTS = [(-7, s * 25.6) for s in (-1, 1)] + [(20, s * 9.5) for s in (-1, 1)]
HEAD_R, HEAD_H = 2.85, 1.65  # largest M3 button head, 5.70 x 1.65
# Pod screws share the M3 x 25 of the deck. Local z of the head seat, on a
# 0.2 mm layer line when printed roof down. The tip stops 8.1 mm in the spine.
POD_SEAT = 19.4
POD_BORE = 6.35
# The board sits on the four underside mounting lands. Printed fences stop
# sideways motion, the lid limits lift without clamping the circuit board.
PCB_BOTTOM, PCB_THICK, PCB_STOP = 9.7, 1.6, 11.8
# Z measured from the upper desk face, except pad dimensions measured
# down from the underside. Small and large setups share all hardware.
JAW = -49.6
SWITCH, RISE = 22.0, 10.0
POSTS = (-23.5, 23.5)
LINER, PAD, LAND = 1.6, 9.6, 4.4
TAIL_BORE = 4.0
WASHER, NUT = 0.5, 2.4
WHEEL_R, WHEEL_H, RIM_BEVEL = 16.5, 4.0, 1.4
MOVING = frozenset(
    ("33_pad", "40_lower_liner", "pad_stud", "pad_head_washer", "pad_lock_washer", "pad_nut")
)
ADJUSTERS = frozenset(("35_wheel", "jack_nut", "jack_washer"))


def hexagon(x, y, af, lo, hi):
    r = af / math.sqrt(3)
    return poly(
        [(x + r * math.sin(i * math.pi / 3), y + r * math.cos(i * math.pi / 3)) for i in range(6)],
        lo,
        hi,
    )


def controller_pose(bx):
    # Present the power and USB connectors downwards behind the desk edge.
    return T(REAR + 2.5, 0, POD_Z) @ rot("y", -90) @ T(-bx)


def standoffs():
    """Broad head seats, each webbed into the servo rail or the front stop."""
    for x, y in BOLTS:
        if x < 0:
            web = box(x - 5.5, x + 5.5, *sorted((math.copysign(20, y), y)), FLOOR - 1, SEAT)
        else:
            web = box(14, x, y - 5.5, y + 5.5, FLOOR - 1, SEAT)
        yield union(cyl(5.5, FLOOR - 1, SEAT, Z, x, y), web)


def sleeve(deck):
    """Keep the six thrust pads and J1 datum, cut away the old mounting plate."""
    from .base import PEDESTAL

    deck = union(deck.intersect(cyl(PEDESTAL, FACE, 81)).clean(), *standoffs())
    deck = subtract(
        deck,
        # Open floor under J1 connectors; the saddle closes this from below.
        box(-55, -6, -9.2, 9.2, 13, 21.2, 1.8),
        poly(
            [(-10, 11), (10, 11), (10, 21.8), (2.5, 29.3), (-2.5, 29.3), (-10, 21.8)], -53, -34.9, X
        ),
        *[bore(M3, 13, SEAT + 2, Z, x, y) for x, y in BOLTS],
    )
    return deck


def saddle():
    # The entire C is extruded sideways. In the print, every perimeter spans
    # both jaws and follows the inside radii continuously around the spine.
    p = (
        cq.Workplane("XZ", origin=(0, 36, 0))
        .moveTo(-50, FACE)
        .lineTo(26, FACE)
        .threePointArc((28.828427, 12.828427), (30, 10))
        .lineTo(30, 5.6)
        .threePointArc((28.828427, 2.771573), (26, LINER))
        .lineTo(-36, LINER)
        .threePointArc((-40.242641, -0.157359), (-42, -4.4))
        .lineTo(-38, -8.5)
        .lineTo(-38, -13.5)
        .lineTo(-42, -17.5)
        .lineTo(-42, JAW + 10)
        .threePointArc((-39.071068, JAW + 2.928932), (-32, JAW))
        .lineTo(-5, JAW)
        .threePointArc((-2.171573, JAW - 1.171573), (-1, JAW - 4))
        .lineTo(-1, JAW - 14)
        .threePointArc((-2.757359, JAW - 18.242641), (-7, JAW - 20))
        .lineTo(-50, JAW - 20)
        .threePointArc((-57.071068, JAW - 17.071068), (-60, JAW - 10))
        .lineTo(-60, 4)
        .threePointArc((-57.071068, 11.071068), (-50, FACE))
        .close()
        .extrude(72)
        .val()
    )
    p = cq.Workplane(obj=p).faces("|Y").edges().chamfer(1.25).val()
    # Tail guides and two independent locating sockets for the low-desk riser.
    p = subtract(
        p,
        *(bore(TAIL_BORE, JAW - 21, JAW + 1, Z, SCREW_X, y) for y in POSTS),
        *(bore(7, JAW - 3.4, JAW + 1, Z, SCREW_X, y) for y in (-8, 8)),
    )
    for x, y in BOLTS:
        p = subtract(p, bore(M3, 0, 16, Z, x, y), hexagon(x, y, 5.85, 0, 6.7))
    return subtract(p, *[bore(PILOT, REAR - 1, REAR + 11, X, s * 30, POD_Z) for s in (-1, 1)])


def washer(x, y, z):
    return subtract(cyl(3.5, z, z + WASHER, Z, x, y), bore(3.2, z - 1, z + 1, Z, x, y))


def nut(x, y, z):
    return subtract(hexagon(x, y, 5.5, z, z + NUT), bore(3.08, z - 1, z + 4, Z, x, y))


def stud(x, y, z):
    return union(cyl(1.48, z - 25, z, Z, x, y), cyl(HEAD_R, z, z + HEAD_H, Z, x, y))


def hardware(d):
    for x, y in BOLTS:
        d.add("saddle_bolt", "base", stud(x, y, SEAT + WASHER), STEEL, grams=1.5)
        d.add("saddle_nut", "base", nut(x, y, 4.3), METAL, grams=0.35)
        d.add("saddle_washer", "base", washer(x, y, SEAT), METAL, grams=0.12)


def pad():
    # The underside is a single flat bed face. Both button heads and their
    # washers are sunk below the TPU. The axle nuts clamp a 5.2 mm land.
    p = box(-16, 16, -34, 34, -PAD, -LINER, 5.5)
    for y in POSTS:
        p = subtract(p, bore(M3, -PAD - 1, 0, Z, 0, y), bore(7.7, -LAND, 0, Z, 0, y))
    return p


def riser():
    # Its flat face takes the adjusting washers. A pair of locating pins
    # engages the fixed jaw even when the stud tails are short of that jaw.
    r = box(-13, 13, -33, 33, 0, RISE, 4)
    for s in (-1, 1):
        pin = cyl(3.2, -2.6, 0.5, Z, 0, 8 * s)
        r = union(r, cq.Workplane(obj=pin).faces("<Z").edges().chamfer(0.55).val())
    return subtract(r, *(bore(TAIL_BORE, -1, RISE + 1, Z, 0, y) for y in POSTS))


def wheel():
    # A through hex at the lower face lets the nut sit on steel. The
    # upper relief clears the stationary axle nut at minimum opening.
    # The print functions as a socket only. No printed thread or bearing.
    r = WHEEL_R
    # Relieve the edge next to the root fillet. Keep a 2.2 mm tall
    # scalloped rim for the fingertips above the flared bottom layers.
    part = (
        cq.Workplane(obj=cyl(r, 0, WHEEL_H))
        .faces("<Z")
        .edges()
        .chamfer(RIM_BEVEL)
        .faces(">Z")
        .edges()
        .chamfer(0.4)
        .val()
    )
    cuts = [
        transform(cyl(1.9, -1, WHEEL_H + 1, Z, r + 1.0, 0), rot("z", a)) for a in range(0, 360, 15)
    ]
    return subtract(part, *cuts, hexagon(0, 0, 5.85, -1, WHEEL_H + 1), bore(8, 2.6, WHEEL_H + 1))


def upper_liner():
    # The four pegs enter the unused ends of the existing deck nut pockets.
    plate = box(-34, 26, -33, 33, 0, LINER, 3.5)
    plate = cq.Workplane(obj=plate).faces("<Z").edges().chamfer(0.4).val()
    for x, y in BOLTS:
        peg = hexagon(x, y, 5.65, LINER - 0.5, LINER + 1.6)
        plate = union(plate, cq.Workplane(obj=peg).faces(">Z").edges().chamfer(0.3).val())
    return subtract(plate, *(bore(4.0, LINER, LINER + 2.6, Z, x, y) for x, y in BOLTS))


def lower_liner():
    # Print desk face down. Only the rounded ends wrap part 33. The lips
    # grow at 45 degrees, then turn back to avoid support inside the clips.
    fit, wall, bite = 0.2, 1.6, 1.1
    e = fit + wall
    outer = box(-16 - e, 16 + e, -34 - e, 34 + e, -PAD, 0, 5.5 + e)
    outer = cq.Workplane(obj=outer).faces(">Z").edges().chamfer(0.4).val()
    face = box(-16, 16, -34, 34, -LINER, 0, 5.5)
    face = cq.Workplane(obj=face).faces(">Z").edges().chamfer(0.4).val()
    cup = subtract(outer, box(-16 - fit, 16 + fit, -34 - fit, 34 + fit, -20, -LINER, 5.5 + fit))
    parts = [face]
    y0, y1, z = 34 + fit, 34 + e, -PAD + 0.2
    for s in (-1, 1):
        parts.append(cup.intersect(box(-30, 30, *sorted((s * 26, s * 60)), -20, 1)))
        pts = [
            (y1, z + 1),
            (y0, z + 1),
            (y0, z),
            (y0 - bite - fit, z - bite - fit),
            (y0 - bite - fit + 0.4, z - 2.0),
            (y1, z - 2.0),
        ]
        parts.append(poly([(s * y, h) for y, h in pts], -9, 9, X))
    return union(*parts)


def pressure_parts(d):
    # Both M3 x 25 screws point down. The top nuts stay snug on the pad.
    # Turn only the lower nuts. The common reference scene is a 20 mm top.
    floating = T(SCREW_X, 0, -THICK)
    bearing = JAW + (RISE if THICK < SWITCH else 0)
    d.add(
        "33_pad",
        "base",
        pad(),
        PETG,
        pose=floating,
        up="+Z",
        group="saddle",
        note="Recesses up. Insert two M3 x 25 from above, threads down. Washers under heads and upper nuts.",
    )
    d.add(
        "34_riser",
        "base",
        riser(),
        PETG,
        pose=T(SCREW_X, 0, JAW),
        up="-Z",
        group="saddle",
        note="For desks 12 to under 22 mm only. Print pins up, install pins down in 32. Omit for 22 to 32 mm.",
    )
    d.add(
        "39_upper_liner",
        "base",
        upper_liner(),
        ELASTOMER,
        up="+Z",
        group="saddle",
        note="Same 95A as 38. Desk face on bed. Seat pegs below the four deck nuts, flat against 32.",
    )
    d.add(
        "40_lower_liner",
        "base",
        lower_liner(),
        ELASTOMER,
        pose=floating,
        up="-Z",
        group="saddle",
        note="Same 95A as 38. Desk face on bed. Stretch ends over 33 after installing both studs.",
    )
    knob = wheel()
    for y in POSTS:
        d.add("pad_stud", "base", stud(0, y, -LAND + WASHER), STEEL, pose=floating, grams=1.5)
        d.add("pad_head_washer", "base", washer(0, y, -LAND), METAL, pose=floating, grams=0.12)
        d.add(
            "pad_lock_washer", "base", washer(0, y, -PAD - WASHER), METAL, pose=floating, grams=0.12
        )
        d.add("pad_nut", "base", nut(0, y, -PAD - WASHER - NUT), STEEL, pose=floating, grams=0.35)
        seat = T(SCREW_X, y, bearing)
        d.add("jack_washer", "base", washer(0, 0, 0), METAL, pose=seat, grams=0.12)
        d.add("jack_nut", "base", nut(0, 0, WASHER), STEEL, pose=seat, grams=0.35)
        d.add(
            "35_wheel",
            "base",
            knob,
            PETG,
            pose=seat @ T(0, 0, WASHER),
            up="+Z",
            group="saddle",
            note="Two identical wheels. Wide relief up. Hex down over M3 nut on washer. Alternate small fingertip turns only.",
        )


def controller(d, bx, cover):
    # The tray and lid are common to the left and right edge. No screws in the desk.
    pose = controller_pose(bx)
    rear = box(bx - 24, bx + 24, -34.5, 34.5, 2.5, 6.0, 5)
    # Keep every post, guide and stop printable from the flat face. No
    # snap hooks, screws or preload on the PCB. The two lid bolts retain it.
    for sx in (-1, 1):
        for sy in (-1, 1):

            def corner(x1, x2, y1, y2, z1, z2, sx=sx, sy=sy):
                return box(
                    *sorted((bx + sx * x1, bx + sx * x2)), *sorted((sy * y1, sy * y2)), z1, z2, 0.45
                )

            rear = union(
                rear,
                # Keep the board on its bare corners, away from the USB solder tabs.
                corner(12, 16, 17.8, 20.8, 5, PCB_BOTTOM),
                # Longer upper rails react to a plug inserted from the lower edge.
                corner(16.9, 18.9, 14 if sx > 0 else 17.8, 23.4, 5, 11.5),
                corner(11.5, 18.9, 21.4, 23.4, 5, 11.3),
            )
            # The corners are clear of the plug corridor. Contact, if any,
            # is restricted to the periphery of the mounting lands.
            cover = union(cover, corner(11.85, 15.9, 18.25, 25.3, PCB_STOP, 26))
    for s in (-1, 1):
        rear = subtract(rear, box(bx - 5.4, bx + 5.4, *sorted((s * 22.85, s * 26.15)), 1, 7, 0.7))
        y = s * 30
        ear = cyl(4.5, 6, 27.6, Z, bx, y)
        bridge = box(bx - 4.5, bx + 4.5, *sorted((s * 25.85, s * 30)), 6, 27.6)
        # Relief for the cover tabs built into part 30.
        cover = union(cover, ear, bridge)
        rear = subtract(rear, bore(M3, 1, 8, Z, bx, y))
        well = bore(POD_BORE, POD_SEAT, 29, Z, bx, y)
        # Printed roof down, the seat is a ceiling. Two stepped layers let it
        # bridge wall to wall before the round hole starts. No support.
        half = M3 / 2
        slot = box(bx - 4, bx + 4, y - half, y + half, POD_SEAT - 0.2, POD_SEAT + 0.1)
        slot = slot.intersect(bore(POD_BORE, POD_SEAT - 1, POD_SEAT + 1, Z, bx, y))
        square = box(bx - half, bx + half, y - half, y + half, POD_SEAT - 0.4, POD_SEAT)
        cover = subtract(cover, bore(M3, 4, 30, Z, bx, y), well, slot, square)
        d.add(
            "pod_screw",
            "base",
            union(
                cyl(1.29, POD_SEAT - 25, POD_SEAT, Z, bx, y),
                cyl(HEAD_R, POD_SEAT, POD_SEAT + HEAD_H, Z, bx, y),
            ),
            STEEL,
            pose=pose,
            grams=1.5,
        )
    d.add(
        "30_bus_lid",
        "base",
        cover,
        BLACK,
        pose=pose,
        up="-Z",
        group="pod",
        note="Print roof down, no support. Two low M3 x 25 in the wells, 2 mm hex key. USB and power point down when installed.",
    )
    d.add(
        "31_bus_tray",
        "base",
        rear,
        BLACK,
        pose=pose,
        up="+Z",
        group="pod",
        note="Seat the unpowered board gently inside the four corner guides. Check underside clearance. Install with lid 30, no screws through the PCB.",
    )


def gauge():
    # Thin unloaded C template. Right opening 32, left opening 12.
    # Fit the long upper tongue on the work surface. The lower feeler
    # sweeps 42 mm under the edge with no force. Check again directly below the top.
    g = poly(
        [
            (-40, -2),
            (-40, -12),
            (-21, -12),
            (-21, -24),
            (-40, -24),
            (-40, -37.5),
            (42, -37.5),
            (42, -32),
            (0, -32),
            (0, 0),
            (68, 0),
            (68, 5),
            (-32, 5),
        ],
        0,
        3.2,
        Y,
    )
    g = subtract(
        g,
        bore(7.7, -1, 4, Y, -30, -30.75),
        bore(6.35, -1, 4, Y, -10, -13),
        hexagon_test(-10, -28, 5.85),
    )
    return g


def hexagon_test(x, z, size):
    # Transfer the nut pocket across flats to the first-fit card.
    return transform(hexagon(0, 0, size, -1, 4), T(x, 0, z) @ rot("x", -90))


def edge_parts(d, bx, cover):
    d.add(
        "32_saddle",
        "base",
        saddle(),
        PETG,
        up="+Y",
        group="saddle",
        note="Print on its broad C side. Check both stud bores and riser sockets. Inspect continuous jaw perimeters.",
    )
    pressure_parts(d)
    hardware(d)
    controller(d, bx, cover)
    d.add(
        "00f_edge",
        "check",
        gauge(),
        BLACK,
        up="+Y",
        group="check",
        note="Unloaded desk gauge only. Top tongue 68 mm, bottom 42 mm. Try 5.85 AF nut, 6.35 head and 7.7 washer holes.",
    )
