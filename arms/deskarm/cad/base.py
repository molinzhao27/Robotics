"""Fixed desk deck, thrust pads, removable keepers and yaw rotor."""

import cadquery as cq
import numpy as np

from deskarm.geometry import HM_SPAN, TURNTABLE

from .common import (
    BLACK,
    INK,
    M3,
    METAL,
    PILOT,
    WHITE,
    T,
    Z,
    bore,
    box,
    cyl,
    rot,
    subtract,
    transform,
    union,
)

RIM = 30.8
PEDESTAL = 40.0
BOLT_R = 34.5
BORE_R = 28.15
KEEP_TOP = TURNTABLE + 13.65
LIP = TURNTABLE + 7.55
KEEP_SEAT = KEEP_TOP - 2.05
STRAP_SEAT = TURNTABLE - 2.2
YAW_Z = TURNTABLE - HM_SPAN / 2
# Centre both strap fasteners slightly farther from the drum wall.
# Keep the midpoint fixed so the same plate can be turned round.
HOLD = (-29.5, -14.5)
POST = [rot("z", a) for a in (-129, -80, -30, 30, 80, 129)]
BOARD_X = -82


def base_parts(design):
    # The floor is hollowed below the connectors after adding the servo ledges.
    deck = cyl(PEDESTAL, 14, 19)
    # Yaw servo drops in from above. Its ports exit down into the open bay.
    zfloor = YAW_Z - 15.75
    for s in (-1, 1):
        y1, y2 = sorted((12.68 * s, 21 * s))
        t1, t2 = sorted((9.86 * s, 16 * s))
        beam = box(-38.6, 13.6, y1, y2, 5, TURNTABLE - 4, 2)
        ledge = box(-35.6, 8, t1, t2, 5, zfloor, 1)
        # Leave a generous bend radius underneath the connector pair.
        # The relief also clears a retained 20 mm passive disk during insertion.
        beam = union(beam, subtract(ledge, cyl(10.65, 15, zfloor + 1)))
        for x in HOLD:
            beam = subtract(beam, bore(PILOT, TURNTABLE - 16, TURNTABLE - 3, Z, x, s * 16.6))
        deck = union(deck, beam)
    # End stops leave the cable channel open to the rear.
    deck = union(
        deck,
        box(10.55, 15.0, -15, 15, 5, TURNTABLE - 8, 1.3),
        *[box(-40, -35.55, y - 4, y + 4, 5, TURNTABLE - 8, 1.2) for y in (-11, 11)],
    )
    # The pedestal wall and six integral towers are one print. The forward
    # and rearward shafts are clear for a vertically inserted servo.
    drum = subtract(cyl(PEDESTAL, 5, LIP), cyl(37.25, 4.9, LIP + 1))
    # Break the two outside edges without creating unsupported horizontal lips.
    drum = subtract(
        drum,
        subtract(
            cyl(PEDESTAL + 1, LIP - 0.55, LIP + 0.1),
            cq.Solid.makeCone(PEDESTAL, PEDESTAL - 0.65, 0.65, (0, 0, LIP - 0.55), Z),
        ),
    )
    deck = union(deck, drum)
    # Stagger the six pads around the two servo rails. The rear sector
    # is occupied by the off-axis motor tail and the pair of cables.
    for p in POST:
        block = box(RIM + 0.65, 38.65, -4.75, 4.75, 5, LIP, 1.35)
        thrust = box(26.95, 37.9, -4.75, 4.75, 5, TURNTABLE, 1.4)
        tower = transform(union(block, thrust), p)
        tower = subtract(tower, box(-40, 15.75, -21.5, 21.5, 0, TURNTABLE + 1))
        deck = union(deck, tower)
    deck = subtract(
        deck, *[transform(bore(PILOT, TURNTABLE - 5.1, LIP + 1, Z, BOLT_R, 0), p) for p in POST]
    )
    # Relieve the inner wall only at the last corners of the servo tail.
    deck = subtract(deck, box(-35.54, -25, -12.675, 12.675, 20, 76, 0.85))
    vents = [
        transform(box(36.9, 41.0, u - 1.05, u + 1.05, z, z + 14, 0.98, "X"), rot("z", angle))
        for angle in (153, 207)
        for u in (-4, 0, 4)
        for z in (24, 44)
    ]
    deck = subtract(deck, *vents)
    from .edge import PCB_BOTTOM, PCB_THICK, controller_pose, edge_parts, sleeve

    design.add(
        "01_deck",
        "base",
        sleeve(deck),
        BLACK,
        up="+Z",
        group="base",
        note="Four M3 x 25 through raised seats, washers and saddle nuts. Inspect all six thrust shoes for equal height.",
    )
    keeper = subtract(cyl(PEDESTAL, LIP, KEEP_TOP), cyl(BORE_R, LIP - 1, KEEP_TOP + 1))
    keeper = cq.Workplane(obj=keeper).faces(">Z").edges().chamfer(0.65).val()
    for p in POST:
        keeper = subtract(
            keeper,
            transform(bore(M3, LIP - 1, KEEP_TOP + 1, Z, BOLT_R, 0), p),
            transform(bore(6.4, KEEP_SEAT, KEEP_TOP + 1, Z, BOLT_R, 0), p),
        )
    design.add(
        "02_ring",
        "base",
        keeper,
        BLACK,
        up="+Z",
        group="base",
        note="Counterbores up. Keep the underside flat over the rotor.",
    )
    # Flat-bottomed pockets sink the button heads below the rotating deck.
    clamp = box(-35.25, -8.75, 8.45, 21, TURNTABLE - 4, TURNTABLE - 0.4, 1.45)
    # Either handed strap can clear the two factory case screw heads.
    clamp = subtract(
        clamp,
        *[
            box(x - 2.12, x + 2.12, 6, 12.12, TURNTABLE - 5, TURNTABLE + 1, 0.6)
            for x in (-32.75, -11.25)
        ],
    )
    for x in HOLD:
        clamp = subtract(
            clamp,
            bore(M3, TURNTABLE - 5, TURNTABLE + 1, Z, x, 16.6),
            bore(6.4, STRAP_SEAT, TURNTABLE + 1, Z, x, 16.6),
        )
    clamp = clamp.intersect(cyl(37.1, TURNTABLE - 5, TURNTABLE + 1)).intersect(
        transform(cyl(37.1, TURNTABLE - 5, TURNTABLE + 1), T(sum(HOLD)))
    )
    for p in (np.eye(4), T(sum(HOLD)) @ rot("z", 180)):
        # Plate is symmetric around the fastener midpoint except for the end radii.
        design.add(
            "03_yaw_strap",
            "base",
            clamp,
            BLACK,
            pose=p,
            up="+Z",
            group="base",
            note="Two M3 x 10 low heads, fully seated below the top face. Keep the swept surface clear.",
        )
    from .plinth import shroud, turntable

    disc = turntable()
    edge_parts(design, BOARD_X, shroud())
    design.add(
        "04_turntable",
        "turret",
        disc,
        BLACK,
        up="+Z",
        group="base",
        note="Print shoulder and disc together. Ring goes over the bare tower before J2.",
    )
    pcb_top = PCB_BOTTOM + PCB_THICK
    design.add(
        "BusLinker_V3",
        "base",
        box(BOARD_X - 16.5, BOARD_X + 16.5, -21, 21, PCB_BOTTOM, pcb_top, 2.6),
        INK,
        pose=controller_pose(BOARD_X),
        grams=10,
    )
    for x, y, w, h in [
        (BOARD_X - 12, 11, 8, 11),
        (BOARD_X - 12, -11, 10, 9),
        (BOARD_X - 12, 0, 8, 7),
        (BOARD_X + 12, -12, 8, 9),
        (BOARD_X + 12, 0, 8, 8),
        (BOARD_X + 12, 11, 6, 7),
    ]:
        design.add(
            "connector",
            "base",
            box(x - w / 2, x + w / 2, y - h / 2, y + h / 2, pcb_top, PCB_BOTTOM + 15.0, 0.75),
            METAL if x < BOARD_X else WHITE,
            pose=controller_pose(BOARD_X),
            grams=0,
        )
