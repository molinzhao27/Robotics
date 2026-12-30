"""First-print checks, grippable practice piece and non-structural press-fit coupons."""

from deskarm.geometry import H_FRONT, HM_SPAN

from .common import BLACK, M2, M3, PILOT, WHITE, Z, bore, box, cyl, drill_horn, subtract, union
from .hand import H_REAR, REAR, rear


def extras(design):
    # This gauge works on a loose horn or over its centre screw.
    disc = drill_horn(cyl(11, 0, 3.5), Z, -1, 5)
    design.add(
        "00a_horn",
        "test",
        disc,
        BLACK,
        up="+Z",
        group="check",
        note="Test the actual four-hole pattern on both models and both sides.",
    )
    # Exact geometry of the lighter motor's port, land, and bolt pattern.
    back = rear().intersect(box(REAR - 1, -H_REAR, -14, 14, -36.6, 7)).clean()
    design.add(
        "00b_back",
        "test",
        back,
        BLACK,
        up="+X",
        group="check",
        note="Test rear hole spacing, socket access and the raised rear panel on J5/J6.",
    )
    # Upright 40.50 and 35.50 gauges. Use the outside flats of the installed horns,
    # and the rear mounting land to the H drive horn, respectively.
    p = box(-27, 27, -8, 8, 0, 4, 2)
    for sign in (-1, 1):
        p = union(p, box(*sorted((HM_SPAN / 2 * sign, 26.5 * sign)), 1, 7, 3, 12))
    p = union(p, box(-26.5, -18, -7, -1, 3, 12), box(-18 + H_FRONT + H_REAR, 26.5, -7, -1, 3, 12))
    p = subtract(
        p,
        *[bore(d, -1, 5, Z, x, 0) for d, x in zip((1.72, M2, PILOT, M3), (-12, -4, 4, 12))],
        cyl(1.3, 0, 5, Z, -13, 8),
        cyl(1.3, 0, 5, Z, 11, -8),
        cyl(1.3, 0, 5, Z, 15, -8),
    )
    design.add(
        "00c_gauge",
        "test",
        p,
        BLACK,
        up="+Z",
        group="check",
        note="1 notch HM, 2 notches H. Holes increase in size: 1.72 / 2.45 / 2.62 / 3.45.",
    )
    # Rounded passage represents the side exit in the 29_band.
    window = subtract(
        box(-10.25, 10.25, -12.5, 12.5, 0, 3, 3.25), box(-5.25, 5.25, -7.5, 7.5, -1, 4, 3.25)
    )
    design.add(
        "00d_wire",
        "test",
        window,
        BLACK,
        up="+Z",
        group="check",
        note="Feed the two actual lead ends through the wrist opening one at a time.",
    )
    from .common import ELASTOMER

    strap = supply_lace()
    for _ in range(4):
        design.add(
            "41_lace",
            "test",
            strap,
            ELASTOMER,
            up="+Z",
            group="routing",
            note="Print flat with 39 and 40. Optional loose servo lead keeper. Two per link, clear of pivots. Never carry load.",
        )
    p = box(-12, 12, -12, 12, 0, 24, 1.2)
    design.add(
        "20_block",
        "test",
        p,
        WHITE,
        up="+Z",
        group="practice",
        note="Optional practice piece. Weigh the print before matching simulation.",
    )


def supply_lace():
    """A flat TPU strap with four soft stops. This is for wire dressing only.

    The rigid 6.8 x 2.7 channel slots accept the widest stop. The small
    window at the broad end needs the stop to flex as it passes through.
    The 1.0 mm strap and head lie on the bed together, without supports.
    """
    import cadquery as cq

    from .common import poly

    buckle = box(-4, 4.5, -4.4, 4.4, 0, 1, 2)
    opening = box(-1.1, 1.1, -2.15, 2.15, -1, 2, 0.5)
    # Put a short straight neck behind each latch for the buckle to rest on.
    side = [(3.8, 2.7), (6, 1.8)]
    for station in (20, 25.5, 31, 36.5):
        side.extend(
            [(station - 0.4, 1.8), (station, 2.75), (station + 0.65, 2.75), (station + 3.7, 1.8)]
        )
    side += [(46, 1.8), (50, 1.1), (50.7, 0.5)]
    strap = poly(side + [(x, -y) for x, y in reversed(side)], 0, 1)
    strap = cq.Workplane(obj=strap).edges("|Z").fillet(0.32).val()
    return subtract(union(buckle, strap), opening)
