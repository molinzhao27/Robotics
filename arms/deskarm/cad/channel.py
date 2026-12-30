"""Each white side is a load-carrying channel printed face down.

The outer face is a single planar first layer. The webs, returns and mounting
lands are built up away from the bed. Ends fit the same metal discs and keys.
"""

import cadquery as cq

from deskarm.geometry import CHEEK, FOLD_GAP, FORE, FORE_FACE, PLATE, UPPER, UPPER_FACE

from .common import M3, Y, bore, box, poly, subtract, union

WEB = 1.6
WALL = 1.58
LIP = 13.0
HALF = 13.25
# The M3 x 10 head always bears here. At the wider upper face the
# counterbore is deeper, with the original 5.4 mm engagement in 09.
SOCKET_SEAT = 23.40


def stations(length):
    """First and last full-height ribs, measured along the link."""
    if length == UPPER:
        return 52.0, length - 82.0
    if length == FORE:
        return 88.0, length - 78.0
    raise ValueError(length)


def cable_slots(length):
    a, b = stations(length)
    y = 17.85 + (UPPER_FACE - FORE_FACE if length == UPPER else 0.0)
    return ((a + 12, y), (b - 12, y))


def profile(length, inset, floor, outside):
    """Tangential arcs at the waist and rounded ends, in the plane of the bed."""
    a, b = 0.0, length - 41.5
    c = 0.45 * b
    small, root, end = HALF - inset, 16.30 - inset, 15.95 - inset

    # Circular segment with a horizontal tangent at the midspan station.
    def mid(x, h):
        d = x - c
        u = h - small
        r = (d * d + u * u) / (2 * u)
        return (c + x) / 2, small + r - (r * r - d * d * 0.25) ** 0.5

    lx, lz = mid(a, root)
    rx, rz = mid(b, end)
    r = 6.2 - inset
    work = (
        cq.Workplane("XZ", origin=(0, outside, 0))
        .moveTo(a, root)
        .threePointArc((lx, lz), (c, small))
        .threePointArc((rx, rz), (b, end))
        .radiusArc((b + r, end - r), r)
        .lineTo(b + r, -end + r)
        .radiusArc((b, -end), r)
        .threePointArc((rx, -rz), (c, -small))
        .threePointArc((lx, -lz), (a, -root))
        .threePointArc((-root, 0), (a, root))
        .close()
        .extrude(outside - floor)
    )
    return work.val()


def channel(length, lugs):
    """Left side. Mirror it across the arm so both long ribs face away from the fold."""
    from .links import key

    a, b = stations(length)
    upper = length == UPPER
    outside = UPPER_FACE if upper else FORE_FACE
    floor = outside - PLATE
    lip = LIP + outside - FORE_FACE
    neck = floor if upper else CHEEK + FOLD_GAP
    x = length + lugs[0][0]
    outer = profile(length, 0, lip, outside)
    outer = cq.Workplane(obj=outer).faces(">Y").edges().chamfer(0.50).val()
    inner = profile(length, WALL, lip - 2, outside - WEB)
    inner = cq.Workplane(obj=inner).faces(">Y").edges().fillet(1.35).val()

    # Keep a solid neck over the elbow socket. The 1.6 mm web begins after
    # that crossing, and the uninterrupted outside return stiffens the neck.
    start = 19.0 if upper else 71.0
    finish = length - (67.0 if upper else 64.0)
    remove = poly(
        [
            (start, lip - 3),
            (start, neck),
            (start + 11, outside - WEB),
            (b + 2, outside - WEB),
            (finish, floor),
            (finish, lip - 3),
        ],
        -22,
        22,
    )
    if not upper:
        remove = union(
            remove,
            poly(
                [
                    (19, lip - 3),
                    (19, CHEEK),
                    (29, neck),
                    (start + 0.15, neck),
                    (start + 0.15, lip - 3),
                ],
                -22,
                22,
            ),
        )
    root = [(-25, 4), (-25, floor)]
    if not upper:
        root += [(21, floor), (27, neck)]
    full = root + [(38, neck), (52, lip)]
    relieved = full if upper else root + [(a - 14, neck), (a, lip)]
    rear = [(b, lip), (b + 9, floor)]
    if upper:
        rear += [(length - 70, floor), (length - 66, CHEEK)]
    rear += [(length, CHEEK), (length, 4)]
    beam = subtract(
        outer, poly(full + rear, 0, 30), poly(relieved + rear, -30, 0), inner.intersect(remove)
    )
    beam = union(beam, key(length))
    if upper:
        # Clip only the corner swept by 07. Keep the bearing land around
        # the socket key coplanar with 09. A loose key bottom is intentional.
        swept = poly(
            [(length - 84, -30), (length - 84, -24.5), (length - 25, 5), (length - 25, -30)],
            8,
            FORE_FACE + FOLD_GAP,
            Y,
        )
        beam = subtract(beam, swept)
    for p, y in cable_slots(length):
        beam = subtract(beam, box(p - 3.4, p + 3.4, y - 1.35, y + 1.35, 8, 21, 1.25))
    return subtract(
        beam, bore(M3, 15, outside + 1, Y, x, 0), bore(6.45, SOCKET_SEAT, outside + 1, Y, x, 0)
    )
