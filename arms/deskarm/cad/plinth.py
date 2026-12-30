"""A low controller cover and a captured yaw rotor, independent of one another."""

import cadquery as cq

from .base import BOARD_X, RIM, TURNTABLE
from .common import X, Z, box, cyl, drill_horn, poly, subtract, union

TOP = TURNTABLE + 7


def shroud():
    """Print flat on the roof. The two tabs locate in the flat rear deck."""
    x = BOARD_X
    p = box(x - 24, x + 24, -27, 27, 6, 27.6, 5)
    p = cq.Workplane(obj=p).faces(">Z").edges().chamfer(1.4).val()
    p = subtract(p, box(x - 21.6, x + 21.6, -24.6, 24.6, 4, 25.4, 2.6))
    # Leave both ends open below the roof for plugging and wire dressing.
    p = subtract(
        p,
        box(x - 26, x - 20, -21, 21, 2, 23.6, 3, "X"),
        box(x + 19, x + 26, -18, 18, 2, 23.6, 3, "X"),
    )
    for s in (-1, 1):
        tab = box(x - 5, x + 5, *sorted((23.25 * s, 25.75 * s)), 2.65, 10, 0.6)
        ramp = poly(
            [(s * 23.25, 9.9), (s * 25.75, 9.9), (s * 25.75, 12.6), (s * 23.25, 10.1)],
            x - 4.4,
            x + 4.4,
            X,
        )
        p = union(p, tab, ramp)
    return p


def turntable():
    """The shoulder foot is the round hub. The lower rim runs under the keeper."""
    d = cyl(RIM, TURNTABLE, TOP)
    d = cq.Workplane(obj=d).faces(">Z").edges().chamfer(0.42).val()
    d = drill_horn(d, Z, TURNTABLE - 1, TOP + 1, recess=(TURNTABLE + 3.5, TOP + 1))
    from deskarm.geometry import SHOULDER

    from .common import T, rot, transform
    from .links import sleeve

    return union(d, transform(sleeve(True), T(z=SHOULDER) @ rot("y", -90)))
