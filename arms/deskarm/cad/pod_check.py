"""Check the two printed halves retain a nominal BusLinker without PCB screws."""

from itertools import product

import numpy as np
from manifold3d import Manifold

from .edge import controller_pose
from .verify import Check


def inspect():
    model = Check()
    local = np.linalg.inv(controller_pose(0))[:3]

    def pieces(name):
        return [
            m.transform(local) for k, m in zip(model.names, model.shapes) if k == "base/" + name
        ]

    (tray,) = pieces("31_bus_tray")
    (lid,) = pieces("30_bus_lid")
    (board,) = pieces("BusLinker_V3")
    headers = pieces("connector")
    assert len(headers) == 6
    lo = np.array(board.bounding_box()[:3])
    hi = np.array(board.bounding_box()[3:])
    np.testing.assert_allclose(hi - lo, [33, 42, 1.6], atol=1e-4)
    np.testing.assert_allclose(max(g.bounding_box()[-1] for g in headers) - lo[-1], 15, atol=1e-4)

    # Conservative underside volume near the USB solder points. Physical
    # corner, tail and cable clearances still need checking on the user's board.
    tails = Manifold.cube([30.0, 33.6, 3.3]).translate([-15, -16.8, lo[2] - 3.3])

    def clear(a, b):
        overlap = (a ^ b).volume()
        assert overlap < 0.001, overlap

    # Place the unpowered board before closing the lid. Probe both extremes
    # of the 0.4 mm lateral and 0.5 mm axial allowances on rigid parts.
    for h in np.linspace(8, 0, 17):
        for piece in (board, *headers, tails):
            clear(piece.translate([0, 0, h]), tray)
    for p in product((-0.39, 0, 0.39), (-0.39, 0, 0.39), (0, 0.49)):
        for piece in (board, *headers, tails):
            shifted = piece.translate(p)
            clear(shifted, tray)
            clear(shifted, lid)
    # Confirm hard stops act on bare board rather than a component.
    for axis, delta in enumerate((0.50, 0.50, 0.60)):
        for sign in (-1, 1):
            p = sign * delta * np.eye(3)[axis]
            stop = lid if axis == 2 and sign == 1 else tray
            assert (board.translate(p) ^ stop).volume() > 0.05, (axis, sign)
            for h in headers:
                clear(h.translate(p), stop)
    # Conservative pass-through region on the open ends. This tests the
    # housing, not the plug or overmould on any particular cable.
    for x, bottom in ((-32, 9), (16.5, 12)):
        probe = Manifold.cube([15.5, 34, 22 - bottom]).translate([x, -17, bottom])
        clear(probe, tray)
        clear(probe, lid)
    return "18 board positions, six stops, underside space and 34 × 13 / 34 × 10 mm cable paths checked."


if __name__ == "__main__":
    print(inspect())
