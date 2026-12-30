"""Wrist cheek outline for the short yoke behind the roll joint."""

import cadquery as cq


def wrist_face(near, far, inset=0):
    """A shortened fork captures the crosspiece behind a reversed J5."""
    r = 15.75 - inset
    p = (
        cq.Workplane("XZ", origin=(0, far, 0))
        .moveTo(0, r)
        .lineTo(22.7, r - 0.55)
        .threePointArc((26.8, r - 2.1), (28.9 - inset, 8.75))
        .lineTo(28.9 - inset, -8.75)
        .threePointArc((26.8, -r + 2.1), (22.7, -r + 0.55))
        .lineTo(0, -r)
        .threePointArc((-r, 0), (0, r))
        .close()
        .extrude(far - near)
    )
    return p.val()
