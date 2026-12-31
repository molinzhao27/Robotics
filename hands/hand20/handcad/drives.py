"""Mosrac J1506 external geometry in the HAND20 drive frame (mm, output +X).

One purchased module per joint. Its output and rear pads are included in that
purchase, represented separately for kinematics and material. See drives.md
for drawing provenance, inferred detail and the limits of the thread models.
"""
from __future__ import annotations

from math import acos, cos, pi, radians, sin, sqrt

import cadquery as cq

from .core import Part, place
from .skeleton import CONFIG, drive_frame, joints

_INTERFACE = CONFIG["interface"]
_RADIUS = _INTERFACE["motor_diameter"] / 2
_FRONT = _INTERFACE["motor_length"] / 2
_REAR = -_FRONT
_SHOULDER = _FRONT - 0.10
_EAR_BACK, _EAR_FRONT = _INTERFACE["stator_ear_x"]
_FACE_RADIUS = 6.70
_FACE_BACK = _FRONT - 2.40
_THREAD = 1.60
_MAX_DEPTH = 2.20
_PAD_THICKNESS = 0.10
PAD_CENTRES = tuple((y, z) for z in (5.3, -5.3) for y in (3., 1., -1., -3.))


def _pattern(key):
    r = _INTERFACE[f"{key}_pcd"] / 2
    return tuple((r * cos(radians(a)), r * sin(radians(a)))
                 for a in _INTERFACE[f"{key}_angles"])


EAR_HOLES = _pattern("stator")
OUTPUT_HOLES = _pattern("output")


def _discs(centres, diameter, start, end):
    return (cq.Workplane("YZ", origin=(start, 0, 0)).pushPoints(centres)
            .circle(diameter / 2).extrude(end - start, combine=False))


def _ear_band():
    """Four tangent lug profiles. The cap centres are inboard of the taps."""
    r, cap, blend = _RADIUS, 1.3726, 1.50
    # The cap touches each side of the 16 mm square. The blend centre
    # is the intersection of the offset barrel and offset cap circles.
    c = r - cap
    d, h = sqrt(2) * c, r + blend
    a = pi / 4 - acos((d*d + h*h - (blend+cap)**2) / (2*d*h))
    t = (r * cos(a), r * sin(a))
    u = tuple((cap * v + blend * c) / (blend + cap)
              for v in (h * cos(a), h * sin(a)))
    peak = c + cap / sqrt(2)
    band = cq.Workplane("YZ", origin=(_EAR_BACK, 0, 0)).moveTo(*t)
    for i, j in ((1, 0), (0, 1), (-1, 0), (0, -1)):
        def rotate(y, z):
            return (i * y - j * z, j * y + i * z)

        band = (band.radiusArc(rotate(*u), blend)
                .threePointArc(rotate(peak, peak), rotate(*u[::-1]))
                .radiusArc(rotate(*t[::-1]), blend)
                .radiusArc(rotate(-t[1], t[0]), -r))
    return band.close().extrude(_EAR_FRONT - _EAR_BACK)


def _stator(pads):
    r, s = _RADIUS, _SHOULDER
    rear_seam, front_seam = s - 14.8, s - 5.
    rear = (cq.Workplane("XY").moveTo(_REAR, 0).lineTo(_REAR, r - .5)
            .radiusArc((_REAR + .5, r), .5)
            .polyline([(rear_seam - .2, r), (rear_seam, r - .2),
                       (rear_seam + .2, r), (_EAR_BACK, r), (_EAR_BACK, 0)],
                      includeCurrent=True)
            .close().revolve(360, (0, 0), (1, 0)))
    # A shallow running gap separates the moving face from the fixed bezel.
    lip = _FACE_RADIUS + .25
    nose = (cq.Workplane("XY")
            .polyline([(_EAR_FRONT, 0), (_EAR_FRONT, r), (front_seam - .15, r),
                       (front_seam, r - .15), (front_seam + .15, r),
                       (s - .1, r), (s, r - .1), (s, lip + .05),
                       (s - .05, lip), (_FACE_BACK - .05, lip), (_FACE_BACK - .05, 0)])
            .close().revolve(360, (0, 0), (1, 0)))
    bores = _discs(EAR_HOLES, _THREAD, _EAR_BACK - .1, _EAR_FRONT + .1)
    # Preserve the axial face boundaries. Unifying the tangent barrel patches
    # corrupts a periodic trim on STEP readback in OCCT (CadQuery 2.8).
    return (rear.union(_ear_band(), clean=False).union(nose, clean=False)
            .cut(bores, clean=False).cut(pads, clean=False).val())


def _rotor():
    r, x = _FACE_RADIUS, _FRONT
    # Closed centre with a recessed circular detail. No through shaft.
    face = (cq.Workplane("XY")
            .polyline([(_FACE_BACK, 0), (_FACE_BACK, r - .1), (_FACE_BACK + .1, r),
                       (x - .1, r), (x, r - .1), (x, 1.95), (x - .05, 1.9),
                       (x - .7, 1.9), (x - .7, 1.5), (x - .6, 1.4),
                       (x - .6, 1.1), (x - .7, 1), (x - .6, .94), (x - .6, 0)])
            .close().revolve(360, (0, 0), (1, 0)))
    # Flush U-shaped insert at the sixth station. Only its seam is visible.
    seam = (cq.Workplane("YZ", origin=(x - .05, 0, 0))
            .moveTo(-1., 7.).lineTo(-1., 5.35).threePointArc((0, 4.35), (1., 5.35))
            .lineTo(1., 7.).lineTo(.92, 7.).lineTo(.92, 5.35)
            .threePointArc((0, 4.43), (-.92, 5.35)).lineTo(-.92, 7.).close().extrude(.1))
    taps = _discs(OUTPUT_HOLES, _THREAD, x - _MAX_DEPTH, x + .1)
    return face.cut(taps).cut(seam).val()


def build() -> list[Part]:
    """Generate one set of analytic shapes, then place all twenty instances."""
    pads = _discs(PAD_CENTRES, 1., _REAR, _REAR + _PAD_THICKNESS)
    contacts = cq.Compound.makeCompound(pads.vals())
    stator, rotor = _stator(pads), _rotor()
    parts = []
    for joint in joints():
        frame = drive_frame(joint.name)
        unit = f"drive_{joint.name}_stator"
        for role, link, shape, material, color, mass in (
            ("stator", joint.parent, stator, "SUS304 / motor assembly", "#C9CBCA", 23.59),
            ("rotor", joint.child, rotor, "SUS304 output", "#D4D6D5", 2.40),
            ("contacts", joint.parent, contacts, "plated copper (assumed)", "#D5A755", .01),
        ):
            meta = {"joint": joint.name, "role": role, "mass_g": mass,
                    "mass_basis": "estimated share of 26 g J1506"}
            if role == "stator":
                meta.update(sku="Mosrac J1506", source=_INTERFACE["source"])
            else:
                meta["included_in"] = unit
            parts.append(Part(f"drive_{joint.name}_{role}", link, place(shape, frame),
                              material, "buy" if role == "stator" else "reference",
                              color, "drive", meta))
    return parts
