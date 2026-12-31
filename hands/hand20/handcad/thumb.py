"""Right thumb, from the opposition output to the hard fingertip.

All bridge geometry is constructed in the *proximal drive* frame. This is
different from the thumb_opposition link frame, which has +Z pointing dorsally.
"""
from __future__ import annotations

from dataclasses import dataclass, replace
from math import cos, isfinite, radians, sin

import cadquery as cq
import numpy as np
from OCP.Adaptor3d import Adaptor3d_CurveOnSurface
from OCP.BRep import BRep_Builder, BRep_Tool
from OCP.BRepAdaptor import BRepAdaptor_Curve, BRepAdaptor_Surface
from OCP.BRepLib import BRepLib
from OCP.GeomLib import GeomLib_CheckCurveOnSurface

from . import mounts
from .core import Part, place
from .skeleton import CONFIG, drive_frame, lengths

_GRAPHITE = '#23282B'
_ARM_X = sum(CONFIG['interface']['arm_x']) / 2


def _rail(to_seat: np.ndarray, side: int, seat: cq.Shape) -> cq.Shape:
    """One transverse sweep, rooted on the actual flat of the far plate."""
    bounds = seat.BoundingBox()
    x, end, z, _ = to_seat @ ((bounds.xmin + bounds.xmax) / 2,
                               bounds.ymin + .49, side * 3.6, 1)
    inward = x < _ARM_X
    root = 7.60 if inward else _ARM_X
    sign = -1 if inward else 1
    start = side * (3.12 if inward else 3.00)
    d = x - root
    middle = start if inward or side == 1 else -4.55
    # The short rib arrives on the near edge of the clocked MCP plate.
    # The other three ribs cross the centreline with flattened shoulders.
    if abs(d) < 6.0:
        stations = (
            (root, 10.55, start, 0, 1.03, 1.40),
            (root - .15, 12.27, start, 25, 1.08, 1.48),
            (root + .50*d, 13.74, start*.72 + z*.28, 65, 1.13, 1.46),
            (x + .37, end - .89, start*.22 + z*.78, 42, 1.12, 1.25),
            (x, end, z, 0, 1.10, 1.10),
        )
    else:
        # X, Y, Z, turn, lateral radius, depth radius. Blend the opposition
        # rails into the plate before the notch to carry out-of-plane loads.
        shoulder = (
            (root, 10.55, start, 0, 1.03, 1.40),
            (root - .19, 12.27, start, 20, 1.08, 1.48),
        ) if inward else (
            (root, 8.25, start, 0, .70, 1.36),
            (root - .07, 9.70, start, 0, 1.12, 1.50),
            (root - .09, 10.72, start, 0, 1.19, 1.68),
            (root + .13, 12.10, start, 20, 1.23, 1.65),
        )
        stations = (
            *shoulder,
            (root + sign*1.84, 13.62, start, 74, 1.16, 1.45),
            (root + .49*d, 13.86, middle*.95 + z*.05, 87, 1.23, 1.45),
            (x - sign*1.90, end - 1.73, z*.47 + start*.53, 72, 1.18, 1.39),
            (x - sign*.33, end - .83, z*.86 + start*.14, 40, 1.17, 1.27),
            (x, end, z, 0, 1.12, 1.12),
        )
    sections = []
    for u, v, w, angle, r, h in stations:
        a = radians(sign * angle)
        sections.append(cq.Wire.makeEllipse(h, r, (u, v, w),
                                           (sin(a), cos(a), 0), (0, 0, 1)))
    return cq.Solid.makeLoft(sections)


def _saddle() -> cq.Shape:
    # Rear-open 5.30 x 2.45 channel centered a little toward +Z to meet
    # the twist of the 4 x 0.8 incoming loom. Through in local Y.
    outline = [
        (-.90, -2.25), (-10.70, -3.70), (-11.80, -3.70),
        (-11.80, -2.65), (-9.35, -2.65), (-9.35, 2.65),
        (-11.80, 2.65), (-11.80, 3.70), (-10.70, 3.70), (-.90, 2.25),
    ]
    return (cq.Workplane('XZ', origin=(0, -8.5, .25)).polyline(outline)
            .close().extrude(1.5).edges('|Y').fillet(.40)
            .edges('not |Y').fillet(.25).val())


def _opposition_plate() -> cq.Shape:
    """Rounded U opening at the root of the split webs."""
    end = 10.72
    blank = mounts.arm(end=end, width=9.4)
    notch = cq.Solid.makeCylinder(1.40, 3., (_ARM_X - 1.5, end, 0), (1, 0, 0))
    return cq.Workplane(obj=blank.cut(notch)).edges('|X and >Y').fillet(.60).val()


def _knuckle(joint: str, target: str) -> list[Part]:
    """A single metal link. Front and rear machining datums are non-parallel."""
    frame = drive_frame(joint)
    to_seat = np.linalg.inv(frame) @ drive_frame(target)
    if joint == 'thumb_opposition':
        blank = _opposition_plate()
        carrier = mounts.seat().fuse(_saddle()).clean()
    else:
        # Same inward return as the MCP and IP. Round only the two free edges.
        blank = (cq.Workplane(obj=mounts._return_arm(11.12))
                 .edges('|X and >Y').fillet(.32).val())
        carrier = mounts.seat()
    seat = place(carrier, to_seat)
    rails = [_rail(to_seat, side, mounts.seat()) for side in (-1, 1)]
    body = blank.fuse(seat, *rails).clean()
    return [
        Part(f'{joint}_yoke', joint, place(body, frame), '7075-T6 aluminium',
             'machine', _GRAPHITE, 'thumb', {
                 'joint': joint, 'seat': target,
                 'finish': 'Graphite anodise. Mask both bolting planes and bores.',
                 'fasteners': 'Five shared rotor screws and four rear ear screws',
                 'uncertainty': 'Confirm ear seating, wire exit and permissible moment on sample',
             }),
        *mounts.ear_screws(target, 'thumb'),
    ]


# Captive soft grip, attached from the palmar side of the printed end core.
_STUDS = ((-3.15, 18.40), (3.15, 18.40))


@dataclass(frozen=True)
class _Pad:
    """Cast contour dimensions relative to the IP joint and hard distal end."""

    end: float
    flank: float = 9.30
    depth: float = 1.10
    nose: float = 1.10
    sole_z: float = -5.40
    post_hole: float = 2.52
    head_pocket: float = 3.40
    shoulder_z: float = 3.40


def _grip(core: cq.Shape, toe: cq.Shape, pad: _Pad) -> cq.Shape:
    """Supple snap-on sole. The cheek bears on the real convex core flank."""
    # Plan follows the tip pad, with the extra width on the output (+X)
    # side only. The short return starts beyond the plate and its two screws.
    front = pad.end - .58
    bottom = pad.sole_z - pad.depth
    # Equal, reverse circular arcs meet tangentially halfway across the
    # transition. Their fillet trims stay analytic at the screw-side edge.
    radius = (4.6**2 + 2.45**2) / (4 * 2.45)
    shoe = (cq.Workplane('XY', origin=(0, 0, bottom))
            .moveTo(-5.40, 18.70).radiusArc((-2.35, 15.65), -3.05)
            .lineTo(3.10, 15.65)
            .radiusArc((5.40, 16.875), -radius).radiusArc((7.70, 18.10), radius)
            .lineTo(pad.flank - .8, 18.10).radiusArc((pad.flank, 18.90), -.80)
            .bezier([(pad.flank, front - 3.5), (5.6, front), (.25, front)], includeCurrent=True)
            .bezier([(-3.9, front), (-5.40, front - 2.15), (-5.40, 18.7)], includeCurrent=True)
            .close().extrude(3.30 - bottom)
            .edges('<Z').fillet(.48).edges('>Z').fillet(.65).val())
    # Open the dorsal side and the screw end. Below the plate, the grip
    # rests on the z=-5.4 print land. Only the +X cheek rises above it.
    cutouts = [
        cq.Solid.makeBox(20., 30., 11., (-18., 0, pad.sole_z)),
        cq.Solid.makeBox(35., 18.10, 11., (-18., 0, pad.sole_z)),
        cq.Solid.makeBox(35., 7., 11., (-18., front - .5, pad.sole_z)),
    ]
    shoe = shoe.cut(*cutouts).clean().fuse(toe).cut(core).clean()
    # Tapered integral buttons, 0.10 axial free play under the barbs.
    shoulder = pad.shoulder_z + .10
    stud = (cq.Workplane('XZ').polyline([
        (0, pad.sole_z - .4), (1.12, pad.sole_z - .4), (1.12, shoulder),
        (1.54, shoulder), (1.54, shoulder + .36), (.98, 4.8), (0, 4.8),
    ]).close().revolve(360, (0, 0), (0, 1)).val())
    return shoe.fuse(*(stud.translate((x, y, 0)) for x, y in _STUDS)).clean()


def _terminal() -> list[Part]:
    """Reuse the common transverse screws, arm and dorsal cover post."""
    parts = mounts.terminal('thumb_ip', 'thumb')
    tip = next(p for p in parts if p.name == 'thumb_ip_tip')
    frame = drive_frame(tip.link)
    core = place(tip.shape, np.linalg.inv(frame))
    # Put the actual oblique index contact on elastomer. Transfer a corner
    # of the shared nose to the cast part without enlarging the outer shape.
    pad = _Pad(lengths('thumb')[2] - CONFIG['interface']['tip_allowance'])
    y0 = pad.end - 4.4
    split = (cq.Workplane('XY', origin=(0, 0, -8))
             .polyline([(9., y0 - 5), (15., y0 - 5),
                        (15., y0 + 8), (-1.4, y0 + 8)])
             .close().extrude(16).val())
    # The other four approach directions land near the centre of the nose.
    # The 0.70 rise in Y per mm of Z keeps the printed dorsal lip buildable
    # with its palmar face on the bed. The original end datum remains.
    back = pad.end - pad.nose
    cap = (cq.Workplane('YZ', origin=(-10, 0, 0))
           .polyline([(back, -8.), (pad.end + 5., -8.), (pad.end + 5., 7.),
                      (back + 3.5, 7.), (back, 2.)])
           .close().extrude(20).val())
    split = split.fuse(cap)
    toe, core = core.intersect(split), core.cut(split)
    holes = [cq.Solid.makeCylinder(r, 14., (x, y, z)) for x, y in _STUDS
             for r, z in ((pad.post_hole / 2, -6.), (pad.head_pocket / 2, pad.shoulder_z))]
    hard = replace(tip, shape=place(core.cut(*holes).clean(), frame),
                   meta={**tip.meta, 'grip_holes_xy_mm': _STUDS,
                         'through_mm': pad.post_hole,
                         'counterbore_mm': [pad.head_pocket, 5.0 - pad.shoulder_z]})
    grip = Part('thumb_ip_grip', tip.link, place(_grip(core, toe, pad), frame),
                'Polyurethane elastomer, nominal Shore A 55', 'cast', '#F1F0EC', 'thumb',
                {'joint': tip.link, 'role': 'Removable palmar and +X flank grip',
                 'nose_layer_mm': pad.nose, 'flank_x_mm': pad.flank, 'palmar_layer_mm': pad.depth,
                 'install': 'Press both buttons up from the palm side before fitting the cover',
                 'uncertainty': 'Trial hardness. Verify retention, friction and permanent set.'})
    return [*(hard if p is tip else p for p in parts), grip]


def _finish_yoke(part: Part) -> Part:
    """Keep 3D/face trim tolerances consistent on the swept and slotted webs.

    OCCT sometimes records its default 1e-7 mm after intersecting splines.
    Measure the maximum deviation on each support in the same world frame.
    Update only the edge records on a private copy. Never move a surface.
    """
    body = part.shape.copy()
    builder = BRep_Builder()
    for face in body.Faces():
        surface = BRepAdaptor_Surface(face.wrapped, False)
        for edge in face.Edges():
            if edge.geomType() != 'BSPLINE':
                continue
            curve = BRepAdaptor_Curve(edge.wrapped, face.wrapped).CurveOnSurface().GetCurve()
            check = GeomLib_CheckCurveOnSurface(BRepAdaptor_Curve(edge.wrapped))
            check.SetParallel(False)
            check.Perform(Adaptor3d_CurveOnSurface(curve, surface))
            if not check.IsDone():
                raise ValueError(f'Cannot measure a trim on {part.name}')
            deviation = check.MaxDistance()
            if not isfinite(deviation) or deviation > 1e-5:
                raise ValueError(f'Excess trim deviation on {part.name}: {deviation} mm')
            if deviation > BRep_Tool.Tolerance_s(edge.wrapped):
                builder.UpdateEdge(edge.wrapped, 1.01 * deviation)
    BRepLib.UpdateTolerances_s(body.wrapped)
    return replace(part, shape=body)


def build() -> list[Part]:
    """Four moving links and three stator seats. Base seat belongs to the palm."""
    parts = [
        *_knuckle('thumb_opposition', 'thumb_cmc'),
        *_knuckle('thumb_cmc', 'thumb_mcp'),
        *mounts.bridge('thumb_mcp', 'thumb_ip', 'thumb'),
        *_terminal(),
    ]
    return [_finish_yoke(p) if p.name.endswith('_yoke') else p for p in parts]
