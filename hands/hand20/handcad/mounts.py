"""Shared HAND20 drive seats, output arms and end retainers (local mm).

The shape helpers use +X toward the rotating face and +Y down the unloaded
link. Part builders return neutral world geometry. Neither owns a motor, its
adapter or its rotor screws. See docs/mechanics/fingers.md for assembly order.
"""
from __future__ import annotations

from functools import lru_cache
from math import cos, radians, sin, sqrt

import cadquery as cq
import numpy as np

from .core import Part, place
from .skeleton import CONFIG, drive_frame, joints, lengths

_INTERFACE = CONFIG["interface"]
_ARM_X, _FRONT = _INTERFACE["arm_x"]
_SEAT_X = _INTERFACE["stator_ear_x"][0]
_BACK = _SEAT_X - 2.50
_CLEARANCE = _INTERFACE["clearance_diameter"] / 2
_ROOT = _INTERFACE["boss_diameter"] / 2
_BORE = _INTERFACE["bore_diameter"] / 2
_GRAPHITE = "#23282B"
_BLACK = "#181B1D"
_METAL = "7075-T6 aluminium"


def _pattern(key: str) -> tuple[tuple[float, float], ...]:
    radius = _INTERFACE[f"{key}_pcd"] / 2
    return tuple((radius * cos(radians(a)), radius * sin(radians(a)))
                 for a in _INTERFACE[f"{key}_angles"])


EAR_YZ = _pattern("stator")
ROTOR_YZ = _pattern("output")


def _axial(x0, x1, r, y=0., z=0.):
    return cq.Solid.makeCylinder(r, x1 - x0, (x0, y, z), (1, 0, 0))


@lru_cache(maxsize=1)
def seat_tools() -> cq.Shape:
    """Rear barrel, screw and driver relief for extended stator carriers."""
    # The driver lanes overlap the barrel tool. Fuse them before using as
    # a cutter so there are no crossing shells in the input to the boolean.
    tools = [_axial(-18, _SEAT_X + .05, _BORE)]
    for y, z in EAR_YZ:
        tools.extend((_axial(-18, _BACK, 1.55, y, z),
                      _axial(_BACK - .1, _SEAT_X + .05, _CLEARANCE, y, z)))
    return tools[0].fuse(*tools[1:]).clean()


@lru_cache(maxsize=1)
def seat() -> cq.Shape:
    """Bare 2.5 mm plate. The flat at Y=-9.4 takes the proximal neck."""
    plate = (cq.Workplane("YZ", origin=(_BACK, 0, 0)).rect(18.8, 18.8)
             .extrude(_SEAT_X - _BACK).edges("|X").fillet(3.0).val())
    relief = _axial(_BACK - .1, _SEAT_X + .1, 11.2)
    return plate.intersect(relief).cut(seat_tools()).clean().Solids()[0]


@lru_cache(maxsize=1)
def _ear_screw() -> cq.Shape:
    """NBK SNZCXS-M1.6-4 envelope. The T4 recess is illustrative."""
    top, end = _BACK - .50, _BACK + 4.
    screw = (cq.Workplane("XY").polyline([
        (end, 0), (end, .65), (end - .15, .8), (_BACK, .8),
        (_BACK, 1.20), (top + .05, 1.20), (top, 1.15), (top, 0),
    ]).close().revolve(360, (0, 0), (1, 0)).val())

    def polar(deg, radius):
        return (radius * cos(radians(deg)), radius * sin(radians(deg)))

    key = cq.Workplane("YZ", origin=(top - .05, 0, 0)).moveTo(*polar(-12, .55))
    for a in range(0, 360, 60):
        key = (key.threePointArc(polar(a, .66), polar(a + 12, .55))
               .threePointArc(polar(a + 30, .465), polar(a + 48, .55)))
    return screw.cut(key.close().extrude(.35).val()).Solids()[0]


def ear_screws(joint: str, group: str) -> list[Part]:
    """Clamp the rear seat to the four tapped lugs on the *parent* link."""
    frame = drive_frame(joint)
    parent = next(j.parent for j in joints() if j.name == joint)
    return [Part(
        f"{joint}_ear_screw_{i}", parent, place(_ear_screw().translate((0, y, z)), frame),
        "SUSXM7 stainless steel", "buy", _BLACK, group,
        {"joint": joint, "thread": "M1.6x0.35", "length_mm": 4., "mass_g": .06,
         "manufacturer": "NBK", "sku": "SNZCXS-M1.6-4", "drive": "Hexalobular 4",
         "head_diameter_mm": 2.4, "head_height_mm": .5, "engagement_mm": 1.5,
         "finish": "Stock stainless, proposed black head top only after purchase",
         "uncertainty": "Major envelope. Verify register, bearing land and ear tap on sample"},
    ) for i, (y, z) in enumerate(EAR_YZ, 1)]


@lru_cache(maxsize=1)
def arm_holes() -> cq.Shape:
    """Only the five rotor clearances. Leave the +Z station solid."""
    return cq.Compound.makeCompound([
        _axial(_ARM_X - .05, _FRONT + .05, _CLEARANCE, y, z) for y, z in ROTOR_YZ
    ])


@lru_cache(maxsize=16)
def arm(end=0., width=8.) -> cq.Shape:
    """Flat metal output blank with a tangent blend into the side rail."""
    r, w = _ROOT, width / 2
    plane = cq.Workplane("YZ", origin=(_ARM_X, 0, 0))
    if not end:
        outline = plane.circle(r)
    else:
        if end < r or not 0 < w < r:
            raise ValueError("Arm end must clear the root and width must fit its diameter")
        # The blend centre is r+f from the origin, tangent to both root
        # and edge. This leaves the complete round clamping area in place.
        f = min(2.4, (end**2 - r**2 + w**2) / (2 * (r - w)) * .95)
        b = sqrt((r + f)**2 - (w + f)**2)
        y, z = r * b / (r + f), r * (w + f) / (r + f)
        outline = (plane.moveTo(end, w).lineTo(b, w).radiusArc((y, z), f)
                   .threePointArc((-r, 0), (y, -z)).radiusArc((b, -w), f)
                   .lineTo(end, -w).close())
    return outline.extrude(_FRONT - _ARM_X).val().cut(arm_holes()).Solids()[0]


def tip_post(length: float) -> cq.Shape:
    """6 x 4 oval spring-lip retainer. Fuse 0.2 mm into a flat at Z=5."""
    rings = [cq.Workplane("XY", origin=(0, length - 6., h)).ellipse(a, a - 1).val()
             for h, a in ((4.8, 2.7), (5.4, 2.7), (5.75, 3.), (6., 3.), (6.2, 2.8))]
    return cq.Solid.makeLoft(rings, ruled=True)


# A common return puts both printed tips and long printed beams inboard.
# Smaller yokes use the same heel milled directly into the web.
_PRINT = "PETG"
_FIX_Z = (-2.25, 2.25)
_TIP_L, _BEAM_L, _CHEEK_X, _FIX_Y = -7.25, -5.25, 6.35, 15.
_LAP_Y, _LAP_X = -13.20, 4.35


@lru_cache(maxsize=4)
def _return_arm(end: float, tapped=False) -> cq.Shape:
    """Pass above the Ø16 can, in front of the ears, then turn inboard."""
    cheek = (cq.Workplane("XY", origin=(0, 0, -4.6))
             .moveTo(_CHEEK_X, 9.5).radiusArc((_CHEEK_X + .9, 8.6), -.9)
             .lineTo(_ARM_X, 8.6).lineTo(_ARM_X, 10.25).lineTo(9.30, 10.25)
             .radiusArc((8.85, 10.70), .45).lineTo(8.85, end)
             .lineTo(_CHEEK_X, end).close().extrude(9.2))
    if tapped:
        taps = [_axial(_CHEEK_X - .1, 9., 1., _FIX_Y, z) for z in _FIX_Z]
        flank = cheek.edges("|X and >Y").fillet(1.65).val().cut(*taps)
    else:
        flank = cheek.val()
    return arm(10.25, 9.2).fuse(flank).clean()


@lru_cache(maxsize=3)
def _button(length: float) -> cq.Shape:
    """M2 button head, modelled at the high limits of the head envelope."""
    screw = (cq.Workplane("XY").polyline([
        (-length, 0), (-length, .85), (-length + .15, 1.),
        (0, 1.), (0, 1.9), (.16, 1.9),
    ]).threePointArc((.75, 1.53), (1.10, .94)).lineTo(1.10, 0)
        .close().revolve(360, (0, 0), (1, 0)).val())
    key = (cq.Workplane("YZ", origin=(.40, 0, 0))
           .polygon(6, 2 * 1.30 / sqrt(3)).extrude(.80).val())
    return screw.cut(key).Solids()[0]


def _clamps(joint, group, prefix, length, x, y, *, rear):
    """Two through bolts clamp the print against a tapped metal cheek."""
    frame = drive_frame(joint)
    screw = _button(length)
    if rear:
        screw = screw.rotate((0, 0, 0), (0, 1, 0), 180)
    link = joint if rear else next(j.parent for j in joints() if j.name == joint)
    return [Part(
        f"{joint}_{prefix}_screw_{i}", link, place(screw.translate((x, y, z)), frame),
        "Black oxide alloy steel", "buy", _BLACK, group,
        {"joint": joint, "thread": "M2x0.4", "length_mm": length,
         "head": "Button, diameter 3.8 x 1.10 maximum", "drive": "1.3 mm hex",
         "engagement_mm": 2.40, "uncertainty": "Verify shank length, underhead radius and creep"},
    ) for i, z in enumerate(_FIX_Z, 1)]


def _attachment(joint: str, group: str, *, tip: bool) -> list[Part]:
    return [
        Part(f"{joint}_arm", joint, place(_return_arm(17.35, True), drive_frame(joint)),
             _METAL, "machine", _GRAPHITE, group,
             {"joint": joint, "thread": "2 x M2x0.4 through cheek", "thickness_mm": 1.60}),
        *_clamps(joint, group, "tip" if tip else "arm", 16. if tip else 14.,
                 _TIP_L if tip else _BEAM_L, _FIX_Y, rear=True),
    ]


def _printed_bore(x0: float, x1: float, y: float, z: float) -> cq.Shape:
    """Ø2.3 through clearance with a self-supporting roof, printed -Z down."""
    r, angle = 1.15, radians(46)
    run, rise = r * sin(angle), r * cos(angle)
    return (cq.Workplane("YZ", origin=(x0, y, z)).moveTo(-run, rise)
            .threePointArc((0, -r), (run, rise)).lineTo(0, r / cos(angle))
            .close().extrude(x1 - x0).val())


def _tip(length: float) -> cq.Shape:
    """A broad pad with flat print land, rounded nose and integral cover catch."""
    end = length - _INTERFACE["tip_allowance"]
    turn = max(17.1, end - 5.5)
    outline = (cq.Workplane("XY", origin=(0, 0, -5.4)).moveTo(_TIP_L + .75, 12.35)
               .lineTo(_CHEEK_X - .75, 12.35).radiusArc((_CHEEK_X, 13.10), -.75)
               .lineTo(_CHEEK_X, turn)
               .bezier([(_CHEEK_X, end - 1.), (3.15, end), (0, end)], includeCurrent=True)
               .bezier([(-3.4, end), (_TIP_L, end - 1.), (_TIP_L, turn)], includeCurrent=True)
               .lineTo(_TIP_L, 13.10).radiusArc((_TIP_L + .75, 12.35), -.75).close())
    pad = (outline.extrude(10.4).edges("<Z").fillet(.65)
           .edges(">Z").fillet(.65).val())
    bores = [_printed_bore(_TIP_L - .1, _CHEEK_X + .1, _FIX_Y, z) for z in _FIX_Z]
    return pad.cut(*bores).fuse(tip_post(length)).clean()


def terminal(joint: str, group: str) -> list[Part]:
    """Hard tip ends 2 mm behind the finished skin landmark."""
    if joint in {j.parent for j in joints()}:
        raise ValueError(f"{joint} is not the last joint of a digit")
    digit = next(j.digit for j in joints() if j.name == joint)
    length = lengths(digit)[2]
    return [
        *_attachment(joint, group, tip=True),
        Part(f"{joint}_tip", joint, place(_tip(length), drive_frame(joint)), _PRINT, "print",
             _GRAPHITE, group, {"joint": joint, "role": "Distal core",
                                "bed": "Palmar flat, post up",
                                "skin_allowance_mm": _INTERFACE["tip_allowance"],
                                "post_xyz_mm": [0., length - 6., 5.]}),
    ]


def _crescent(span: float) -> cq.Shape:
    """Uninterrupted section on the shortest link, concave to the PIP."""
    r, h, end = 12.30, 4.8, span - 8.50
    y = sqrt(r*r - h*h)
    web = (cq.Workplane("YZ", origin=(_BACK, 0, 0)).moveTo(end, -h)
           .lineTo(end, h).lineTo(y, h).threePointArc((r, 0.), (y, -h)).close()
           .extrude(_CHEEK_X - _BACK).edges("|X").fillet(.45).val())
    return web.fuse(_return_arm(end), seat().translate((0, span, 0))).clean()


def _short_yoke(span: float) -> cq.Shape:
    """One side-milled aluminium link where a bolted splice will not fit."""
    if span < 24.:
        return _crescent(span)
    # Cross the motor pair in the free crescent between the proximal sweep
    # and distal barrel. Cut the lightening slot from the end before assembly.
    high = span - 8.55
    low = max(12.35, span - 12.95)
    end = min(high, 15.35)
    plan = (cq.Workplane("XY", origin=(0, 0, -4.5)).moveTo(_BACK, high)
            .lineTo(_SEAT_X, high)
            .bezier([(2.6, high), (4.8, end), (_CHEEK_X, end)], includeCurrent=True)
            .lineTo(_CHEEK_X, 12.35)
            .bezier([(4.8, 12.35), (2.6, low), (_SEAT_X, low)], includeCurrent=True)
            .lineTo(_BACK, low).close())
    web = (plan.extrude(9.).edges("not |Z")
           .filter(lambda e: _BACK + .1 < e.Center().x < _CHEEK_X - .1).fillet(.45).val())
    opening = (cq.Workplane("XZ", origin=(3.60, span, 0)).slot2D(4.40, 3.2)
               .extrude(span).val())
    flange = seat().translate((0, span, 0))
    return web.cut(opening).fuse(_return_arm(end), flange).clean()


def bridge(joint: str, next_joint: str, group: str) -> list[Part]:
    """Parallel bend-to-bend link. Rotor and next stator ride this same body."""
    target = next(j for j in joints() if j.name == next_joint)
    if target.parent != joint:
        raise ValueError(f"{joint} does not carry {next_joint}")
    span = float(target.origin[1, 3])
    # Adjoining joints are not necessarily parallel (spread and rolled thumb).
    offset = np.eye(4)
    offset[1, 3] = span
    if not np.allclose(drive_frame(joint) @ offset, drive_frame(next_joint), atol=1e-8, rtol=0):
        raise ValueError(f"{joint} and {next_joint} need a cross-axis yoke")
    if span > 35.:
        parts = _long_bridge(joint, next_joint, group, span)
    else:
        parts = [Part(f"{joint}_yoke", joint, place(_short_yoke(span), drive_frame(joint)),
                      _METAL, "machine", _GRAPHITE, group, {
                          "joint": joint, "seat": next_joint, "span_mm": span,
                          "finish": "Graphite anodise, mask seats and holes",
                      })]
    return [*parts, *ear_screws(next_joint, group)]


@lru_cache(maxsize=1)
def _tongue() -> cq.Shape:
    tongue = (cq.Workplane("YZ", origin=(_BACK, -12.50, 0))
              .rect(7.4, 9.6).extrude(_SEAT_X - _BACK)
              .edges("|X and <Y").fillet(1.8).val())
    taps = [_axial(_BACK - .1, _SEAT_X + .1, 1., _LAP_Y, z) for z in _FIX_Z]
    return seat().fuse(tongue).cut(*taps).clean()


def _beam(span: float) -> cq.Shape:
    """Waisted print, relieved on the -X side before the tongue starts."""
    outline = [
        (_BEAM_L, 12.35), (_CHEEK_X, 12.35), (_CHEEK_X, 18.30),
        (_LAP_X, span - 16.60), (_LAP_X, span - 9.85),
        (_SEAT_X, span - 9.85), (_SEAT_X, span - 17.70), (_BEAM_L, span - 19.30),
    ]
    body = (cq.Workplane("XY", origin=(0, 0, -5.4)).polyline(outline).close()
            .extrude(10.4).edges("|Z").fillet(.85))
    window = (cq.Workplane("XY", origin=(0, (span - 2.75) / 2, -6.))
              .slot2D(span - 38.25, 5.2, 90.).extrude(12.))
    body = body.cut(window).edges("not |Z").fillet(.65).val()
    through = [_printed_bore(_BEAM_L - .1, _CHEEK_X + .1, _FIX_Y, z) for z in _FIX_Z]
    lap = [_printed_bore(_SEAT_X - .1, _LAP_X + .1, span + _LAP_Y, z) for z in _FIX_Z]
    return body.cut(*through, *lap).clean()


def _long_bridge(joint, target, group, span):
    return [
        *_attachment(joint, group, tip=False),
        Part(f"{joint}_bridge", joint, place(_beam(span), drive_frame(joint)),
             _PRINT, "print", _GRAPHITE, group,
             {"joint": joint, "span_mm": span, "bed": "Palmar flat down"}),
        Part(f"{target}_seat", joint, place(_tongue(), drive_frame(target)), _METAL,
             "machine", _GRAPHITE, group,
             {"joint": target, "seat": target, "thread": "2 x M2x0.4 through tongue"}),
        *_clamps(target, group, "seat", 6., _LAP_X, _LAP_Y, rear=False),
    ]
