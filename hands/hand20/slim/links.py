"""HAND20 Slim links, drive-local mm (+X output, +Y distal, +Z dorsal).

Each moving link is one machined body from the rotor face to the next stator
seat. Printed parts carry skin, wires and the fingertip pad. The metal never
depends on them. See slim/docs/fingers.md for assembly order and limits.
"""
from __future__ import annotations

from functools import lru_cache
from math import atan, cos, degrees, pi, radians, sin, sqrt, tan

import cadquery as cq
import numpy as np

from handcad.core import place
from slim.architecture import stack
from slim.profile import CONFIG, Part, drive_frame, frames, joints, lengths

FRONT, NECK, SPLIT = stack.FRONT, stack.NECK_BACK, stack.SEAT_BACK
ALLOWANCE = CONFIG['interface']['tip_allowance']
START, GAP = 8.50, 8.40     # body starts past own rotor, ends before next barrel
NECK_Y = START + .15
INNER, OUTER = 8.50, 12.00  # own-axis radii beyond and below X = STEP
STEP = 2.65
REAR = -9.50                # cheek surface, inside the open wire lane
FLANGE_R = 7.30             # 0.87 wall outside each rotor screw head
LAND_R = 6.57               # 0.409 to the fixed bezel, the contract's 6.60 gives 0.381
LAND_FILLET = .30           # concave radius at the Ø13.14 land step (0.10 land left above ROOT_BACK)
ARM_FILLET = .50            # concave radius at the Y=8.50 arm step, matching own_keepout() R0.5
ARM_YZ_R = 1.00             # upper palmar YZ corner radius on MCP/PIP for constant-R0.50 rolled sweep
ARM_NOTCH_R = 1.35          # lower concave YZ fillet removing the V-notch where Z=neck_z0 meets Z=-a*Y
FLOOR = 1.80                # print clamped under an M1.6x4 head
CHEEK_THROAT_R = 1.52       # Ø3.04 driver throat: clears Ø2.50 T4 after 0.20 PETG shrink (r>=1.50 reserve)
TAP_DEPTH = 3.20            # full thread, 0.70 spare with a 4.24 screw and a floor printed 0.26 thin
GRAPHITE, STEEL = '#23282B', '#181B1D'
ALLOY, HARD, PRINT = '7075-T6 aluminium', '17-4PH H900 stainless steel', 'PETG'
_BY_NAME = {j.name: j for j in joints()}


# ---- shapes ---------------------------------------------------------------

def _section(y, x0, x1, z0, z1, r) -> cq.Wire:
    """Rounded rectangle in the plane at Y. Same edge order at every station."""
    r = min(r, .49 * (x1 - x0), .49 * (z1 - z0))
    c = r * (1. - sqrt(.5))
    P = lambda x, z: cq.Vector(x, y, z)
    line, arc = cq.Edge.makeLine, cq.Edge.makeThreePointArc
    return cq.Wire.assembleEdges([
        line(P(x0 + r, z0), P(x1 - r, z0)), arc(P(x1 - r, z0), P(x1 - c, z0 + c), P(x1, z0 + r)),
        line(P(x1, z0 + r), P(x1, z1 - r)), arc(P(x1, z1 - r), P(x1 - c, z1 - c), P(x1 - r, z1)),
        line(P(x1 - r, z1), P(x0 + r, z1)), arc(P(x0 + r, z1), P(x0 + c, z1 - c), P(x0, z1 - r)),
        line(P(x0, z1 - r), P(x0, z0 + r)), arc(P(x0, z0 + r), P(x0 + c, z0 + c), P(x0 + r, z0))])


def _loft(rows) -> cq.Shape:
    return cq.Solid.makeLoft([_section(*row) for row in rows], ruled=False)


def _box(x0, x1, y0, y1, z0, z1) -> cq.Shape:
    return cq.Solid.makeBox(x1 - x0, y1 - y0, z1 - z0, (x0, y0, z0))


def _solid(shape: cq.Shape) -> cq.Shape:
    solids = shape.clean().Solids()
    if len(solids) != 1:
        raise ValueError(f'Expected one connected solid, got {len(solids)}')
    return solids[0]


@lru_cache(maxsize=1)
def own_keepout() -> cq.Shape:
    """Swept by the fixed drive as seen from its child. The neck corner has R0.5."""
    r = .5
    return (cq.Workplane('XY').moveTo(-14., 0).lineTo(-14., OUTER).lineTo(STEP, OUTER)
            .lineTo(STEP, INNER).lineTo(NECK - r, INNER)
            .radiusArc((NECK, INNER - r), r).lineTo(NECK, 0).close()
            .revolve(360, (0, 0), (1, 0)).val())


@lru_cache(maxsize=2)
def _land_fillet(r: float = LAND_FILLET) -> cq.Shape:
    """Revolved concave fillet at the Ø13.14 land step (X = NECK, R = LAND_R)."""
    c = r * (1. - sqrt(.5))
    return (cq.Workplane('XY').moveTo(NECK, LAND_R).lineTo(NECK - r, LAND_R)
            .threePointArc((NECK - c, LAND_R + c), (NECK, LAND_R + r)).close()
            .revolve(360, (0, 0), (1, 0)).val())


def _arm_fillet(shape: cq.Shape, r: float = ARM_FILLET) -> cq.Shape:
    """Fused concave prism at the Y = START, X = NECK arm step (OCCT fillet fails on this edge)."""
    edges = [e for e in shape.Edges() if e.geomType() == 'LINE' and e.Length() > 4.
             and abs(e.Center().x - NECK) < 1e-2 and abs(e.Center().y - START) < 1e-2]
    if len(edges) != 1:
        raise ValueError(f'Expected 1 arm-step corner edge at X={NECK}, Y={START}, got {len(edges)}')
    box = edges[0].BoundingBox()
    c = r * (1. - sqrt(.5))
    rib = (cq.Workplane('XY').moveTo(NECK, START).lineTo(NECK - r, START)
           .threePointArc((NECK - c, START - c), (NECK, START - r)).close()
           .extrude(box.zmax - box.zmin).translate((0, 0, box.zmin)).val())
    return shape.fuse(rib).clean()


@lru_cache(maxsize=8)
def root(z0: float, z1: float) -> cq.Shape:
    """Contract land with R0.3 concave fillet, wider rim over bezel and full-width neck."""
    y = 2.
    z = sqrt(FLANGE_R ** 2 - y ** 2)
    rim = (cq.Workplane('YZ', origin=(NECK, 0, 0)).moveTo(y, z)
           .threePointArc((-FLANGE_R, 0.), (y, -z)).lineTo(NECK_Y, z0).lineTo(NECK_Y, z1).close()
           .extrude(FRONT - NECK).val().cut(*stack.root_tools().Solids()))
    # Interim trim of our own land, a no-op once stack.ROOT_R is 6.57 or less.
    # The bezel edge sits 0.15 behind the clamping face at r6.95.
    trim = stack.axial(stack.ROOT_BACK - .1, NECK, FLANGE_R + 1.).cut(
        stack.axial(stack.ROOT_BACK - .2, NECK + .1, LAND_R))
    return stack.root().cut(trim).fuse(rim, _land_fillet()).clean()


def _relief(joint: str) -> float:
    """Palmar slope that leaves 8 degrees per side at the flexion limit."""
    return tan(radians((180. - _BY_NAME[joint].limits[1]) / 2 - 8.))


TOP, BOTTOM, SIDE = 7.90, 7.90, 9.60
NECK_TOP = 6.60


def _neck(joint: str) -> tuple[float, float]:
    """The neck runs outside the parent, so it may pass its palmar relief a little."""
    return -min(_relief(joint) * NECK_Y + 1.10, NECK_TOP), NECK_TOP


@lru_cache(maxsize=16)
def _bone(joint: str, target: str, gap: float = GAP) -> cq.Shape:
    """Whole outer form, before it is split into metal and cheek."""
    span = float(_BY_NAME[target].origin[1, 3])
    end = span - gap
    # Only the output side varies, with continuous curvature, so the long
    # surfaces stay fair. It flares to the rotor and eases off at the next one.
    rows = []
    for y in np.linspace(START, end, 13 if span > 35. else 10):
        flare = max(0., 1. - (y - START) / 4.6) ** 3
        ease = max(0., 1. - (end - y) / 5.) ** 3
        rows.append((y, REAR, SIDE + (FRONT - SIDE) * flare - 3.6 * ease, -BOTTOM, TOP, 3.2))
    body = _loft(rows)
    # Planes through the bend axes keep both links apart at full flexion.
    a, b = _relief(joint), _relief(target)
    z0, z1 = -a * START, NECK_TOP
    far = -min(11., b * gap)
    side = (cq.Workplane('YZ', origin=(-13., 0, 0)).polyline([
        (START, z1), (START + 4.6, TOP), (end, TOP - .8), (end, far),
        (span - 11. / b, -11.), (11. / a, -11.), (START, z0)] if 11. / a < span - 11. / b else [
        (START, z1), (START + 4.6, TOP), (end, TOP - .8), (end, far),
        (span * b / (a + b), -span * a * b / (a + b)), (START, z0)]).close().extrude(26.).val())
    return body.intersect(side).clean()


def _cheek_fixings(joint, target) -> tuple[float, float]:
    """Screw Y and +-Z, central in the hourglass between two round drives."""
    span = float(_BY_NAME[target].origin[1, 3])
    if span < 24.:
        # Equal 0.52 walls from the head recess to both drives and the ear recess.
        return .5855 * span, 4.35
    z = 5.55 if span > 28. else 4.60
    y = (sqrt(OUTER ** 2 - z ** 2) + span - sqrt(GAP ** 2 - z ** 2)) / 2
    # Keep 0.60 of print between the head recess and the next palmar relief.
    b = _relief(target)
    return min(y, span - (z + (1.4 + .60) * sqrt(1. + b * b)) / b), z


def _rolled_arm_fillet(joint: str, span: float, r: float = ARM_FILLET,
                       r_yz: float = ARM_YZ_R, r_notch: float = ARM_NOTCH_R):
    """Candidate D rolled constant-R0.50 arm fillet with C1 palmar exit and R1.50 V-notch blend.

    Sweeps a constant R0.50 ball-endmill profile from dorsal Z = neck_z1 down Y = START,
    continuously around an R1.00 YZ palmar corner onto Z = -a*Y, and bridges Z = neck_z0
    into Z = -a*Y with a concave R1.50 YZ fillet trimmed cleanly to the fair outer bone loft.
    """
    a = _relief(joint)
    alpha = atan(a)
    ca, sa = cos(alpha), sin(alpha)
    neck_z0, neck_z1 = _neck(joint)

    end = span - GAP
    rows = []
    for y in np.linspace(START, end, 13 if span > 35. else 10):
        flare = max(0., 1. - (y - START) / 4.6) ** 3
        ease = max(0., 1. - (end - y) / 5.) ** 3
        rows.append((y, REAR, SIDE + (FRONT - SIDE) * flare - 3.6 * ease, -BOTTOM, TOP, 3.2))
    fair_env = _loft(rows).fuse(_box(REAR, FRONT + .1, 0., START + .001, -12., 12.)).clean()

    y0 = START + r_yz
    z0 = -a * y0 + r_yz / ca
    yt2, zt2 = y0 - r_yz * sa, z0 - r_yz * ca
    y_v, z_v = START, -a * START
    phi_m = .5 * (.5 * pi - alpha)
    ym, zm = y0 - r_yz * cos(phi_m), z0 - r_yz * sin(phi_m)

    corner_cut = (cq.Workplane('YZ', origin=(SPLIT - 1., 0, 0))
                  .moveTo(START, z0).threePointArc((ym, zm), (yt2, zt2))
                  .lineTo(y_v - .5, z_v - .5).lineTo(START - .5, z0).close()
                  .extrude(FRONT - SPLIT + 2.).val())

    y_pal = -neck_z0 / a
    zn = neck_z0 - r_notch
    yn = y_pal - r_notch * tan(.5 * alpha)
    yn1, zn1 = yn, neck_z0
    yn2, zn2 = yn + r_notch * sa, zn + r_notch * ca
    ang_m = .5 * pi - .5 * alpha
    ynm, znm = yn + r_notch * cos(ang_m), zn + r_notch * sin(ang_m)

    neck_ext = (cq.Workplane('YZ', origin=(NECK, 0, 0))
                .moveTo(START, neck_z0).lineTo(yn1, zn1)
                .threePointArc((ynm, znm), (yn2, zn2))
                .lineTo(yt2, zt2).lineTo(START, z0).close()
                .extrude(FRONT - NECK).val()).intersect(fair_env)

    c = r * (1. - sqrt(.5))
    seg1 = (cq.Workplane('XY').moveTo(NECK, START).lineTo(NECK - r, START)
            .threePointArc((NECK - c, START - c), (NECK, START - r)).close()
            .extrude(neck_z1 - z0).translate((0, 0, z0)).val())
    seg2 = (cq.Workplane('XY', origin=(0, 0, z0)).moveTo(NECK, START).lineTo(NECK - r, START)
            .threePointArc((NECK - c, START - c), (NECK, START - r)).close()
            .revolve(90. - degrees(alpha), (0, y0), (1, y0)).val())
    L3 = (zt2 - zn2) / sa + 1.5
    plane3 = cq.Plane(origin=(NECK, yt2, zt2), xDir=(1, 0, 0), normal=(0, ca, -sa))
    seg3 = (cq.Workplane(plane3).moveTo(0, 0).lineTo(-r, 0).threePointArc((-c, c), (0, r))
            .close().extrude(L3).val())

    y_far = yn2 + 3.
    clip_yz = (cq.Workplane('YZ', origin=(NECK - r - 1., 0, 0))
               .moveTo(0., neck_z0).lineTo(yn1, zn1)
               .threePointArc((ynm, znm), (yn2, zn2))
               .lineTo(y_far, -a * y_far).lineTo(y_far, neck_z1 + 1.)
               .lineTo(0., neck_z1 + 1.).close().extrude(r + 2.).val())
    fillet_all = seg1.fuse(seg2, seg3).intersect(clip_yz).intersect(fair_env).clean()
    return corner_cut, neck_ext, fillet_all


def _metal(joint: str, target: str) -> cq.Shape:
    span = float(_BY_NAME[target].origin[1, 3])
    y, z = _cheek_fixings(joint, target)
    corner_cut, neck_ext, rolled_fillet = _rolled_arm_fillet(joint, span)
    body = _bone(joint, target).intersect(_box(SPLIT, 13., 0, span, -12, 12)).cut(own_keepout(), corner_cut)
    if span > 35.:
        # Rear pockets leave a C section, tied across by the screw rib.
        for a, b in ((13.9, y - 2.4), (y + 2.4, span - 14.)):
            pocket = (cq.Workplane('XY').box(8.75, b - a, 11.2, centered=(False, False, True))
                      .edges('|X').fillet(1.6).val().translate((SPLIT, a, 0)))
            body = body.cut(pocket)
    body = body.fuse(root(*_neck(joint)), neck_ext, stack.seat().translate((0, span, 0)), rolled_fillet)
    taps = [stack.axial(SPLIT - .1, SPLIT + TAP_DEPTH, .8, y, s * z) for s in (-1, 1)]
    lanes = [t.translate((0, span, 0)) for t in stack.seat_tools().Solids()]
    return _solid(body.cut(*taps, *lanes))


def _cheek(joint: str, target: str) -> cq.Shape:
    """Skin support beside the wire lane. Prints on its flat metal side."""
    span = float(_BY_NAME[target].origin[1, 3])
    y, z = _cheek_fixings(joint, target)
    # Unlike the metal, the cheek may wrap the next barrel. It goes on after the
    # ear screws, so only their heads need room.
    body = _bone(joint, target, 5.5).intersect(_box(-13., SPLIT, 0, span, -12, 12))
    cuts = [stack.axial(-14., 0., GAP, span), own_keepout(),
            *[stack.axial(-14., 0., 1.60, span + v, w) for v, w in stack.EAR_YZ if v < 0]]
    if span > 35.:
        # Four wires for each of two drives. The lane stays open near both bends.
        # Lips have 45 degree undersides and the floor ramps out at each end.
        x, half, lip, a, b = REAR, 3.15, .45, 22., span - 15.5
        cuts.append((cq.Workplane('XZ').polyline([
            (x - 1., lip - half), (x + .45, lip - half), (x + .45 + lip, -half),
            (x + 1.75, -half), (x + 1.75, half), (x + .45 + lip, half),
            (x + .45, half - lip), (x - 1., half - lip)]).close().extrude(-(b - a)).val()
            .translate((0, a, 0))))
        for u, v in ((a, a - 1.75), (b, b + 1.75)):
            cuts.append(cq.Workplane('XY', origin=(0, 0, -half)).polyline(
                [(x - .5, u), (x + 1.75, u), (x, v), (x - .5, v)]).close().extrude(2 * half).val())
    head = SPLIT - FLOOR
    holes = []
    for s in (-1, 1):
        holes.append(stack.axial(head - .1, SPLIT + .1, .9, y, s * z))
        if span < 24.:
            # Little PIP sits in a 3.84 mm hourglass between both drives: keep the full
            # 1.80 mm clamping floor and relieve above the screw head plane.
            z_lim = s * (z - CHEEK_THROAT_R)
            holes.append(_box(-13., head, 0., span, min(z_lim, s * 12.), max(z_lim, s * 12.)))
        else:
            holes.append(stack.axial(-13., head, CHEEK_THROAT_R, y, s * z))
            # Side-open U-slot to head on MCP cheeks (prevents <0.50 outer wall),
            # and from X=-7.50 outward on taller PIP cheeks before the corner rounds in.
            slot_x = head if span > 28. else -7.50
            holes.append(_box(-13., slot_x, y - CHEEK_THROAT_R, y + CHEEK_THROAT_R,
                              min(s * z, s * 12.), max(s * z, s * 12.)))
    return _solid(body.cut(*cuts, *holes))


def _tip_sizes(length: float) -> tuple[float, float, float, float]:
    """Half width, palmar and dorsal depth and tongue end, all from the metal length."""
    from slim.tipshape import metal_length
    length = metal_length(length)
    small = length < 22.
    end = length - ALLOWANCE
    return (6.48, 5.7, 5.2, end - 3.05) if small else (6.98, 6.2, 5.6, end - 3.6)


TIP_START, TONGUE_Z, TIP_SCREW_X = 12.30, 1.30, 3.00
SLIDE = .20                  # printed tip to metal, tongue and shoulder alike, for a 0.2 print error


def _tip_screw_y(length):
    return max(14.6, (OUTER + .2 + _tip_sizes(length)[3]) / 2)


def _distal(joint: str, length: float) -> cq.Shape:
    w, p, d, end = _tip_sizes(length)
    stop = TIP_START - SLIDE
    rows = []
    for t in np.linspace(0., 1., 6):
        rows.append((START + (stop - START) * t, .5, w + (FRONT - w) * (1. + cos(pi * t)) / 2,
                     -p, d, 2.2))
    body = _loft(rows).cut(own_keepout())
    from slim.tipshape import distal_tongue
    tongue = distal_tongue(length, w, end, TONGUE_Z)
    y = _tip_screw_y(length)
    taps = [cq.Solid.makeCylinder(.8, 4., (s * TIP_SCREW_X, y, -2.)) for s in (-1, 1)]
    return _solid(_arm_fillet(body.fuse(tongue, root(-p, d))).cut(*taps))


def _tip_form(length: float, inset=0., stations=10) -> cq.Shape:
    """Tapered asymmetric fingertip with arched nail line and rising palmar pulp."""
    from slim.tipshape import finger_tip_form
    return finger_tip_form(length, inset=inset, stations=max(stations, 14))


def _tip(length: float) -> cq.Shape:
    w, _, _, end = _tip_sizes(length)
    body = _tip_form(length)
    slide = SLIDE
    k = tan(radians(46.))
    from slim.tipshape import FINGER_TIP_CBORE_R, finger_tip_pocket
    pocket = finger_tip_pocket(length, w, end, TONGUE_Z, slide)
    y, seat = _tip_screw_y(length), TONGUE_Z + slide + 1.48
    cuts = [pocket]
    for s in (-1, 1):
        for r, z0, z1 in ((.95, 0., seat + .1), (FINGER_TIP_CBORE_R, seat, 9.)):
            a = r * sin(radians(44.))
            b = r * sqrt(1. - sin(radians(44.)) ** 2)
            hole = (cq.Workplane('XY', origin=(s * TIP_SCREW_X, y, z0)).moveTo(-b, a)
                    .threePointArc((0, -r), (b, a)).lineTo(0, a + b * k).close()
                    .extrude(z1 - z0).val())
            cuts.append(hole)
    # Shallow perimeter seat for the edge of any skin or slip-on pad.
    g0, g1 = TIP_START + .55, TIP_START + 1.35
    d = _tip_sizes(length)
    ring = _box(-9, 9, g0, g1, -9, 9).cut(_loft([
        (v, .35 - d[0], d[0] - .35, .35 - d[1], d[2] - .35, 3.1) for v in (g0 - .1, g1 + .1)]))
    return _solid(body.cut(*cuts).cut(ring))


@lru_cache(maxsize=1)
def _yoke_shape() -> cq.Shape:
    """Spread link frame. Rotor axis along Z, next bend axis along X."""
    reach = CONFIG['spread_offset']
    end = reach - GAP
    clock = np.linalg.inv(frames()['index_spread']) @ drive_frame('index_spread')
    top, low = 6.60, -6.40
    rows = []
    for t in np.linspace(0., 1., 8):
        rows.append((START + (end - START) * t, -6.5, 6.5, low,
                     top + (FRONT - top) * (1. + cos(pi * t)) / 2, 1.8))
    wedge = (cq.Workplane('YZ', origin=(-9., 0, 0)).polyline(
        [(10., -1.), (14.2, low - .1), (10., low - .1)]).close().extrude(18.).val())
    body = _loft(rows).cut(place(own_keepout(), clock), wedge)
    body = body.fuse(place(root(-6.5, 6.5), clock), stack.seat().translate((0, reach, 0)))
    body = place(_arm_fillet(place(body, np.linalg.inv(clock))), clock)
    lanes = [t.translate((0, reach, 0)) for t in stack.seat_tools().Solids()]
    return _solid(body.cut(*lanes))


# ---- parts ----------------------------------------------------------------

def _part(name, link, shape, material, process, group, **meta) -> Part:
    return Part(name, link, shape, material, process, GRAPHITE, group, meta)


def _screw(name, link, shape, group, length, engagement, **meta) -> Part:
    return Part(name, link, shape, 'SUSXM7 stainless steel', 'buy', STEEL, group, {
        'manufacturer': 'NBK', 'sku': f'SNZCXS-M1.6-{length}', 'thread': 'M1.6x0.35',
        'length_mm': float(length), 'drive': 'Hexalobular 4', 'head_diameter_mm': 2.4,
        'head_height_mm': .5, 'engagement_mm': engagement,
        'mass_g': .05 if length == 3 else .06,
        'uncertainty': 'Major-diameter envelope. Confirm thread, stock and torque on sample', **meta})


def rotor_screws(joint: str, group: str) -> list[Part]:
    frame = drive_frame(joint)
    return [_screw(f'{joint}_rotor_screw_{i}', joint, place(s, frame), group, 3, 1.90, joint=joint)
            for i, s in enumerate(stack.rotor_screws(), 1)]


def ear_screws(joint: str, group: str) -> list[Part]:
    frame, parent = drive_frame(joint), _BY_NAME[joint].parent
    return [_screw(f'{joint}_ear_screw_{i}', parent, place(s, frame), group, 4, 1.50, joint=joint)
            for i, s in enumerate(stack.ear_screws(), 1)]


def yoke(joint: str, group: str = 'finger') -> list[Part]:
    """Spread output to the first parallel bend, with both sets of screws."""
    target = next(j.name for j in joints() if j.parent == joint)
    return [_part(f'{joint}_yoke', joint, place(_yoke_shape(), frames()[joint]), HARD, 'machine',
                  group, joint=joint, seat=target, finish='Black oxide, mask seats'),
            *rotor_screws(joint, group), *ear_screws(target, group)]


def phalanx(joint: str, target: str, group: str = 'finger') -> list[Part]:
    """Parallel bend to parallel bend. One metal body and one printed cheek."""
    if _BY_NAME[target].parent != joint:
        raise ValueError(f'{joint} does not carry {target}')
    frame, (y, z) = drive_frame(joint), _cheek_fixings(joint, target)
    screw = stack._screw(4., SPLIT - FLOOR, False)
    steel = joint.endswith('_mcp')
    return [
        _part(f'{joint}_link', joint, place(_metal(joint, target), frame),
              HARD if steel else ALLOY, 'machine', group,
              joint=joint, seat=target, span_mm=float(_BY_NAME[target].origin[1, 3]),
              finish='Black oxide, mask seats and threads' if steel
              else 'Graphite anodise, mask seats and threads'),
        _part(f'{joint}_cheek', joint, place(_cheek(joint, target), frame), PRINT, 'print', group,
              joint=joint, role='Skin support and wire lane',
              bed='Flat metal-facing side down', print_up_local=[-1, 0, 0]),
        *rotor_screws(joint, group), *ear_screws(target, group),
        *[_screw(f'{joint}_cheek_screw_{i}', joint, place(screw.translate((0, y, s * z)), frame),
                 group, 4, 2.20, joint=joint) for i, s in enumerate((-1, 1), 1)]]


def terminal(joint: str, group: str = 'finger') -> list[Part]:
    """Last bend to a hard tip that stops 2 mm before the finished skin."""
    digit = _BY_NAME[joint].digit
    length, frame = lengths(digit)[2], drive_frame(joint)
    z = TONGUE_Z + SLIDE + 1.48
    screw = stack._screw(4., 0., True).rotate((0, 0, 0), (0, 1, 0), -90)
    y = _tip_screw_y(length)
    return [
        _part(f'{joint}_link', joint, place(_distal(joint, length), frame), ALLOY, 'machine', group,
              joint=joint, role='Distal root and tongue', finish='Graphite anodise, mask threads'),
        _part(f'{joint}_tip', joint, place(_tip(length), frame), PRINT, 'print', group,
              joint=joint, role='Fingertip', bed='Open end down, nose up', print_up_local=[0, 1, 0],
              skin_allowance_mm=float(ALLOWANCE)),
        *rotor_screws(joint, group),
        *[_screw(f'{joint}_tip_screw_{i}', joint, place(screw.translate((s * TIP_SCREW_X, y, z)), frame),
                 group, 4, 2.32, joint=joint) for i, s in enumerate((-1, 1), 1)]]
