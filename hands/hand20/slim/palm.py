"""HAND20 Slim palm: open tray, five drive seats, guard, wrist (world mm).

A thin palmar floor carries three deep ribs that end directly under the drive
seats. The interposer sits inside the ribs, so the back of the hand stays at
drive height. Every drive is a bench-built module on a metal seat with two M2
screws. All stations come from slim.profile, see docs/palm.md.
"""
from __future__ import annotations

from dataclasses import dataclass
from functools import lru_cache
from math import sqrt

import cadquery as cq
import numpy as np

from handcad.core import place
from slim.architecture import stack
from slim.profile import Part, drive_frame, joints

GRAPHITE, BRASS, BLACK = '#23282B', '#B8935A', '#181B1D'
BASES = tuple(j.name for j in joints() if j.parent == 'palm')
FINGER_BASES = tuple(n for n in BASES if not n.startswith('thumb'))
THUMB = 'thumb_opposition'

# Interfaces shared with electronics and the covers.
ARM_Y, ARM_XZ = -25., tuple((x, z) for x in (-18., 18.) for z in (-8., 8.))
WRIST = (60., 29., 9.5)                     # width, depth, corner at the crease
BOARD_X = 3.                                # board, saddle and ribs, clears the thumb motor
BOARD_XY = tuple((BOARD_X + x, y) for x in (-20., 20.) for y in (19., 29.))
BOARD_Z, BOARD_T, INSULATOR = 3., 1.2, .5
SADDLE_Z = BOARD_Z
TIE = (3., 2., -2.4)                        # tie slot width, straight height, bottom z
CUFF_XY = ((-16., 2.5), (16., 2.5))
CUFF_T, CUFF_PAD, CUFF_END = 1.4, 1.6, 3.2
CUFF_FIT = .35                              # per side, the two screw lands stay in contact
CUFF_START = -3.8
SHOULDER_Y = CUFF_START - CUFF_FIT
CUFF_LAND = -WRIST[1] / 2 + CUFF_PAD
GUARD_XY_BASE = ((-22., 3.2), (23., 3.2), (-21., 44.), (30., 31.))
GUARD_Z, GUARD_T, GUARD_LAND = 8.8, 1.4, 8.2
GUARD_RECESS = .1                           # Ø3.8 head in a Ø4.0, 90° countersink

# Load structure.
FLOOR = (-10.5, -8.3)
RIB_TOP = 2.3
SLOT_Y_BASE = 43.                           # baseline floor edge, looms drop beyond it
TAB = (-19.2, -9.7)                         # drive-local Y of the seat tab
TAB_W, TAB_R, CHEEK = 14.5, 4., 1.5
TAB_FIT, PAD_T = .20, 6.                    # clearance per side, not a locator
SEAT_YZ = ((-15.2, -5.3), (-15.2, 5.3))      # 3.8 mm heads stay inside the tab edge

# Baseline finger spread drive Y datums (world mm) used to track proximal base shifts.
_BASE_Y0 = {
    'index_spread': 68.55,
    'middle_spread': 70.763655,
    'ring_spread': 66.268653,
    'little_spread': 55.435120,
}


def _finger_dy() -> dict[str, float]:
    """Signed Y shift (mm) of each finger spread base relative to the baseline datum."""
    out = {}
    for joint, y0 in _BASE_Y0.items():
        dy = float(drive_frame(joint)[1, 3]) - y0
        out[joint] = 0. if abs(dy) < 1e-4 else round(dy, 4)
    return out


def _g4_dy() -> float:
    """Signed Y shift (mm) of the ulnar distal guard screw (capped at -3.5 -> Y=27.5)."""
    dl = min(0., _finger_dy()['little_spread'])
    return round(max(-3.5, dl), 4)


def slot_y() -> float:
    """Distal palmar floor edge (world Y mm); pulls back with proximal finger shifts."""
    dy = _finger_dy()
    shift = min(0., dy['index_spread'], dy['middle_spread'], dy['ring_spread'])
    return round(SLOT_Y_BASE + shift, 4)


def guard_xy() -> tuple[tuple[float, float], ...]:
    """Four dorsal guard screw centres (world XY mm); ulnar distal tracks little_spread."""
    g0, g1, g2, (x3, y3) = GUARD_XY_BASE
    return (g0, g1, g2, (x3, round(y3 + _g4_dy(), 4)))


GUARD_XY = guard_xy()
SLOT_Y = slot_y()


# --- small solids -----------------------------------------------------------

def _cyl(x, y, z0, z1, r) -> cq.Shape:
    return cq.Solid.makeCylinder(r, z1 - z0, (x, y, z0))


def _slab(points, z0, z1, radius=0.) -> cq.Shape:
    """Extruded plan polygon with every corner rounded in plan."""
    wire = cq.Wire.makePolygon([(x, y, z0) for x, y in points], close=True)
    if radius:
        wire = wire.fillet2D(radius, wire.Vertices())
    return cq.Solid.extrudeLinear(wire, [], (0, 0, z1 - z0))


def _rect(cx, cy, w, h):
    return [(cx - w/2, cy - h/2), (cx + w/2, cy - h/2),
            (cx + w/2, cy + h/2), (cx - w/2, cy + h/2)]


def _section(y, w, h, r, x=0., z=0.) -> cq.Wire:
    """XZ rounded rectangle, same seam and edge order at every station."""
    a, b = w/2, h/2
    return (cq.Workplane('XZ', origin=(x, y, z)).moveTo(r - a, -b)
            .lineTo(a - r, -b).radiusArc((a, r - b), -r)
            .lineTo(a, b - r).radiusArc((a - r, b), -r)
            .lineTo(r - a, b).radiusArc((-a, b - r), -r)
            .lineTo(-a, r - b).radiusArc((r - a, -b), -r).close().val())


def _loft(*sections, ruled=True) -> cq.Shape:
    return cq.Solid.makeLoft([_section(*s) for s in sections], ruled)


def _wrist_tube(y0, y1, inset=0.) -> cq.Shape:
    w, h, r = WRIST
    s = (w - 2*inset, h - 2*inset, r - inset)
    return _loft((y0, *s), (y1, *s))


def _local_plate(x0, x1, y0, y1, w, r) -> cq.Shape:
    """Rounded plate normal to a drive axis, in drive-local coordinates."""
    return (cq.Workplane('YZ', origin=(x0, (y0 + y1)/2, 0)).rect(y1 - y0, w)
            .extrude(x1 - x0).edges('|X').fillet(r).val())


# --- drive seats ------------------------------------------------------------

def seat_frame(joint: str) -> np.ndarray:
    """Seat datum. Every tab lies along local -Y, toward the wrist on all axes."""
    return drive_frame(joint)


@lru_cache(maxsize=1)
def seat() -> cq.Shape:
    """One machined part on all five base axes: shared seat plus a screw tab."""
    tab = _local_plate(stack.SEAT_BACK, stack.SEAT_FRONT, TAB[0], 0., TAB_W, TAB_R)
    holes = [stack.axial(stack.SEAT_BACK - .1, stack.SEAT_FRONT + .1, 1.2, y, z)
             for y, z in SEAT_YZ]
    body = stack.seat().fuse(tab).clean()
    # Ease the two re-entrant corners where the tab leaves the round lugs.
    root = [e for e in body.edges('|X').Edges()
            if abs(abs(e.Center().z) - TAB_W/2) < .01 and -9.7 < e.Center().y < -8.]
    if len(root) != 2:
        raise RuntimeError(f'Expected two tab root edges, found {len(root)}')
    body = body.fillet(1.2, root)
    for tool in (*stack.seat_tools().Solids(), *holes):
        body = body.cut(tool)
    return body.clean().Solids()[0]


def _pad(joint: str) -> cq.Shape:
    """Printed land behind one tab. Cheeks take yaw load, not the screws."""
    x = stack.SEAT_BACK
    pad = _local_plate(x - PAD_T, x + 1.3, TAB[0], TAB[1], TAB_W + 2*CHEEK, 3.)
    pad = pad.fillet(1., cq.Workplane(obj=pad).faces('<X').edges().vals())
    # Bevel the distal underside. The thumb MCP motor passes below the index pad.
    y, back = TAB[1], x - PAD_T
    bevel = cq.Wire.makePolygon([(back - 1., y - 3.4, -20.), (back + 3.8, y + 1., -20.),
                                 (back - 1., y + 1., -20.)], close=True)
    pad = pad.cut(cq.Solid.extrudeLinear(bevel, [], (0, 0, 40.)))
    # Stop the cheeks square, before the corner radii pinch them to a point.
    w = TAB_W + 2*CHEEK + 2.
    pad = pad.cut(cq.Solid.makeBox(5., 3.8, w, (x, TAB[0] - 1., -w/2))).clean()
    pad = place(pad, seat_frame(joint))
    if joint == THUMB:
        # The tilted cheeks would start as a knife edge. Give each a level foot.
        inner = TAB_W/2 + TAB_FIT
        for side, edge in ((-1, TAB_W/2 + CHEEK), (1, inner)):
            level = float((seat_frame(joint) @ (x + 1.3, 0., side*edge, 1.))[2])
            strip = place(cq.Solid.makeBox(20., 40., 4., (
                x, -30., inner if side > 0 else -inner - 4.)), seat_frame(joint))
            below = cq.Solid.makeBox(80., 80., 20., (-74., -34., level - 20.))
            pad = pad.cut(strip.intersect(below))
    return pad.clean()


def _module_tools(joint: str) -> list[cq.Shape]:
    """Straight insertion path of a drive module, with running clearance."""
    front, back = 40., -40.
    c = TAB_FIT
    tools = [
        _local_plate(stack.SEAT_BACK, front, TAB[0] - c, 0., TAB_W + 2*c, TAB_R + c),
        stack.axial(stack.SEAT_BACK - .8, front, stack.I['seat_radius'] + .5),
        stack.axial(back, front, stack.I['motor_diameter']/2 + .5),
    ]
    tools += [stack.axial(-6., 0., 1.7, y, z) for y, z in stack.EAR_YZ]
    # Starts below the seat face, so a tall print can never catch a screw head.
    tools += [stack.axial(stack.SEAT_FRONT - .35, front, 2.3, y, z) for y, z in SEAT_YZ]
    return [place(t, seat_frame(joint)) for t in tools]


# --- fasteners --------------------------------------------------------------

@dataclass(frozen=True)
class Fixing:
    """Insert mouth at `point`, local +Z toward the screwdriver."""
    name: str
    point: tuple
    normal: tuple
    kind: str = 'M2'
    grip: float = 0.
    length: float = 0.
    head: str = 'low'

    def locate(self, shape: cq.Shape) -> cq.Shape:
        x = (0, 0, 1) if abs(self.normal[2]) < .5 else (1, 0, 0)
        return shape.moved(cq.Plane(self.point, xDir=x, normal=self.normal).location)


def fixings() -> list[Fixing]:
    out = [Fixing(f'board_{i}', (x, y, BOARD_Z - INSULATOR), (0, 0, 1),
                  grip=BOARD_T + INSULATOR, length=5.)
           for i, (x, y) in enumerate(BOARD_XY, 1)]
    out += [Fixing(f'guard_{i}', (x, y, GUARD_LAND), (0, 0, 1),
                   grip=GUARD_Z + GUARD_T - GUARD_LAND - GUARD_RECESS, length=6., head='flat')
            for i, (x, y) in enumerate(guard_xy(), 1)]
    out += [Fixing(f'cuff_{i}', (x, y, CUFF_LAND), (0, 0, -1), grip=CUFF_PAD,
                   length=6., head='cuff') for i, (x, y) in enumerate(CUFF_XY, 1)]
    out += [Fixing(f'arm_{i}', (x, ARM_Y, z), (0, -1, 0), kind='M3')
            for i, (x, z) in enumerate(ARM_XZ, 1)]
    for joint in BASES:
        frame = seat_frame(joint)
        for i, (y, z) in enumerate(SEAT_YZ, 1):
            p = (frame @ (stack.SEAT_BACK, y, z, 1.))[:3]
            out.append(Fixing(f'{joint}_seat_{i}', tuple(map(float, p)),
                              tuple(map(float, frame[:3, 0])),
                              grip=stack.SEAT_FRONT - stack.SEAT_BACK, length=6.))
    return out


@lru_cache(maxsize=2)
def _insert(kind: str) -> tuple[cq.Shape, cq.Shape]:
    """Set insert at pilot diameter (knurl omitted) and the printed pocket."""
    r, bore, length, blind = (1.6, 1., 4., 5.1) if kind == 'M2' else (2., 1.5, 5.7, 8.4)
    return (_cyl(0, 0, -length, 0, r).cut(_cyl(0, 0, -length - 1, 1, bore)),
            _cyl(0, 0, -blind, .2, r))


@lru_cache(maxsize=4)
def _screw(length: float, head: str) -> cq.Shape:
    """M2 screw, grip face at z=0. Flat heads are flush there instead."""
    if head == 'flat':
        body = _cyl(0, 0, -length, 0, 1.).fuse(cq.Solid.makeCone(1., 1.9, .9, (0, 0, -.9)))
        return body.cut(_cyl(0, 0, -.6, .1, .85)).clean()
    r, h = (1.6, 1.1) if head == 'cuff' else (1.9, 1.3)
    hexagon = (cq.Workplane('XY', origin=(0, 0, h - .7))
               .polygon(6, 2*1.3/sqrt(3.)).extrude(1.).val())
    return _cyl(0, 0, -length, 0, 1.).fuse(_cyl(0, 0, 0, h, r)).cut(hexagon).clean()


# --- wrist and cuff ---------------------------------------------------------

def cuff_tongue() -> cq.Shape:
    """Compliant tongue with bead, key and two screw pads for a cover owner."""
    rim = _wrist_tube(CUFF_START, CUFF_END).cut(_wrist_tube(-4., 3.5, CUFF_T))
    bead = _wrist_tube(-3.1, -2.1, CUFF_T - .4).cut(_wrist_tube(-3.3, -1.9, 2.5))
    key = cq.Solid.makeBox(1.8, 3.4, 5.6, (-WRIST[0]/2 + 1., -3.6, -2.8))
    z = -WRIST[1]/2
    pads = [_slab(_rect(x, y, 6., 6.), z, z + CUFF_PAD, 2.5) for x, y in CUFF_XY]
    holes = [_cyl(x, y, z - 1., z + 4., 1.2) for x, y in CUFF_XY]
    return rim.fuse(bead, key, *pads).cut(*holes).clean()


def _wrist() -> cq.Shape:
    """Taper from the arm face to the crease, no shoulder.

    The palm side stays level with the arm face to y -13. That is the print
    foot. The back keeps its single straight taper.
    """
    w, h, r = WRIST
    top, foot = 15.5 - 9.5/15.5*(31. - h)/2, -15.5
    body = _loft((ARM_Y, 60., 31., 7.), (-22.5, 60., 31., 7.),
                 (-13., 60., top - foot, 8.5, 0., (top + foot)/2), (-7., w, h, r), (SHOULDER_Y, w, h, r))
    # Room all round the cuff tongue, with a deeper groove for its bead.
    neck = CUFF_T + CUFF_FIT
    return body.fuse(_wrist_tube(SHOULDER_Y, -3.45, neck), _wrist_tube(-3.45, -1.75, 2.5 + CUFF_FIT),
                     _wrist_tube(-1.75, 0., neck))


def _wrist_cuts() -> list[cq.Shape]:
    duct = _loft(*((y, w, h, 1.2, x, z) for y, x, z, h, w in (
        (-26., 0., 0., 12., 17.6), (-22., 0., 0., 12., 17.6), (-10., 1.6, 2.6, 8., 17.6),
        (-5., 2.5, 3.6, 6.6, 17.6), (1., BOARD_X, 4.6, 6., 23.6))))
    key = cq.Solid.makeBox(3.55, -SHOULDER_Y, 6.3, (-WRIST[0]/2 - .4, SHOULDER_Y, -3.15))
    # Nothing of the palm may enter the cuff's own ring just past the crease.
    ring = _wrist_tube(-1.6, CUFF_END + CUFF_FIT, -4.).cut(
        _wrist_tube(-2., CUFF_END + 1., CUFF_T + CUFF_FIT), *_cuff_stops())
    return [duct, key, ring, _hollow(-1), _hollow(1)]


def _hollow(side) -> cq.Shape:
    """Side cavity open at the arm face, roofs under 7 mm wide, no support."""
    # The duct drifts toward +X, so that cavity starts farther out.
    inner, outer = (12.4 if side > 0 else 10.8), 26.6
    x, w = side*(inner + outer)/2, outer - inner
    cavity = _loft((-26., w, 23., 5., x), (-9., w, 21.6, 5., x))
    for z in (-8., 8.):
        column = _loft((-27., 7.6, 7.6, 3.7, side*18., z), (-15., 7.6, 7.6, 3.7, side*18., z),
                       (-10.5, 2.4, 7.6, 1.1, side*18., z*1.35))
        cavity = cavity.cut(column)
    # Full-height web carries both columns, so neither hangs in the print.
    cavity = cavity.cut(cq.Solid.makeBox(3., 17., 26., (side*18. - 1.5, -27., -13.)))
    # Roof height falls on a 0.16 layer step above a 0.20 first layer.
    inner, outer = (12.8 if side > 0 else 11.6), 23.6
    x, w = side*(inner + outer)/2, outer - inner
    deep = _loft((-10., w, 14.84, 4., x), (-5., w, 14.84, 4., x))
    return cavity.fuse(deep).clean()


# --- tray -------------------------------------------------------------------

def _beam(a, b) -> cq.Shape:
    """Rounded XZ-section member between (x, y, z, width, depth, radius) ends."""
    return _loft(*((y, w, h, r, x, z) for x, y, z, w, h, r in (a, b)))


def _floor() -> cq.Shape:
    sy = slot_y()
    dg = _g4_dy()
    outline = [(-10., -1.5), (27., -1.5), (33., 12.), (37.5, 30. + dg), (23.6, 33.6 + dg),
               (23.4, sy), (-19.2, sy), (-19.2, 13.)]
    floor = _slab(outline, *FLOOR, 1.6)
    lip = [e for e in floor.Edges() if e.geomType() == 'LINE'
           and abs(e.Center().y - sy) < 1e-4 and e.BoundingBox().xlen > 5.]
    return floor.fillet(.9, lip)


def _ribs() -> list[cq.Shape]:
    z0 = FLOOR[0]
    sy = slot_y()
    dy = _finger_dy()
    di = min(0., dy['index_spread'])
    dm = min(0., dy['middle_spread'])
    dr = min(0., dy['ring_spread'])
    dl = min(0., dy['little_spread'])
    out = []
    # Outer pair passes under the board screws and runs into the seat pads.
    radial = _slab(_rect(BOARD_X - 20., 26.75 + di/2, 3.6, 56.5 + di), z0, RIB_TOP, 1.2)
    # Past the floor it steps up, so the index loom can cross underneath.
    under = _slab([(-25., sy), (-10., sy), (-10., 70.), (-25., 70.)], -12., -6.8)
    over = _slab([(-25., 50. + di), (-10., 50. + di), (-10., 70.), (-25., 70.)], -1.2, 9.)
    out.append(radial.cut(under).cut(over))
    ulnar = _slab(_rect(BOARD_X + 20., 23.25 + dr/2, 3.6, 49.5 + dr), z0, RIB_TOP, 1.2)
    # Leaves the little finger loom its own drop beside the ulnar rib (extra 0.20 mm X relief when shifted).
    ux = 23.4 if dl < 0. else 23.6
    out.append(ulnar.cut(_slab([(ux, 33.8 + dl), (30., 33.8 + dl), (30., 60.), (ux, 60.)], -12., 9.)))
    centre = _slab(_rect(BOARD_X, 26. + dm/2, 3., 55. + dm), z0, RIB_TOP, 1.)
    out.append(centre.cut(_slab([(0., 36.), (6., 36.), (6., 60.), (0., 60.)], -1.6, 9.)))
    return out


def _gussets() -> list[cq.Shape]:
    """Direct ties: thumb pad to wrist, index pad to rib, ulnar edge, guard."""
    dl = min(0., _finger_dy()['little_spread'])
    # The seat path is cut afterwards, so this block may overlap the thumb land.
    # Its inner edge leaves 4 mm beside the saddle to bring the cable tie up.
    root = _slab([(-26.4, -1.5), (-11., -1.5), (-11., 7.), (-13.5, 14.), (-15.2, 21.),
                  (-18.8, 21.), (-27., 8.)], -6., RIB_TOP, 1.5)
    # Keep the baseline outer edge (-18.6, 31)->(-37, 50) so loom_thumb_cmc clears
    # through full 85 deg thumb_opposition while still embedding into the index pad.
    brace = _slab([(-18.6, 31.), (-15.4, 38.), (-25.5, 50.), (-37., 50.)], -6.4, -2.4, 1.2)
    ulnar = _loft((-1.5, 6.5, 15., 2.5, 24.5, -3.), (14., 6., 14., 2.5, 32., -3.5),
                  (37. + dl, 9., 6.8, 2.5, 38.6, -7.9 - .25 * dl), ruled=False)
    dg = _g4_dy()
    tie = _slab([(23., 28. + dg), (37., 28. + dg), (37., 33.6 + dg), (23., 33.6 + dg)], FLOOR[0], -4., 1.5)
    return [root, brace, ulnar, tie]


def _distal_beam() -> cq.Shape:
    """Joins the four pads into one transverse member below the looms' exit."""
    row = []
    for joint in FINGER_BASES[:3]:
        f = seat_frame(joint)
        row.append([(f @ (stack.SEAT_BACK, y, 0, 1.))[:2] for y in (TAB[0] + .4, TAB[1] - .4)])
    back = [tuple(p[0]) for p in row]
    front = [tuple(p[1]) for p in row]
    return _slab([*back, *front[::-1]], -6.6, -2.4, .8)


def _little_tie() -> cq.Shape:
    """Low bar from the ring pad to the little pad, distal of the loom drop."""
    dy = _finger_dy()
    dr = min(0., dy['ring_spread'])
    dl = min(0., dy['little_spread'])
    if dl < 0.:
        # Keep the 8.0 x 3.6 mm little-finger loom plug bay open between board_4 and this bar.
        return _slab([(18., 49. + dr + 1.4), (29.5, 43.5 + dl + 1.2),
                      (29.8, 46.8 + dl + .6), (22.5, 54. + dr)], -9.4, -4.8)
    return _slab([(18., 49.), (29.5, 43.5), (29.8, 46.8), (22.5, 54.)], -9.4, -4.8)


def _towers() -> list[cq.Shape]:
    out = [cq.Solid.makeCone(4.2, 3., 3., (x, y, -3.)).fuse(
        _cyl(x, y, 0., BOARD_Z - INSULATOR, 3.)) for x, y in BOARD_XY]
    for i, (x, y) in enumerate(guard_xy()):
        z0 = (-3., -3., -6.4, FLOOR[0])[i]
        foot = min(3.4, GUARD_LAND - z0)
        out.append(_cyl(x, y, z0, GUARD_LAND, 2.9).fuse(
            cq.Solid.makeCone(3.9, 2.9, foot, (x, y, z0))))
    return out


def _saddle() -> cq.Shape:
    """Cable rest just past the crease."""
    return _slab(_rect(BOARD_X, 2., 20., 6.), FLOOR[0], SADDLE_Z, 1.)


def _tie_slot() -> cq.Shape:
    """Tie passage below the cable rest, 52 degree roof, no support inside.

    Cut last. The centre rib also crosses here.
    """
    width, height, z = TIE
    y0, y1, shoulder = 2.5 - width/2, 2.5 + width/2, z + height
    apex = shoulder + 1.28*width/2
    outline = [(y0, z), (y1, z), (y1, shoulder), (2.5, apex), (y0, shoulder)]
    x = BOARD_X - 11.
    return cq.Solid.extrudeLinear(
        cq.Wire.makePolygon([(x, y, h) for y, h in outline], close=True), [], (22., 0, 0))


def _cuff_stops() -> list[cq.Shape]:
    clip = _wrist_tube(-1.5, 8., CUFF_PAD)
    return [_slab(_rect(x, y + .3, 7., 8.6), CUFF_LAND, -7., 2.2).intersect(clip)
            for x, y in CUFF_XY]


def _coves() -> list[cq.Shape]:
    """45 degree feet where a rib faces a loom bay. Prints without support."""
    z, c, out = FLOOR[1], 1.2, []
    sy = slot_y()
    for u, side in ((-18.2, 1), (-1.5, -1), (1.5, 1), (18.2, -1)):
        x = BOARD_X + u
        foot = [(x - side*.4, z - .4), (x + side*c, z - .4), (x + side*c, z),
                (x, z + c), (x - side*.4, z + c)]
        out.append(cq.Solid.extrudeLinear(
            cq.Wire.makePolygon([(u, -1., v) for u, v in foot], close=True),
            [], (0, sy - .4, 0)))
    return out


def _board_air() -> cq.Shape:
    """Tracks run under the board. Only the four washers may come near it."""
    return cq.Solid.makeBox(47.2, 31.2, 6., (BOARD_X - 23.6, 8.4, BOARD_Z - INSULATOR))


def _thumb_air() -> cq.Shape:
    """Radial underside relief for the CMC motor at full opposition."""
    return _slab([(-30., 26.), (-19., 26.), (-13.5, 32.), (-13.5, 47.), (-30., 47.)],
                 -14., -8.2)


def _frame(points: list[Fixing]) -> cq.Shape:
    pads = [_pad(j) for j in BASES]
    body = _wrist().fuse(_floor(), *_ribs(), *_coves(), *_gussets(), _distal_beam(), _little_tie(),
                         *_towers(), _saddle(), *_cuff_stops(), *pads).clean()
    tools = [*_wrist_cuts(), *(t for j in BASES for t in _module_tools(j)),
             *(f.locate(_insert(f.kind)[1]) for f in points), _board_air(), _thumb_air(), _tie_slot()]
    # One at a time: overlapping tools in a single OCC cut drop the main body.
    for tool in tools:
        body = body.cut(tool)
    return body.clean()


def _guard() -> cq.Shape:
    """Flush dorsal plate. Closes the tray into a box and carries the covers."""
    dy = _finger_dy()
    di = min(0., dy['index_spread'])
    dm = min(0., dy['middle_spread'])
    dr = min(0., dy['ring_spread'])
    dl = min(0., dy['little_spread'])
    dg = _g4_dy()
    gxy = guard_xy()
    outline = [(-24.6, .4), (24.8, .4), (29.8, 7.), (33.4, 30. + dg), (31., 36. + dg),
               (25., 45.5 + dr), (6., 52.5 + dm), (-18., 52.5 + di), (-31., 47. + di), (-31., 41.),
               (-20.4, 33.), (-20.4, 13.), (-24.8, 7.)]
    plate = _slab(outline, GUARD_Z, GUARD_Z + GUARD_T, 2.4)
    plate = plate.fillet(.5, cq.Workplane(obj=plate).faces('>Z').edges().vals())
    plate = plate.fuse(*[_cyl(x, y, GUARD_LAND, GUARD_Z, 2.9) for x, y in gxy])
    top = GUARD_Z + GUARD_T
    sinks = [_cyl(x, y, 0., 20., 1.2).fuse(cq.Solid.makeCone(1.2, 2., .8, (x, y, top - .8)))
             for x, y in gxy]
    tail = place(stack.axial(-20., 0., 8.6), drive_frame(THUMB))
    for tool in (*sinks, tail):
        plate = plate.cut(tool)
    return plate.clean()


# --- parts ------------------------------------------------------------------

def _part(name, shape, material, process, color=GRAPHITE, **meta) -> Part:
    return Part(name, 'palm', shape, material, process, color, 'palm', meta)


def build() -> list[Part]:
    """Neutral world parts, one record per printed, machined or bought item."""
    points = fixings()
    parts = [
        _part('palm_frame', _frame(points), 'PETG', 'print', print_face='-Z',
              role='One-piece tray, wrist, cable saddle and five seat lands'),
        _part('palm_guard', _guard(), 'PETG', 'print', print_face='+Z',
              fasteners='4 x M2x6 countersunk from dorsal'),
    ]
    for i, (x, y) in enumerate(BOARD_XY, 1):
        washer = _cyl(x, y, BOARD_Z - INSULATOR, BOARD_Z, 2.5).cut(_cyl(x, y, 0., 9., 1.2))
        parts.append(_part(f'palm_board_insulator_{i}', washer, 'PET sheet', 'machine'))
    for joint in BASES:
        parts.append(_part(f'palm_{joint}_seat', place(seat(), seat_frame(joint)),
                           '7075-T6 aluminium', 'machine', joint=joint,
                           fasteners='4 x M1.6x4 into the motor, 2 x M2x6 into the frame'))
        frame = drive_frame(joint)
        parts += [_part(f'{joint}_ear_screw_{i}', place(s, frame), 'Stainless steel', 'buy',
                        BLACK, joint=joint, sku='SNZCXS-M1.6-4', manufacturer='NBK')
                  for i, s in enumerate(stack.ear_screws(), 1)]
    for f in points:
        m3 = f.kind == 'M3'
        parts.append(_part(f'palm_{f.name}_insert', f.locate(_insert(f.kind)[0]), 'Brass',
                           'buy', BRASS, sku='RX-M3x5,7' if m3 else 'RX-M2x4',
                           manufacturer='ruthex', role='Heat-set insert, knurl omitted'))
        if f.length:
            screw = _screw(f.length, f.head).translate((0, 0, f.grip))
            sku = {'flat': 'ISO 14581 M2x6', 'cuff': 'SSHS-M2-6-SD',
                   'low': f'SLH-M2-{int(f.length)}'}[f.head]
            parts.append(_part(f'palm_{f.name}_screw', f.locate(screw), 'Steel', 'buy',
                               BLACK, sku=sku, grip_mm=round(f.grip, 3)))
    return parts
