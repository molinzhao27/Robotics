"""HAND20 Slim thumb, from the opposition rotor to the soft fingertip.

Three one-piece metal links, one metal blade and one short printed end core.
Every link starts as the shared Slim root and ends as the shared Slim seat.
Shapes are drawn in the proximal *drive* frame (+X output, +Y down the link)
and follow the Slim frames, so moved datums need no edits here. The palm owns
the opposition seat and its ear screws. See docs/thumb.md.
"""
from __future__ import annotations

from collections.abc import Sequence
from functools import lru_cache

import cadquery as cq
import numpy as np

from handcad.core import place
from slim.architecture import stack
from slim.profile import CONFIG, Part, drive_frame, joints, lengths, thumb_seat_lift

GROUP = 'thumb'
GRAPHITE, STEEL, WHITE = '#23282B', '#8D9395', '#F1F0EC'
METAL, STRONG, PRINT = '7075-T6 aluminium', '17-4PH H900 stainless steel', 'PETG'
FRONT, NECK = stack.FRONT, stack.NECK_BACK
# Contract s0.2: a child stays outside these radii about its own drive axis.
EAR_X, EAR_R, CAN_R = 2.65, 12.0, 8.5
# Web end short of the next axis. Driver lanes are cut 0.6 clear of a Ø3 shaft.
NEXT = 8.60
# Contract s0.2 keeps this open around the opposition axis, beyond radius 11.6.
PALM_X = -1.6
# The 1.25 thick neck carries every side load, so width follows the lever arm.
WIDTH = {'thumb_opposition': 14.0, 'thumb_cmc': 14.0, 'thumb_mcp': 13.0, 'thumb_ip': 11.0}
# Only the base link may stand past the output plane. It starts beyond the drivers.
DOUBLER = 1.8
_PARENT = {j.name: j.parent for j in joints()}
Point = tuple[float, float]


def _box(x0, x1, y0, y1, z0, z1) -> cq.Shape:
    return cq.Solid.makeBox(x1 - x0, y1 - y0, z1 - z0, (x0, y0, z0))


def _section(y: float, x: Point, z: Point, r: float) -> cq.Wire:
    """Rounded rectangle across the link at one Y station."""
    w = cq.Wire.makePolygon([(x[0], y, z[0]), (x[1], y, z[0]),
                             (x[1], y, z[1]), (x[0], y, z[1])], close=True)
    return w.fillet2D(r, w.Vertices()) if r else w


def _loft(*sections) -> cq.Shape:
    """Ruled on purpose. A smooth loft bulges past the shared output plane."""
    return cq.Solid.makeLoft([_section(*s) for s in sections], ruled=True)


def _hull(points: Sequence[Point]) -> list[Point]:
    pts = sorted({(round(a, 6), round(b, 6)) for a, b in points})

    def half(seq):
        out = []
        for p in seq:
            while len(out) > 1 and ((out[-1][0] - out[-2][0]) * (p[1] - out[-2][1])
                                    - (out[-1][1] - out[-2][1]) * (p[0] - out[-2][0])) <= 0:
                out.pop()
            out.append(p)
        return out[:-1]
    return half(pts) + half(pts[::-1])


def _own_relief() -> list[cq.Shape]:
    """Swept clearance to the motor this link turns on."""
    return [stack.axial(EAR_X, NECK, CAN_R), stack.axial(-14., EAR_X, EAR_R)]


def _to(joint: str, target: str) -> np.ndarray:
    return np.linalg.inv(drive_frame(joint)) @ drive_frame(target)


def _carrier_root(joint: str) -> cq.Shape:
    if joint != 'thumb_cmc':
        return stack.root(9.2, WIDTH[joint])
    # Keep the factory output screw pattern and seat, clock only the neck.
    half = WIDTH[joint] / 2.
    neck = place(_box(stack.NECK_BACK, FRONT, 0., 9.2, -half, half), thumb_seat_lift())
    neck = neck.cut(*stack.root_tools().Solids())
    return stack.root().fuse(neck).clean()


def _finish(joint: str, target: str, *bodies: cq.Shape) -> cq.Shape:
    """Cut both motor clearances, then add the exact shared interfaces."""
    T = _to(joint, target)
    body = bodies[0].fuse(*bodies[1:]).cut(*_own_relief())
    # The motor enters from its output side, screws and driver from the rear.
    rear = [stack.axial(-14., stack.SEAT_BACK, 2.1, y, z) for y, z in stack.EAR_YZ]
    ears = _box(stack.SEAT_FRONT, 30., -8.45, 8.45, -8.45, 8.45)
    holes = [stack.axial(-14., 30., stack.BORE_R), *stack.seat_tools().Solids(), ears, *rear]
    body = body.cut(*(place(t, T) for t in holes))
    return (body.fuse(_carrier_root(joint), place(stack.seat(), T)).clean())


def _opposition() -> cq.Shape:
    """Corner knee. The CMC motor lies across the root, axis on local +Z."""
    joint, target = 'thumb_opposition', 'thumb_cmc'
    T = _to(joint, target)
    x, y, z = T[:3, 3]
    flat, half = stack.I['seat_flat'], WIDTH[joint] / 2
    s0, s1, top = stack.SEAT_BACK + z, stack.SEAT_FRONT + z, FRONT + DOUBLER
    near, edge = x - flat + .8, x + flat - 2.4
    # Broad across the rotor, then turning a quarter into the seat plate.
    knee = _loft((5.9, (EAR_X, top), (-half, half), .8),
                 (9.4, (EAR_X, top), (-half, half), 1.2),
                 (12.3, (max(near, EAR_X), max(edge - 1.8, top)), (s0 - 3.4, s1 + 3.4), 1.2),
                 (y - NEXT, (near, edge), (s0 - 1.6, s1 + 1.6), 1.0))
    tab = _box(near, edge, y - NEXT - .5, y - flat + .5, s0, s1)
    # The doubler starts as close to the two far screws as their drivers allow.
    knee = knee.cut(*stack.root_tools().Solids(), *(stack.axial(FRONT, top + 1., 1.7, *yz) for yz in stack.ROTOR_YZ))
    return _finish(joint, target, knee, tab)


def _cmc() -> cq.Shape:
    """Canted, re-clocked single-piece web. Construct in its own frame and rejoin the fixed root."""
    joint, target = 'thumb_cmc', 'thumb_mcp'
    R = thumb_seat_lift()
    T = R.T @ _to(joint, target)
    y1 = T[1, 3] - NEXT
    half = WIDTH[joint] / 2
    cheek = _box(4.6, FRONT, 6.6, y1, -half, half)
    # Leave the exact machined seat intact. Pull the adjacent web inboard
    # on the trailing side to clear the four flexible leads at high CMC flexion.
    inset = CONFIG['digits']['thumb']['wire_web_setback_mm']
    edge = [(T @ (u + (inset if u < 0. else 0.), 0., w, 1))[[0, 2]]
            for u in (stack.SEAT_BACK, stack.SEAT_FRONT)
            for w in (-8., CONFIG['digits']['thumb']['web_edge_mm'])]
    plan = _hull([(FRONT, half), (FRONT, -half), (5., half), (5., -half), *map(tuple, edge)])
    # XZ workplane faces -Y, its local axes are world X and Z.
    web = (cq.Workplane('XZ', origin=(0, y1, 0)).polyline(plan).close()
           .extrude(y1 - 12.).val())
    body = cheek.fuse(web).clean()
    body = body.intersect(cq.Workplane('XZ', origin=(0, 40, 0)).polyline(plan).close()
                          .extrude(50.).edges('|Y').fillet(1.).val())
    # The seat edge sits inside the web. Fill the 0.3 between web and flat.
    lip = place(_box(stack.SEAT_BACK, stack.SEAT_FRONT, -stack.I['seat_flat'] - .6,
                     -stack.I['seat_flat'] + .5, -6.4, 6.4), T)
    return _finish(joint, target, place(body, R), place(lip, R))


def _mcp() -> cq.Shape:
    """Parallel S web. The outside falls inward straight after the rotor."""
    joint, target = 'thumb_mcp', 'thumb_ip'
    span = _to(joint, target)[1, 3]
    y1, s0, s1 = span - NEXT, stack.SEAT_BACK, stack.SEAT_FRONT
    flat = span - stack.I['seat_flat']
    plan = (cq.Workplane('XY', origin=(0, 0, -6)).moveTo(4.6, 6.6).lineTo(FRONT, 6.6)
            .lineTo(FRONT, 11.8)
            .bezier([(FRONT, 16.4), (6.4, y1), (s1 + 1.2, y1)], includeCurrent=True)
            .lineTo(s1, y1).lineTo(s1, flat + .5).lineTo(s0, flat + .5).lineTo(s0, 12.)
            .lineTo(4.6, 12.).close().extrude(12.).val())
    half = WIDTH[joint] / 2
    taper = _loft((4.9, (-13., 13.), (-half, half), .6), (9.2, (-13., 13.), (-half, half), .6),
                  (flat + .6, (-13., 13.), (-5., 5.), .6))
    return _finish(joint, target, plan.intersect(taper))


# Blade and end core, thumb_ip frame. The blade is the hard spine of the tip.
_BLADE_X, _BLADE_Z, _BLADE_END = (-4.3, 5.1), (-2.4, .8), 19.6
_CORE_X, _CORE_Z, _CORE_Y0 = (-5.8, 6.6), (-4.4, 4.0), 12.9
_SCREWS, _SCREW_L, _HEAD_SEAT = ((-2.4, 17.0), (3.2, 17.0)), 5., 2.60
# Printed slot around the blade, PETG at +-0.20. The roof is the clamped datum.
_SIDE, _BELOW, _SLOT_END, _LEAD = .20, .40, 20.0, .40
_BUTTONS = ((-2.9, 16.9), (3.7, 16.9))
_SOLE, _CREST = -6.6, FRONT + .60


def _heel(gap=0.) -> cq.Shape:
    """Drops from the rotor cheek to the blade before the core mouth."""
    half, out = WIDTH['thumb_ip'] / 2 + gap, FRONT + gap / 10
    flat = _BLADE_Z[0] - gap, _BLADE_Z[1] + gap
    return _loft((6.6 - gap, (4.6 - gap, out), (-half, half), 1.),
                 (9.2, (4.4 - gap, out), (-half, half), 1.),
                 (12.8, (.6 - gap, 5.0 + gap), flat, .5))


def _blade() -> cq.Shape:
    blade = _loft((12.1, _BLADE_X, _BLADE_Z, .5), (_BLADE_END, _BLADE_X, _BLADE_Z, .5))
    taps = [cq.Solid.makeCylinder(1., 6., (x, y, -3.)) for x, y in _SCREWS]
    body = _heel().fuse(blade).cut(*_own_relief(), *taps)
    return body.fuse(stack.root(9.2, WIDTH['thumb_ip'])).clean()


def _drop(x: float, y: float, z0: float, z1: float, r: float) -> cq.Shape:
    """Hole along Z with a 45 degree roof toward +Y, the build direction."""
    k = r / 2 ** .5
    return (cq.Workplane('XY', origin=(x, y, z0)).moveTo(-k, k).threePointArc((0, -r), (k, k))
            .lineTo(0, 2 * k).close().extrude(z1 - z0).val())


def _nose(y0, end, x: Point, z: Point, r: float, grow=0.) -> cq.Shape:
    """Rounded bullet used for the hard core and, enlarged, the soft pad."""
    a, b = x[0] - grow, x[1] + grow
    m, turn = (a + b) / 2, end - 6.
    plan = (cq.Workplane('XY', origin=(0, 0, z[0])).moveTo(a, y0).lineTo(b, y0).lineTo(b, turn)
            .bezier([(b, end - 1.6), (m + 3.2, end), (m, end)], includeCurrent=True)
            .bezier([(m - 3.2, end), (a, end - 1.6), (a, turn)], includeCurrent=True).close())
    return plan.extrude(z[1] - z[0]).edges('#Z').fillet(r).val()


def _core(end: float) -> cq.Shape:
    """Short printed end, slid over the blade and clamped by two top screws.

    Printed standing on its flat mouth, so the slot walls are vertical and the
    nose closes over itself. Every wall is at least two 0.42 beads.
    """
    from slim.tipshape import thumb_core_form
    body = thumb_core_form(_CORE_Y0 - 3., end)
    x = _BLADE_X[0] - _SIDE, _BLADE_X[1] + _SIDE
    z = _BLADE_Z[0] - _BELOW, _BLADE_Z[1]
    # Lead-in clears first layer squash and the root of the heel flare.
    wide = [(a - _LEAD, b + _LEAD) for a, b in (x, z)]
    cuts = [_box(-20., 20., 0., _CORE_Y0, -20., 20.), _box(*x, 0., _SLOT_END, *z),
            _loft((_CORE_Y0, *wide, 0.), (_CORE_Y0 + _LEAD, x, z, 0.))]
    for x, y in _SCREWS:
        cuts += [_drop(x, y, 0., 6., 1.25), _drop(x, y, _HEAD_SEAT, 6., 2.15)]
    for x, y in _BUTTONS:
        cuts += [_drop(x, y, -5., -2., 1.2), _drop(x, y, -3.25, -2., 1.75)]
    return body.cut(*cuts).clean().Solids()[0]


def _pad(end: float, core: cq.Shape) -> cq.Shape:
    """Cast sole, soft nose and +X cheek. The crest stands over the screws."""
    y0, back, flank = 9.6, _CORE_Y0 + .3, _CORE_X[1] + 2.4
    left = _CORE_X[0] - 1.2
    mid, turn = (left + flank) / 2, end - 6.
    # One outline from crest to nose, so the grip side has no seam or step.
    body = (cq.Workplane('XY', origin=(0, 0, _SOLE)).moveTo(FRONT - 2.4, y0)
            .lineTo(_CREST - .5, y0).radiusArc((_CREST, y0 + .5), -.5)
            .bezier([(_CREST, y0 + .5), (_CREST, 14.2), (flank, 15.2), (flank, turn)])
            .bezier([(flank, turn), (flank, end - 1.6), (mid + 3.4, end), (mid, end)])
            .bezier([(mid, end), (mid - 3.4, end), (left, end - 1.6), (left, turn)])
            .lineTo(left, back).lineTo(5.0, back).close()
            .extrude(_CORE_Z[1] - .8 - _SOLE))
    body = body.faces('<Z').edges().fillet(1.6).faces('>Z').edges().fillet(.8).val()
    from slim.tipshape import thumb_core_form, thumb_pad_sculpt
    hard = [thumb_core_form(_CORE_Y0 - 6., end - 3.), _heel(.15)]
    # Leave the back open so the screws and the nail side stay hard.
    hard.append(_box(-20., _CORE_X[1] - .8, 0., end - 5., _SOLE + 2.2, 20.))
    body = body.cut(*hard)
    top = _BLADE_Z[0] - .25
    for x, y in _BUTTONS:
        stud = (cq.Workplane('XZ').polyline([(0, -4.9), (1.1, -4.9), (1.1, -3.15), (1.5, -3.15),
                                            (1.5, -2.95), (1.0, top), (0, top)])
                .close().revolve(360, (0, 0), (0, 1)).val())
        body = body.fuse(stud.translate((x, y, 0)))
    return thumb_pad_sculpt(body.clean(), end, end - 3.)


@lru_cache(maxsize=1)
def _low_head() -> cq.Shape:
    """M2 x 5 low head, Ø3.8 x 1.3 largest envelope, seat at Z=0, tip down."""
    return (cq.Workplane('XY').circle(1.).extrude(-_SCREW_L)
            .union(cq.Workplane('XY').circle(1.9).extrude(1.3))
            .cut(cq.Workplane('XY', origin=(0, 0, .5)).polygon(6, 1.5).extrude(1.)).val())


def fasteners() -> list[Part]:
    """Five rotor screws on each of four roots, four ear screws on three seats."""
    out = []
    for joint in WIDTH:
        frame = drive_frame(joint)
        common = {'joint': joint, 'manufacturer': 'NBK', 'thread': 'M1.6x0.35',
                  'drive': 'Hexalobular 4', 'head_diameter_mm': 2.4, 'head_height_mm': .5}
        out += [Part(f'{joint}_rotor_screw_{i}', joint, place(s, frame), 'SUSXM7 stainless steel', 'buy',
                     STEEL, GROUP, {**common, 'sku': 'SNZCXS-M1.6-3', 'mass_g': .05,
                                    'length_mm': 3., 'engagement_mm': 1.90,
                                    'limit_mm': 2.2, 'uncertainty': 'Measure every screw. Never fit 4 or 5 mm.'})
                for i, s in enumerate(stack.rotor_screws(), 1)]
        if joint == 'thumb_opposition':
            continue                          # Fixed seat and its screws belong to the palm
        out += [Part(f'{joint}_ear_screw_{i}', _PARENT[joint], place(s, frame),
                     'SUSXM7 stainless steel', 'buy', STEEL, GROUP, {**common, 'sku': 'SNZCXS-M1.6-4', 'mass_g': .06,
                             'length_mm': 4., 'engagement_mm': 1.5,
                             'uncertainty': 'Confirm thread, stock and torque on sample'})
                for i, s in enumerate(stack.ear_screws(), 1)]
    return out


def terminal() -> list[Part]:
    joint = 'thumb_ip'
    frame, end = drive_frame(joint), lengths('thumb')[2] - CONFIG['interface']['tip_allowance']
    core = _core(end - 3.)
    low = _low_head()
    return [
        Part('thumb_ip_blade', joint, place(_blade(), frame), METAL, 'machine', GRAPHITE, GROUP,
             {'joint': joint, 'thread': '2 x M2x0.4 through the blade'}),
        Part('thumb_ip_tip', joint, place(core, frame), PRINT, 'print', GRAPHITE, GROUP,
             {'joint': joint, 'bed': 'Open end down, nose up. No support, 3 mm brim',
              'print_up_local': [0, 1, 0], 'role': 'Hard end core'}),
        Part('thumb_ip_pad', joint, place(_pad(end, core), frame),
             'Polyurethane elastomer, nominal Shore A 40', 'cast', WHITE, GROUP,
             {'joint': joint, 'role': 'Palmar sole, soft nose and +X flank guard',
              'crest_x_mm': _CREST, 'install': 'Press both buttons into the core, then slide it on the blade',
              'uncertainty': 'Trial hardness, retention and permanent set'}),
        *(Part(f'thumb_ip_tip_screw_{i}', joint, place(low.translate((x, y, _HEAD_SEAT)), frame),
               '1.4567 stainless steel, A2-50', 'buy', STEEL, GROUP,
               {'joint': joint, 'thread': 'M2x0.4', 'length_mm': _SCREW_L, 'engagement_mm': 3.2,
                'head_diameter_mm': 3.8, 'head_height_mm': 1.3, 'drive': '1.3 mm hex',
                'manufacturer': 'Misumi', 'sku': 'CBSST2-5', 'accept_length_mm': [4.8, 5.1],
                'sku_status': 'Nominal candidate, not qualified',
                'source': 'https://uk.misumi-ec.com/pdf/fa/p2_0189.pdf',
                'uncertainty': 'Catalogue gives no head or length tolerance. Measure each screw'})
          for i, (x, y) in enumerate(_SCREWS, 1)),
    ]


def build() -> list[Part]:
    """Moving thumb only. Motors come from slim.drives, the base seat from slim.palm."""
    links = {'thumb_opposition': ('thumb_cmc', _opposition), 'thumb_cmc': ('thumb_mcp', _cmc),
             'thumb_mcp': ('thumb_ip', _mcp)}
    yokes = [Part(f'{joint}_yoke', joint, place(make(), drive_frame(joint)),
                  STRONG if joint == 'thumb_cmc' else METAL, 'machine', GRAPHITE, GROUP,
                  {'joint': joint, 'seat': target, 'finish': 'Warm white. Mask root, seat and bores.'})
             for joint, (target, make) in links.items()]
    return [*yokes, *terminal(), *fasteners()]
