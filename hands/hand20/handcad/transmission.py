"""J1506 face coupling, drive-local millimetres. See docs/mechanics/transmission.md."""
from __future__ import annotations

from math import cos, pi, radians, sin

import cadquery as cq

from .core import Part, place
from .skeleton import CONFIG, JOINTS, drive_frame

_INTERFACE = CONFIG['interface']
ROTOR_X, ARM_X = _INTERFACE['adapter_x']
THICKNESS = ARM_X - ROTOR_X
SEAT_X = _INTERFACE['arm_x'][1]
LENGTH = 5.0
HEAD_HEIGHT = 0.50
HEAD_OD = 2.40
ADAPTER_OD = _INTERFACE['boss_diameter']
RELIEF = 4.60
CLEARANCE = _INTERFACE['clearance_diameter']
PCD = _INTERFACE['output_pcd']
SKU = 'SNZCXS-M1.6-5'

# Looking down -X. Clockwise from the vacant +Z station.
HOLES = tuple((PCD * cos(radians(a)) / 2, PCD * sin(radians(a)) / 2)
              for a in sorted(_INTERFACE['output_angles'], key=lambda a: (90 - a) % 360))


def adapter() -> cq.Shape:
    """Turned ring with flat seats on both faces and deburred through holes."""
    blank = (cq.Workplane('YZ', origin=(ROTOR_X, 0, 0))
             .circle(ADAPTER_OD / 2).circle(RELIEF / 2).extrude(THICKNESS)
             .edges('%CIRCLE').chamfer(0.08))
    drill = (cq.Workplane('YZ', origin=(ROTOR_X - 0.1, 0, 0))
             .pushPoints(HOLES).circle(CLEARANCE / 2).extrude(THICKNESS + 0.2))
    return (blank.cut(drill).edges('%CIRCLE')
            .filter(lambda e: abs(e.radius() - CLEARANCE / 2) < 1e-6)
            .chamfer(0.04).val().Solids()[0])


def _socket() -> cq.Shape:
    """Six pairs of tangent arcs approximate the no. 4 drive, not gauge geometry."""
    # Tip radius .66 allows for a nominal 1.28 across-points tool.
    a, r, valley = 0.55, 0.11, 0.465
    k = valley - r
    b = (a*a - k*k) / (2 * (a*cos(pi / 6) - k))
    # External tangency between consecutive arc circles at 0 and 30 degrees.
    t = r / (r + b - valley)
    u = a*(1 - t) + t*b*cos(pi / 6)
    v = t*b*sin(pi / 6)

    def rotate(y, z, angle):
        return y*cos(angle) - z*sin(angle), y*sin(angle) + z*cos(angle)

    socket = cq.Workplane('YZ', origin=(SEAT_X + HEAD_HEIGHT - 0.30, 0, 0)).moveTo(u, -v)
    for i in range(6):
        angle = i*pi / 3
        socket = (socket.threePointArc(rotate(a+r, 0, angle), rotate(u, v, angle))
                  .threePointArc(rotate(valley, 0, angle + pi/6), rotate(u, -v, angle + pi/3)))
    return socket.close().extrude(0.4).val()


def screw() -> cq.Shape:
    """As-seated screw on local X, major thread envelope with a tip lead."""
    tip = SEAT_X - LENGTH
    top = SEAT_X + HEAD_HEIGHT
    radius = HEAD_OD / 2
    body = (cq.Workplane('XY').polyline([
        (tip, 0), (tip, 0.65), (tip + 0.15, 0.8), (SEAT_X, 0.8),
        (SEAT_X, radius), (top - 0.05, radius), (top, radius - 0.05), (top, 0),
    ]).close().revolve(360, (0, 0), (1, 0)).val())
    return body.cut(_socket()).Solids()[0]


def build() -> list[Part]:
    """Twenty identical 1:1 couplings, each carried by its own moving link."""
    ring = adapter()
    fastener = screw()
    parts = []
    for joint in JOINTS:
        frame = drive_frame(joint)
        parts.append(Part(
            f'{joint}_rotor_adapter', joint, place(ring, frame),
            '7075-T6 aluminium', 'machine', '#B8935A', 'transmission',
            {'joint': joint, 'sku': 'H20-TR01-A', 'ratio': 1,
             'finish': 'Bronze anodize on OD, mask clamping faces',
             'drawing': 'engineering/transmission/H20-TR01-A.pdf',
             'uncertainty': 'Confirm output register, contact land and runout on sample'},
        ))
        for index, (y, z) in enumerate(HOLES, start=1):
            parts.append(Part(
                f'{joint}_rotor_screw_{index}', joint, place(fastener.translate((0, y, z)), frame),
                'SUSXM7 stainless steel', 'buy', '#23282B', 'transmission',
                {'joint': joint, 'sku': SKU, 'manufacturer': 'NBK', 'mass_g': 0.07,
                 'thread': 'M1.6x0.35', 'length_mm': LENGTH, 'drive': 'Hexalobular 4',
                 'head_diameter_mm': HEAD_OD, 'head_height_mm': HEAD_HEIGHT,
                 'finish': 'Stock stainless, proposed black head top only after purchase',
                 'penetration_mm': round(LENGTH - (SEAT_X - ROTOR_X), 3),
                 'uncertainty': 'Major envelope, approximate socket. Verify depth, preload and slip'},
            ))
    return parts
