"""Shell stock, seat grips and fasteners shared by the Plate cover (local mm).

Local axes follow the bend drive: +X output, +Y along the bone, +Z dorsal.
Every knuckle surface is an offset of the released stator seat, so a change
to the shared mount moves the cover with it.
"""
from __future__ import annotations

from functools import lru_cache
from math import cos, pi, radians, sin, sqrt

import cadquery as cq
from OCP.Approx import Approx_ParametrizationType
from OCP.BRepOffsetAPI import BRepOffsetAPI_ThruSections

from . import mounts
from .skeleton import CONFIG

WHITE, NAIL_WHITE, GRIP, STEEL, BRASS = "#F0F0ED", "#F8F7F2", "#E6E5E0", "#181B1D", "#B8935A"
PETG, PETG_NAIL, TPU = "PETG, matte white", "PETG, satin warm white", "TPU 95A, soft warm white"
_I = CONFIG["interface"]
FIT = .15           # shell to seat, per side
WALL = 1.2          # three 0.4 perimeters
RUN = 1.0           # visible reveal between neighbouring shells
ARM_SIDE = 8.95     # widest bridge part between hinges on the output side
SHELL_X = (.15 - _I["motor_length"]/2, ARM_SIDE + .35 + WALL)
BARREL = _I["motor_diameter"]/2


@lru_cache(maxsize=1)
def seat_size() -> tuple[float, float, float]:
    """Half height over flats, corner radius and plate X range of the real seat."""
    seat = mounts.seat()
    points, _ = seat.tessellate(.02, .1)
    box = seat.BoundingBox()
    return (max(abs(p.z) for p in points), max(sqrt(p.y**2 + p.z**2) for p in points),
            (box.xmin, box.xmax))


def edge_radius() -> float:
    """Concave shell ends sit here, one constant gap outside the knuckle."""
    return seat_size()[1] + FIT + WALL + RUN


def corner(offset: float) -> tuple[float, float, float]:
    """Flat height, corner radius and corner centre of an offset seat outline."""
    flat, diagonal, _ = seat_size()
    f, m = flat + offset, diagonal + offset
    r = (f * sqrt(2) - m) / (sqrt(2) - 1)
    return f, r, f - r


def axial(y, r, x0=-30., x1=30., z=0.) -> cq.Shape:
    return cq.Solid.makeCylinder(r, x1 - x0, (x0, y, z), (1, 0, 0))


def post(x, y, z0, z1, r) -> cq.Shape:
    return cq.Solid.makeCylinder(r, z1 - z0, (x, y, z0), (0, 0, 1))


def block(x0, x1, y0, y1, z0, z1, radius=0.) -> cq.Shape:
    b = cq.Workplane("XY", origin=((x0 + x1)/2, (y0 + y1)/2, z0)).rect(x1 - x0, y1 - y0).extrude(z1 - z0)
    return (b.edges("|Z").fillet(radius) if radius else b).val()


def profile(points, x0=-20., x1=20.) -> cq.Shape:
    """YZ polygon run across the finger."""
    return cq.Workplane("YZ", origin=(x0, 0, 0)).polyline(points).close().extrude(x1 - x0).val()


def single(shape) -> cq.Shape:
    solids = shape.Solids()
    if len(solids) != 1:
        raise ValueError(f"expected one solid, got volumes {[round(s.Volume(), 2) for s in solids]}")
    return solids[0]


def largest(shape) -> cq.Shape:
    """The main solid. Volumes are only computed when there is a choice."""
    solids = shape.Solids()
    return solids[0] if len(solids) == 1 else max(solids, key=lambda s: s.Volume())


def carve(shape, *tools) -> cq.Shape:
    """Cut one tool at a time and keep the main body. Touching tools upset OCC."""
    for tool in tools:
        for item in (tool.Solids() if isinstance(tool, cq.Compound) else [tool]):
            shape = largest(shape.cut(item))
    return shape


def loft(wires) -> cq.Shape:
    """Smooth loft. Centripetal parameters keep it from ballooning between sections."""
    tool = BRepOffsetAPI_ThruSections(True, False)
    tool.SetParType(Approx_ParametrizationType.Approx_Centripetal)
    for wire in wires:
        tool.AddWire(wire.wrapped)
    tool.Build()
    return single(cq.Shape.cast(tool.Shape()))


def _blend(shape, r, edges):
    try:
        out = shape.fillet(r, edges)
        if out.isValid() and len(out.Solids()) == 1 and .7 < out.Volume() / shape.Volume() < 1.03:
            return single(out)
    except Exception:  # OCC reports an impossible blend in several ways
        pass
    return None


def soften(shape, r=.4, minimum=.6) -> cq.Shape:
    """Roll exposed edges. Where a short edge cannot take the blend, skip only that edge."""
    shape = single(shape)
    edges = sorted(shape.Edges(), key=lambda e: -e.Length())
    if out := _blend(shape, r, edges):
        return out
    total, keep, best = sum(e.Length() for e in edges), [], None
    queue = [edges[:len(edges)//2], edges[len(edges)//2:]]
    while queue:
        group = queue.pop(0)
        if out := _blend(shape, r, keep + group):
            keep, best = keep + group, out
        elif len(group) > 2 and sum(e.Length() for e in group) > .07*total:
            half = len(group)//2
            queue[:0] = [group[:half], group[half:]]
    if best is None or sum(e.Length() for e in keep) < minimum*total:
        if r > .25:
            return soften(shape, r - .1, minimum)
        raise ValueError("too few edges accept a blend")
    return best


def sleeve(span, floor, inset, start, blend, width=SHELL_X) -> cq.Shape:
    """Closed oblong stock, straight from hinge to hinge, with a round far knuckle.

    inset 0 is the outer skin. Dorsal height follows the seat, floor is the
    outer palmar level. Both long edges carry one generous continuous blend.
    """
    f, r, c = corner(FIT + WALL - inset)
    lo, hi = width[0] + inset, width[1] - inset
    base = floor + inset
    side = (cq.Workplane("YZ", origin=(lo, 0, 0)).moveTo(start, base).lineTo(start, f).lineTo(span + c, f)
            .threePointArc((span + c + r*sin(pi/4), c + r*cos(pi/4)), (span + c + r, c))
            .lineTo(span + c + r, base).close().extrude(hi - lo).val())
    rails = [e for e in side.Edges() if e.BoundingBox().xlen < .01 and
             (e.Center().z > c + .1 or e.Center().z < base + .01)]
    return single(side.fillet(blend - inset, rails))


def lips(span, sign=1) -> list[cq.Shape]:
    """Two ribs either side of the seat plate. They carry all axial load."""
    flat, _, (x0, x1) = seat_size()
    z0, z1 = flat - .85, flat + FIT + .5
    z = (z0, z1) if sign > 0 else (-z1, -z0)
    return [block(a, b, span - 3.6, span + 3.6, *z)
            for a, b in ((x0 - FIT - 1.2, x0 - FIT), (x1 + FIT, x1 + FIT + 1.2))]


# --- purchased fasteners -------------------------------------------------

@lru_cache(maxsize=8)
def screw(length: float) -> cq.Shape:
    """Low head M2 envelope, underhead at z=0, thread toward -Z."""
    blank = (cq.Workplane("XZ").polyline([(0, -length), (.8, -length), (1., .2 - length), (1., 0),
                                          (1.9, 0), (1.9, 1.), (1.65, 1.2), (0, 1.2)])
             .close().revolve(360, (0, 0), (0, 1)).val())
    key = cq.Workplane("XY", origin=(0, 0, .45)).polygon(6, 2*1.3/sqrt(3)).extrude(1.).val()
    return single(blank.cut(key))


@lru_cache(maxsize=1)
def insert() -> cq.Shape:
    """M2 x 4 heat-set insert, OD 3.2 installed. Open face at z=0, body toward -Z."""
    return single(post(0, 0, -4, 0, 1.6).cut(post(0, 0, -5, 1, 1.)))


def insert_pocket() -> cq.Shape:
    """Hot-set bore plus melt relief below the insert."""
    return post(0, 0, -4., .1, 1.6).fuse(post(0, 0, -5.2, -3.9, 1.25))


def flip(shape: cq.Shape) -> cq.Shape:
    """Turn a dorsal fastener so its head faces the palm."""
    return shape.rotate((0, 0, 0), (1, 0, 0), 180)
