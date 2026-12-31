"""Slim Plate palm covers: crowned dorsal shield, palmar panel and grip (world mm).

Both rigid pieces are held by fasteners and hooks, never by tape.
- `plate_shield` is a flat-backed crowned plate seated on `palm_guard`. Four
  M2x8 countersunk screws pass through both into the existing frame inserts.
  They replace the guard's M2x6 screws while this cover is fitted, see
  `replacements()`. The bare mechanism keeps M2x6.
- `plate_palm` hooks two lips over the free distal edge of the palm floor, then
  the two unchanged cuff screws clamp its tabs on the frame's cuff lands.
- `plate_palm_grip` is trapped by its own flange between panel and floor.
"""
from __future__ import annotations

from functools import lru_cache
from math import cos, exp, pi, radians, sin

import cadquery as cq
import numpy as np
from OCP.BRep import BRep_Tool
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeFace
from OCP.BRepPrimAPI import BRepPrimAPI_MakePrism
from OCP.TColStd import TColStd_Array1OfInteger, TColStd_Array1OfReal
from OCP.gp import gp_Vec
from scipy.interpolate import PchipInterpolator

from slim import palm
from slim.profile import FINGERS, Part, drive_frame

from .mechanical_shell import GRIP, PETG, TPU, WHITE, blend, box, carve, post, single

# --- dorsal shield ----------------------------------------------------------
GUARD_TOP = palm.GUARD_Z + palm.GUARD_T     # 10.20, the seat for the whole flat back
SHIELD_SEAT = 2.0                           # plate thickness under each screw eye
EYE_Z = GUARD_TOP + SHIELD_SEAT             # 12.20, rim of the four countersinks
SHIELD_SCREW = 8.0                          # M2x8, same thread depth as M2x6 on the bare guard
SHIELD_SKU = "ISO 14581 M2x8"
SPREAD_CLEAR = 9.6                          # scallop radius about each spread axis
HUB = {f: tuple(map(float, drive_frame(f"{f}_spread")[:2, 3])) for f in FINGERS}    # spread axes in plan
KNUCKLE_Y = HUB["middle"][1] - 26.76        # the crown eases up from here
REST_Y = 0.35                               # both covers start this far past the wrist ring

# --- palmar panel -----------------------------------------------------------
PALM_WALL = 1.5
FLOOR_BOT, FLOOR_TOP = palm.FLOOR           # -10.50, -8.30
LAND_GAP = 0.05                             # panel lands to the floor underside
PANEL_TOP = FLOOR_BOT - LAND_GAP
LIP_GAP, LIP_T, LIP_REACH = 0.15, 1.5, 1.8  # lip over the floor top
HOOK_WALL, HOOK_GAP = 1.5, 0.20
HOOK_X = ((-8.4, -2.8), (5.4, 10.0))       # either side of the centre rib, clear of the looms
HOOK_SLIDE = LIP_REACH + 0.25               # travel toward the wrist when fitting
PANEL_END = palm.SLOT_Y + HOOK_GAP + HOOK_WALL
PRINT_FLAT = (0.45, 0.65)                   # trimmed off the rolled distal edge for the print foot, thumb and little side
TAB_T = palm.CUFF_PAD                       # 1.60 grip of the existing M2x6 cuff screw
HEAD_Z = palm.CUFF_LAND - TAB_T             # -14.50, under the cuff screw heads
HEAD_BORE = 2.05                            # Ø3.2 head and its driver
LANDS = ((-11.0, 13.0), (-8.5, 31.0), (3.0, 22.0), (5.4, 8.5))
PAD = (14.9, 21.4, 7.4, 10.0, -4.0)         # grip oval: x, y, half width, half length, tilt
PAD_FLANGE, PAD_FIT, PAD_PROUD = 1.6, 0.20, 0.30
# Ulnar edge of the panel past the grip, as (x, distance below PANEL_END, inset direction). It falls away toward the
# little finger so the ring and little finger looms can drop past it.
SHOULDER = ((24.75, 10.75, 0.9, 0.45), (16.8, 3.55, 0.6, 0.8), (10.9, -PRINT_FLAT[1], 0.5, 1.0))
RELIEF = 0.6                                # hidden step under the ring finger loom, X from RELIEF_X
RELIEF_X = 10.8


def _bow(x, y):
    """Transverse and lengthwise camber, easing up toward the knuckles."""
    return -0.00085 * x * x - 0.0007 * (y - 24.0) ** 2 + 0.0024 * max(0.0, y - KNUCKLE_Y) ** 2


@lru_cache(maxsize=1)
def _crown_fit():
    pts = np.array(palm.GUARD_XY)
    a = np.c_[np.ones(4), pts, pts[:, 0] * pts[:, 1]]
    return np.linalg.solve(a, [EYE_Z + 0.02 - _bow(x, y) for x, y in pts])


def crown(x: float, y: float) -> float:
    """Shield top. Passes 0.02 above EYE_Z at all four screws, so every eye is flush."""
    a, b, c, d = _crown_fit()
    return float(a + b * x + c * y + d * x * y + _bow(x, y))


# The last three stations follow the floor edge, so the panel thins the same way toward its lips.
_DEPTH = PchipInterpolator((-6.0, 0.0, 10.0, 20.0, *(palm.SLOT_Y + d for d in (-11.0, 1.0, 7.0))), (-14.4, -14.4, -14.15, -13.75, -13.3, -12.35, -12.2))


def palmar(x: float, y: float) -> float:
    """Panel outer face: two soft heels over the cuff screws, thinning distally."""
    thenar = 1.95 * exp(-(((x + 16.0) / 8.5) ** 2) - ((y - 2.0) / 9.0) ** 2)
    hypothenar = 1.75 * exp(-(((x - 16.5) / 9.5) ** 2) - ((y - 3.5) / 17.0) ** 2)
    return float(_DEPTH(y)) + 0.0013 * (x - 4.0) ** 2 - thenar - hypothenar


def _beyond(height, x0, x1, y0, y1, depth, offset=0.0, step=3.0) -> cq.Shape:
    """Solid between the surface z = height(x, y) + offset and `depth` past it."""
    xs = np.linspace(x0, x1, int((x1 - x0) / step) + 1)
    ys = np.linspace(y0, y1, int((y1 - y0) / step) + 1)
    face = cq.Face.makeSplineApprox(
        [[cq.Vector(x, y, height(x, y) + offset) for y in ys] for x in xs], tol=0.004, minDeg=3, maxDeg=6)
    # Extra knots leave the shape alone. Without them the mesher spans these
    # shallow faces with facets that sag up to 0.26 mm, and so would the print.
    surface = BRep_Tool.Surface_s(face.wrapped)
    for insert, bounds in ((surface.InsertUKnots, surface.Bounds()[:2]), (surface.InsertVKnots, surface.Bounds()[2:])):
        knots = np.linspace(*bounds, 30)[1:-1]
        values, counts = TColStd_Array1OfReal(1, len(knots)), TColStd_Array1OfInteger(1, len(knots))
        for i, knot in enumerate(knots, 1):
            values.SetValue(i, float(knot))
            counts.SetValue(i, 1)
        insert(values, counts, 1e-9, False)
    face = cq.Face(BRepBuilderAPI_MakeFace(surface, 1e-6).Face())
    return cq.Shape.cast(BRepPrimAPI_MakePrism(face.wrapped, gp_Vec(0, 0, depth)).Shape())


def _prism(edges, z0, z1) -> cq.Shape:
    return cq.Solid.extrudeLinear(cq.Wire.assembleEdges(edges), [], (0, 0, z1 - z0))


def _run(points, z, start=None, end=None) -> cq.Edge:
    v = [cq.Vector(x, y, z) for x, y in points]
    if len(v) == 2:
        return cq.Edge.makeLine(*v)
    return cq.Edge.makeSpline(v, tangents=[cq.Vector(*start, 0), cq.Vector(*end, 0)] if start else None)


def _upright(shape, points, radius) -> cq.Shape:
    """Round the vertical edges nearest to `points`."""
    edges = [e for e in shape.Edges() if e.geomType() == "LINE" and abs(e.tangentAt(0).z) > 0.999]
    chosen = [min(edges, key=lambda e: np.hypot(e.Center().x - x, e.Center().y - y)) for x, y in points]
    return shape.fillet(radius, chosen)


def _rim(shape, z_test, radii) -> cq.Shape:
    """Roll every edge of the outer rim that `z_test` accepts."""
    edges = [e for e in shape.Edges() if z_test(e)]
    for r in radii:
        if out := blend(shape, r, edges):
            return out
    raise RuntimeError("could not roll the outer rim")


def _shield_plan(z0, z1) -> cq.Shape:
    """Hand outline from the wrist ring to four scallops concentric with the spread axes."""
    hub = [HUB[f] for f in FINGERS]
    left, right = (-26.3, REST_Y), (26.6, REST_Y)
    index, little = (-36.6, 62.0), (43.6, 50.0)
    # Corners of the distal run sit inside the scallops, so each web is one clean land.
    row = [index, *((x, y - drop) for (x, y), drop in zip(hub, (4.6, 6.4, 5.6, 4.8))), little]
    body = _prism([
        _run((left, right), z0),
        _run((right, (32.6, 14.0), (37.8, 29.0), little), z0, (0.45, 1.0), (0.22, 1.0)),
        *[_run(pair, z0) for pair in zip(row[::-1], row[-2::-1])],
        _run((index, (-32.6, 42.0), (-27.8, 19.0), left), z0, (0.20, -1.0), (0.02, -1.0)),
    ], z0, z1)
    body = _upright(body, (left, right), 4.6)
    for x, y in hub:
        body = single(body.cut(post(x, y, z0 - 1, z1 + 1, SPREAD_CLEAR)))
    # Every corner of the scalloped run. A fixed line here once left the little finger corner sharp.
    first = HUB["little"][1] - SPREAD_CLEAR - 3.0
    corners = [e for e in body.Edges() if e.BoundingBox().zlen > z1 - z0 - 0.1 and e.Center().y > first]
    return body.fillet(3.2, corners)


def _eye(x, y) -> cq.Shape:
    """Clearance bore and the same Ø4.0, 90 degree countersink as the guard."""
    r, d = 2.0, 0.8
    return post(x, y, GUARD_TOP - 1, 30.0, r - d).fuse(
        cq.Solid.makeCone(r - d, r, d, (x, y, EYE_Z - d)), post(x, y, EYE_Z, 30.0, r)).clean()


@lru_cache(maxsize=1)
def _shield() -> cq.Shape:
    body = _shield_plan(GUARD_TOP, 20.0)
    body = single(body.cut(_beyond(crown, -48, 54, -6, 75, 20.0)))
    body = _rim(body, lambda e: e.BoundingBox().zmin > GUARD_TOP + 0.6, (0.7, 0.5))
    return single(carve(body, *[_eye(x, y) for x, y in palm.GUARD_XY]))


def _oval(grow, z0, z1) -> cq.Shape:
    x, y, a, b, tilt = PAD
    c, s = cos(radians(tilt)), sin(radians(tilt))
    pts = []
    for i in range(24):
        t = 2 * pi * i / 24
        u = (a + grow) * np.sign(cos(t)) * abs(cos(t)) ** 0.92
        v = (b + grow) * np.sign(sin(t)) * abs(sin(t)) ** 0.92
        pts.append(cq.Vector(x + c * u - s * v, y + s * u + c * v, z0))
    return _prism([cq.Edge.makeSpline(pts, periodic=True)], z0, z1)


def _panel_plan(inset, z0, z1, start=REST_Y) -> cq.Shape:
    i, end = inset, PANEL_END + PRINT_FLAT[0] - inset
    left, right = (-20.9 + i * 2.4, start), (24.6 - i * 2.4, start)
    side, turn, b = ((x - i * u, PANEL_END - d - i * v) for x, d, u, v in SHOULDER)
    a = (-13.0 + i, end)
    body = _prism([
        _run((left, right), z0),
        _run((right, (29.6 - i, 12.0), (30.0 - i, 20.0), side, turn, b), z0, (0.45, 1.0), (-1.0, 0.45)),
        _run((b, a), z0),
        _run((a, (-14.0 + i, 31.0), (-17.6 + i, 17.0), left), z0, (-0.02, -1.0), (-0.05, -1.0)),
    ], z0, z1)
    body = _upright(body, (a,), 4.4 - i)
    return body if inset else _upright(body, (left, right), 3.8)


def _land(x0, x1, y0, y1, top, drop=6.0) -> cq.Shape:
    """Solid left inside the panel under a land, with a ramp 39 degrees off vertical so it prints distal edge down."""
    wire = cq.Wire.makePolygon([(x0, y, z) for y, z in (
        (y0, top), (y1, top), (y1 + 1.25 * drop, top - drop), (y0, top - drop))], close=True)
    return cq.Solid.extrudeLinear(wire, [], (x1 - x0, 0, 0))


def _hook(x0, x1) -> cq.Shape:
    """Rigid lip around the free floor edge. Profile in YZ, one piece with the panel."""
    y1, y0 = PANEL_END, palm.SLOT_Y - LIP_REACH
    z = FLOOR_TOP + LIP_GAP
    pts = [(y1, PANEL_TOP - 0.2), (y1, z + LIP_T - 0.7), (y1 - 0.7, z + LIP_T), (y0 + 0.5, z + LIP_T),
           (y0, z + LIP_T - 0.5), (y0, z + 0.35), (y0 + 0.35, z), (y1 - HOOK_WALL - 0.35, z),
           (y1 - HOOK_WALL, z - 0.35), (y1 - HOOK_WALL, PANEL_TOP - 0.2)]
    wire = cq.Wire.makePolygon([(x0, y, h) for y, h in pts], close=True)
    return cq.Solid.extrudeLinear(wire, [], (x1 - x0, 0, 0))


@lru_cache(maxsize=1)
def _panel() -> cq.Shape:
    body = _panel_plan(0.0, -22.0, PANEL_TOP)
    body = single(body.cut(_beyond(palmar, -40, 50, -8, 58, -20.0)))
    body = _rim(body, lambda e: e.BoundingBox().zmax < PANEL_TOP - 0.3, (1.3, 1.0, 0.7))
    body = single(body.cut(box(-60, 60, PANEL_END, 60, -30, 0)))

    void = _panel_plan(PALM_WALL + 0.1, -20.0, PANEL_TOP + 1.0, start=-4.0)
    void = void.cut(_beyond(palmar, -40, 50, -8, 58, -20.0, PALM_WALL),
                    box(-40, 50, palm.SLOT_Y - 5.0, 60, -30, 10))
    keep = [_land(x - 2.2, x + 2.2, y - 2.0, y + 2.0, PANEL_TOP) for x, y in LANDS]
    keep.append(_land(-40.0, 50.0, -6.0, REST_Y + 1.4, PANEL_TOP))     # closes the wrist edge
    pockets = []
    for x, y in palm.CUFF_XY:
        # Solid tab under each cuff land, with room around the land itself.
        keep.append(_land(x - 5.2, x + 5.2, -5.0, 8.6, palm.CUFF_LAND))
        # The radial land reaches the panel edge, so that pocket opens sideways.
        pockets.append(box(-40.0 if x < 0 else x - 3.9, x + 3.9, -5.0, 7.5, palm.CUFF_LAND, 0.0))
    for item in keep:
        void = void.cut(item)
    body = carve(body, *void.Solids(), *pockets)
    for x, y in palm.CUFF_XY:
        body = carve(body, post(x, y, -30.0, 0.0, 1.2), post(x, y, -30.0, HEAD_Z, HEAD_BORE),
                     # Open to the wrist edge, a closed rim there would be 0.1 thin.
                     box(x - HEAD_BORE, x + HEAD_BORE, -5.0, y, -30.0, HEAD_Z))
    body = carve(body, _oval(PAD_FIT, -30.0, 0.0))
    y = PANEL_END - SHOULDER[1][1]
    step = cq.Wire.makePolygon([(RELIEF_X, *p) for p in (
        (y, PANEL_TOP), (y + RELIEF, PANEL_TOP - RELIEF), (60.0, PANEL_TOP - RELIEF), (60.0, 0.0), (y, 0.0))], close=True)
    body = carve(body, cq.Solid.extrudeLinear(step, [], (20.0, 0, 0)))
    return single(body.fuse(*[_hook(*x) for x in HOOK_X]).clean())


@lru_cache(maxsize=1)
def _grip() -> cq.Shape:
    """TPU oval with an internal flange. The floor backs it, the panel traps it."""
    core = _oval(0.0, -22.0, FLOOR_BOT - 0.10).cut(_beyond(palmar, -40, 50, -8, 58, -20.0, -PAD_PROUD))
    core = _rim(single(core), lambda e: e.BoundingBox().zmax < -12.0, (0.6, 0.4))
    flange = _oval(PAD_FLANGE, -22.0, FLOOR_BOT - 0.10).cut(
        _beyond(palmar, -40, 50, -8, 58, -20.0, PALM_WALL + 0.15))
    return single(core.fuse(single(flange)).clean())


def replacements() -> dict[str, Part]:
    """Mechanism parts this cover swaps, same names and count: longer guard screws."""
    parts = {}
    for i, (x, y) in enumerate(palm.GUARD_XY, 1):
        name = f"palm_guard_{i}_screw"
        grip = EYE_Z - palm.GUARD_RECESS - palm.GUARD_LAND
        parts[name] = Part(
            name, "palm", palm._screw(SHIELD_SCREW, "flat").translate((x, y, EYE_Z - palm.GUARD_RECESS)),
            "Steel", "buy", palm.BLACK, "palm",
            {"sku": SHIELD_SKU, "grip_mm": round(grip, 3), "replaces": "ISO 14581 M2x6",
             "role": "Holds plate_shield and palm_guard, only with this cover"})
    return parts


def build_palm() -> list[Part]:
    return [
        Part("plate_shield", "palm", _shield(), PETG, "print", WHITE, "mechanical", {
            "role": "One-piece crowned dorsal palm shield",
            "wall_mm": 1.20,
            "fasteners": f"4 x {SHIELD_SKU} through slim.palm.GUARD_XY, replacing the bare guard's M2x6",
            "bed": "Flat back down, no support",
        }),
        Part("plate_palm", "palm", _panel(), PETG, "print", WHITE, "mechanical", {
            "role": "Palmar panel",
            "wall_mm": PALM_WALL,
            "fasteners": "Two lips over the palm floor edge + the 2 existing slim.palm.CUFF_XY M2x6 screws",
            "bed": "Distal edge down with a brim",
        }),
        Part("plate_palm_grip", "palm", _grip(), TPU, "print", GRIP, "mechanical", {
            "role": "Hypothenar TPU grip pad",
            "retention": "Internal flange trapped between plate_palm and the palm floor",
            "bed": "Flat flange face down",
        }),
    ]
