"""Shared lofting, organic cross-sections, nails and fasteners for Slim Plate (mm).

Drive-local frames follow slim.profile (+X output, +Y distal, +Z dorsal).
Every outer surface is lofted from smooth asymmetric soft-ellipse stations so
there are no planar extruded boxes, squared shoulders, or ridge lines.
"""
from __future__ import annotations

from functools import lru_cache
from math import cos, pi, sin, sqrt

import cadquery as cq
import numpy as np
from OCP.Approx import Approx_ParametrizationType
from OCP.BRepOffsetAPI import BRepOffsetAPI_ThruSections

# Subtle satin-vs-matte white contrast (no dark outlines, no text, no bands).
WHITE = "#F0F0ED"   # Fine matte white PETG shell
NAIL = "#F8F7F2"    # Satin warm-white PETG nail plate
GRIP = "#E6E5E0"    # Soft warm-white TPU 95A contact pad
STEEL = "#181B1D"
BRASS = "#B8935A"

PETG = "PETG, matte white"
PETG_NAIL = "PETG, satin warm white"
TPU = "TPU 95A, soft warm white"

WALL = 1.25         # Printable rigid shell wall (>= 3 x 0.40 mm perimeters)
FIT = 0.20          # Nominal radial clearance to hard links / cheeks
NAIL_T = 1.20       # Printable nail plate thickness (3 perimeters)
REVEAL = 0.12       # Half of the subtle side hairline between dorsal and palmar shells


def single(shape: cq.Shape) -> cq.Shape:
    solids = shape.Solids()
    if len(solids) != 1:
        raise ValueError(f"expected one solid, got volumes {[round(s.Volume(), 2) for s in solids]}")
    return solids[0]


def largest(shape: cq.Shape) -> cq.Shape:
    solids = shape.Solids()
    return solids[0] if len(solids) == 1 else max(solids, key=lambda s: s.Volume())


def box(x0: float, x1: float, y0: float, y1: float, z0: float, z1: float, radius: float = 0.0) -> cq.Shape:
    b = cq.Workplane("XY", origin=((x0 + x1) / 2, (y0 + y1) / 2, z0)).rect(x1 - x0, y1 - y0).extrude(z1 - z0)
    return (b.edges("|Z").fillet(radius) if radius else b).val()


def cyl_x(y: float, r: float, x0: float = -30.0, x1: float = 30.0, z: float = 0.0) -> cq.Shape:
    return cq.Solid.makeCylinder(r, x1 - x0, (x0, y, z), (1, 0, 0))


def post(x: float, y: float, z0: float, z1: float, r: float) -> cq.Shape:
    return cq.Solid.makeCylinder(r, z1 - z0, (x, y, z0), (0, 0, 1))


def carve(shape: cq.Shape, *tools: cq.Shape) -> cq.Shape:
    """Cut one tool at a time and keep the main body."""
    for tool in tools:
        for item in (tool.Solids() if isinstance(tool, cq.Compound) else [tool]):
            shape = largest(shape.cut(item))
    return shape


def loft(wires: list[cq.Wire], ruled: bool = False) -> cq.Shape:
    """Centripetal loft prevents bulging between smoothly tapered stations."""
    tool = BRepOffsetAPI_ThruSections(True, ruled)
    tool.SetParType(Approx_ParametrizationType.Approx_Centripetal)
    for wire in wires:
        tool.AddWire(wire.wrapped)
    tool.Build()
    return single(cq.Shape.cast(tool.Shape()))


def soft_ellipse_wire(
    y: float,
    x0: float,
    x1: float,
    z0: float,
    z1: float,
    n_dorsal: float = 2.6,
    n_palmar: float = 3.1,
    samples: int = 24,
    uniform: bool = False,
) -> cq.Wire:
    """Smooth asymmetric soft-ellipse cross-section at station Y.

    Gently arched dorsal crown (lower power) and subtly flatter palmar contact
    surface (slightly higher power), with continuous curvature around the flanks.
    """
    cx = 0.5 * (x0 + x1)
    wx = max(0.25, 0.5 * (x1 - x0))
    cz = 0.5 * (z0 + z1)
    wz_up = max(0.25, z1 - cz)
    wz_dn = max(0.25, cz - z0)
    pts = []
    for i in range(samples):
        t = 2.0 * pi * i / samples
        c, s = cos(t), sin(t)
        n = n_dorsal if s >= 0.0 else n_palmar
        wz = wz_up if s >= 0.0 else wz_dn
        x = cx + wx * np.sign(c) * (abs(c) ** (2.0 / n))
        z = cz + wz * np.sign(s) * (abs(s) ** (2.0 / n))
        pts.append(cq.Vector(float(x), float(y), float(z)))
    # `uniform` gives every station the same knots, for lofts through many stations.
    knots = [i / samples for i in range(samples + 1)] if uniform else None
    return cq.Wire.assembleEdges([cq.Edge.makeSpline(pts, periodic=True, parameters=knots)])


def blend(shape: cq.Shape, r: float, edges=None) -> cq.Shape | None:
    try:
        out = shape.fillet(r, edges) if edges is not None else shape.fillet(r, shape.Edges())
        if out.isValid() and len(out.Solids()) == 1 and 0.7 < out.Volume() / shape.Volume() < 1.03:
            return single(out)
    except Exception:
        pass
    return None


def soften(shape: cq.Shape, r: float = 0.30, minimum: float = 0.55) -> cq.Shape:
    """Fast single-pass edge roll on exposed boundary edges; never stalls OCCT."""
    shape = single(shape)
    edges = [e for e in shape.Edges() if e.Length() > 1.5]
    for rad in (r, r * 0.65):
        if edges and (out := blend(shape, rad, edges)):
            return out
    return shape


def nail_plan_prism(
    cx: float,
    half_width: float,
    y_cuticle: float,
    y_tip: float,
    z0: float = 0.0,
    z1: float = 16.0,
    taper_prox: float = 0.90,
    taper_dist: float = 0.94,
    max_hw_fn=None,
) -> cq.Shape:
    """Smooth approved squoval nail planform prism in XY (zero flat-chops, zero corners).

    Follows the frozen approved squoval curve (exp=0.72, convergence=0.045) sampled
    as a 64-vertex polygon (no periodic B-spline seam) and optionally clamped inside
    max_hw_fn(y) so the nail never overhangs the fingertip lateral silhouette.
    """
    yc = 0.5 * (y_cuticle + y_tip)
    half_l = 0.5 * (y_tip - y_cuticle)
    span = max(1.0, y_tip - y_cuticle)
    th = np.linspace(0.0, 2.0 * pi, 64, endpoint=False)
    pts = []
    for t in th:
        c, s = cos(t), sin(t)
        ny = yc + half_l * np.sign(c) * (abs(c) ** 0.72)
        u = float(np.clip((ny - y_cuticle) / span, 0.0, 1.0))
        conv = 1.0 - 0.045 * u
        w_loc = half_width * conv
        if max_hw_fn is not None:
            w_loc = min(w_loc, float(max_hw_fn(ny)))
        nx = cx + w_loc * np.sign(s) * (abs(s) ** 0.72)
        pts.append((float(nx), float(ny), float(z0)))
    wire = cq.Wire.makePolygon(pts, close=True)
    return cq.Solid.extrudeLinear(wire, [], (0, 0, z1 - z0))


@lru_cache(maxsize=8)
def screw(length: float) -> cq.Shape:
    """Low-head M2 screw envelope, underhead at z=0, thread toward -Z."""
    blank = (
        cq.Workplane("XZ")
        .polyline(
            [
                (0, -length),
                (0.8, -length),
                (1.0, 0.2 - length),
                (1.0, 0),
                (1.9, 0),
                (1.9, 1.0),
                (1.65, 1.2),
                (0, 1.2),
            ]
        )
        .close()
        .revolve(360, (0, 0), (0, 1))
        .val()
    )
    key = cq.Workplane("XY", origin=(0, 0, 0.45)).polygon(6, 2 * 1.3 / sqrt(3)).extrude(1.0).val()
    return single(blank.cut(key))
