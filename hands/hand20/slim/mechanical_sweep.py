"""Swept panel construction for Slim Plate digits (drive-local mm).

One panel is one smooth loft of crowned sections whose side edges are rolled
into a full lip, so no vertical wall, plane cut or collar end shows. A panel
belongs to the link that carries the *next* drive. It may therefore lie on that
stator can, while everything on the child side starts on a cylinder around the
bend axis. That cylinder is the only reveal at a joint.

Inside faces come from hardware clearances. Bond lands sit one tape thickness
off a named hard surface, every other face is further away, so the tape closes
first.
"""
from __future__ import annotations

from math import ceil, cos, pi, sin, sqrt

import cadquery as cq
import numpy as np
from OCP.BRepClass3d import BRepClass3d_SolidClassifier
from OCP.gp import gp_Pnt
from OCP.TopAbs import TopAbs_State
from scipy.interpolate import PchipInterpolator

from .mechanical_shell import box, cyl_x, largest, loft, single

TAPE = 0.14          # nominal bond line, 3M 9731 or a measured equivalent
CLEAR = 0.28         # every inside face that is not a bond land
CHILD_R = 12.12      # child covers stay outside this radius about their own axis
CAN_R = 8.00         # J1506 stator can
SEAT_Z = 8.90        # machined seat flat, the highest hard point over a drive
SEAT_X = (-1.75, 2.25)
EAR_YZ, EAR_HEAD_R = 6.79, 1.20      # four ear screw heads, X -2.25..2.25


def smooth(x: float, a: float, b: float) -> float:
    """Quintic step, zero slope and curvature at both ends."""
    t = float(np.clip((x - a) / (b - a), 0.0, 1.0))
    return t * t * t * (t * (6.0 * t - 15.0) + 10.0)


def curve(*points):
    x, y = zip(*points)
    return PchipInterpolator(x, y, extrapolate=True)


def crown(y: float, x0: float, x1: float, top: float, n: float,
          z0: float, z1: float, lip: float, base: float = 0.0) -> cq.Wire:
    """Crowned section: spline back, two rolled lips, closing chord inside.

    x0/x1 are the widest points at z = base. z0/z1 are the lowest points of the
    left and right edge. Below the base a side runs straight down.
    """
    top, z0, z1 = top - base, z0 - base, z1 - base
    cx, a = 0.5 * (x0 + x1), 0.5 * (x1 - x0)
    # Both rolled lips must fit in the section, also where a plan end closes.
    lip = min(lip, 0.40 * a * (1.0 - min(0.95, max(0.0, (min(z0, z1) + lip) / top)) ** n) ** (1.0 / n))

    def side(z_end: float, sign: float) -> np.ndarray:
        z_end += lip
        stop = 0.0 if z_end <= 0.0 else float(np.arcsin(min(1.0, z_end / top) ** (n / 2.0)))
        t = np.linspace(pi / 2.0, stop, 160)
        pts = np.column_stack((cx + sign * a * np.cos(t) ** (2.0 / n), top * np.sin(t) ** (2.0 / n)))
        if z_end < 0.0:
            down = np.linspace(0.0, z_end, 40)[1:]
            pts = np.vstack((pts, np.column_stack((np.full(39, cx + sign * a), down))))
        return pts

    left, right = side(z0, -1.0), side(z1, 1.0)
    pts = np.vstack((left[::-1], right[1:]))
    s = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(pts, axis=0), axis=1))]
    u = np.linspace(0.0, s[-1], 27)
    q = np.column_stack([np.interp(u, s, pts[:, i]) for i in (0, 1)])
    P = lambda p: cq.Vector(float(p[0]), float(y), float(p[1]) + base)

    def roll(end, before, turn):
        """Half round from the visible edge to the inside face: middle and end point."""
        d = end - before
        d /= np.linalg.norm(d)
        inward = turn * np.array([-d[1], d[0]])
        return end + lip * (d + inward), end + 2.0 * lip * inward

    mid_r, in_r = roll(q[-1], q[-2], -1.0)
    mid_l, in_l = roll(q[0], q[1], 1.0)
    # Every section shares one knot vector, so the loft stays light and fair.
    return cq.Wire.assembleEdges([
        cq.Edge.makeSpline([P(p) for p in q], parameters=[float(v) for v in np.linspace(0.0, 1.0, len(q))]),
        cq.Edge.makeThreePointArc(P(q[-1]), P(mid_r), P(in_r)),
        cq.Edge.makeLine(P(in_r), P(in_l)),
        cq.Edge.makeThreePointArc(P(in_l), P(mid_l), P(q[0])),
    ])


def stations(inner, ends, gap: float = 1.1) -> list[float]:
    """Loft stations: every end station, plus inner ones that keep `gap` to all others."""
    out = list(ends)
    for y in inner:
        if all(abs(y - v) >= gap for v in out):
            out.append(float(y))
    return sorted(out)


def tongue(u: float, power: float = 2.6) -> float:
    """Plan width factor toward a rounded end, u = 0 at the start and 1 at the end."""
    u = float(np.clip(u, 0.0, 1.0))
    return max(0.0, 1.0 - u ** power) ** (1.0 / power)


def yz_prism(points, x0: float, x1: float) -> cq.Shape:
    return cq.Workplane("YZ", origin=(x0, 0, 0)).polyline(points).close().extrude(x1 - x0).val()


def drive_void(span: float, gap: float = CLEAR, seat_x=SEAT_X) -> list[cq.Shape]:
    """Clearance to a stator can, its seat plate and its four ears at Y = span."""
    f = SEAT_Z + gap
    plate = cq.Solid.makeBox(seat_x[1] - seat_x[0] + 2 * gap, 2 * f, 2 * f, (seat_x[0] - gap, span - f, -f))
    plate = plate.intersect(cyl_x(span, 11.2 + gap))
    return [cyl_x(span, CAN_R + gap), plate]


def ear_heads(span: float, gap: float = CLEAR) -> list[cq.Shape]:
    """Clearance to the four ear screw heads of the drive at Y = span."""
    return [cq.Solid.makeCylinder(EAR_HEAD_R + gap, 4.5 + 2 * gap, (-2.25 - gap, span + y, z), (1, 0, 0))
             for y in (-EAR_YZ, EAR_YZ) for z in (-EAR_YZ, EAR_YZ)]


def saddle(span: float, x: tuple[float, float], a0: float, a1: float, height: float = 0.75) -> cq.Shape:
    """Land that lies on the stator can: a sector of a ring between two angles from +Y."""
    r0, r1 = CAN_R + TAPE, CAN_R + CLEAR + height
    outer = [(span + 1.2 * r1 * cos(t), 1.2 * r1 * sin(t)) for t in np.radians(np.linspace(a0, a1, 7))]
    wedge = yz_prism([(span, 0.0), *outer], x[0], x[1])
    return cyl_x(span, r1, x[0], x[1]).cut(cyl_x(span, r0, x[0] - 1.0, x[1] + 1.0)).intersect(wedge)


def pocket(clearances: list[cq.Shape], lands: list[cq.Shape], keep_out: list[cq.Shape]) -> cq.Shape:
    """One cutting tool: hardware clearances less the bond lands, plus swept keep-outs.

    All members are plain solids, so the freeform skin is only ever cut once.
    """
    tool = clearances[0].fuse(*clearances[1:]) if len(clearances) > 1 else clearances[0]
    for land in lands:
        tool = tool.cut(land)
    return tool.fuse(*keep_out) if keep_out else tool


def palmar_relief(axis_y: float, slope: float, direction: float) -> cq.Shape:
    """Space a folding neighbour needs, below a plane through its bend axis."""
    d = direction * 60.0
    return yz_prism([(axis_y, 0.0), (axis_y + d, -60.0 * slope), (axis_y + d, -90.0), (axis_y, -90.0)],
                    -25.0, 25.0)


def flip(shape: cq.Shape) -> cq.Shape:
    """Mirror dorsal to palmar."""
    return shape.mirror("XY")


def edge_break(shape: cq.Shape, pick, radii=(0.45, 0.32, 0.2)) -> tuple[cq.Shape, float]:
    """Round the picked edges. Returns the radius that really worked, zero if none did."""
    edges = [e for e in shape.Edges() if e.Length() > 0.05 and pick(e)]
    crest = [max(edges, key=lambda e: e.Length())] if edges else []
    for r, picked in [*((r, edges) for r in radii), *((r, crest) for r in radii)] if edges else ():
        try:
            out = shape.fillet(r, picked)
        except Exception:
            continue
        if out.isValid() and len(out.Solids()) == 1 and 0.85 < out.Volume() / shape.Volume() < 1.01:
            return single(out), r
    return shape, 0.0


def on_cylinder(y: float, r: float, tol: float = 0.02):
    """Edge picker: the whole edge lies at radius r about an X axis at Y = y."""
    def pick(edge) -> bool:
        pts = [edge.positionAt(t) for t in (0.0, 0.25, 0.5, 0.75, 1.0)]
        return all(abs(sqrt((p.y - y) ** 2 + p.z ** 2) - r) < tol for p in pts)
    return pick


def hollow(shape: cq.Shape, *tools: cq.Shape) -> cq.Shape:
    """Cut each tool, then measure that it really is gone. The kernel can drop a cut in silence."""
    before = shape.Volume()
    for tool in tools:
        shape = largest(shape.cut(tool))
    shape = single(shape)
    if shape.Volume() > 0.97 * before:
        raise ValueError("cut removed nothing")
    left = sum(shape.intersect(tool).Volume() for tool in tools)
    if left > 0.02:
        raise ValueError(f"cut failed, {left:.3f} mm3 left inside a clearance")
    # The boolean can also miss that overlap, so points well inside both decide.
    solid = BRepClass3d_SolidClassifier(shape.wrapped)
    a = shape.BoundingBox()
    for tool in tools:
        b, probe = tool.BoundingBox(), BRepClass3d_SolidClassifier(tool.wrapped)
        spans = [(max(lo, lo2), min(hi, hi2)) for lo, hi, lo2, hi2 in (
            (a.xmin, a.xmax, b.xmin, b.xmax), (a.ymin, a.ymax, b.ymin, b.ymax), (a.zmin, a.zmax, b.zmin, b.zmax))]
        # Slivers of 0.3 mm have survived around a screw head, so small tools get a 0.25 mm grid.
        fine = max(b.xlen, b.ylen, b.zlen) < 6.0
        axes = [np.linspace(lo, hi, (max(3, ceil((hi - lo) / 0.25)) if fine else n) + 2)[1:-1]
                for (lo, hi), n in zip(spans, (5, 7, 5))]
        for q in np.stack(np.meshgrid(*axes), -1).reshape(-1, 3):
            point, both = gp_Pnt(*map(float, q)), True
            for classifier in (probe, solid):
                classifier.Perform(point, 0.02)
                both = both and classifier.State() == TopAbs_State.TopAbs_IN
                if not both:
                    break
            if both:
                raise ValueError(f"cut failed, material left at {tuple(np.round(q, 2))}")
    if not shape.isValid():
        raise ValueError("cut left an invalid solid")
    return shape


def seamed(shape: cq.Shape, x: float, ys=(15.03, 20.03), z: float | None = 1.03) -> cq.Shape:
    """Same solid with flush seams, so no single trimmed spline face spans the whole part.

    The default volume integral is up to 2.7% low on such faces, and the exporter
    compares every mesh with it.
    """
    big, parts = 60.0, [shape]
    for axis, value in ((0, x), *((1, y) for y in ys), *(() if z is None else ((2, z),))):
        lo, hi = [-big] * 3, [big] * 3
        hi[axis] = value
        near = cq.Solid.makeBox(*(b - a for a, b in zip(lo, hi)), cq.Vector(*lo))
        lo[axis] = value
        far = cq.Solid.makeBox(*(big - a for a in lo), cq.Vector(*lo))
        parts = [q for p in parts for half in (near, far) for q in p.intersect(half).Solids()]
    out = parts[0].fuse(*parts[1:])
    if len(out.Solids()) != 1 or not out.isValid():
        raise ValueError("seams did not close to one valid solid")
    return single(out)


__all__ = ["TAPE", "CLEAR", "CHILD_R", "box", "crown", "curve", "cyl_x", "drive_void", "ear_heads",
           "edge_break", "flip", "hollow", "loft", "on_cylinder", "palmar_relief", "pocket", "radians", "saddle", "seamed", "sin", "smooth", "stations",
           "tan", "tongue", "yz_prism"]
