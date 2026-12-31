"""HAND20 bench interposer and deformable four-way loom envelopes, in mm.

The rear shoes reserve insulated junctions on the stationary motor faces.
Each free span starts on the axis above one shoe and ends on the next.
See docs/mechanics/harness.md before interpreting a rigid pose or BOM.
"""
from __future__ import annotations

import cadquery as cq
import numpy as np
from scipy.interpolate import BSpline
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeEdge
from OCP.Geom import Geom_BSplineCurve
from OCP.TColgp import TColgp_Array1OfPnt
from OCP.TColStd import TColStd_Array1OfInteger, TColStd_Array1OfReal
from OCP.gp import gp_Pnt

from .core import Part, place
from .skeleton import CONFIG, FINGERS, JOINTS, drive_frame, frames, joints

PORTS = ("thumb", *FINGERS)
MOUNTS = tuple((x, y) for x in (-20, 20) for y in (19, 29))
TEAL = "#1D5F63"
X, Y, Z = np.eye(3)
REAR = CONFIG["interface"]["motor_length"] / 2
FLAT = CONFIG["interface"]["flat_tail"]
SHOE = FLAT["shoe_depth"]
GAUGE = FLAT["thickness"]
WIDTH = FLAT["width"]
TAIL_DEPTH = SHOE + GAUGE
INLET = REAR + SHOE / 2
OUTLET = REAR + SHOE + GAUGE / 2


def _part(name, shape, material, color, link="palm", process="reference", **meta):
    return Part(name, link, shape, material, process, color, "electronics", meta)


def _board():
    board = (cq.Workplane("XY", origin=(0, 0, 10)).moveTo(0, 24)
             .rect(46, 30).extrude(1.2)
             .cut(cq.Workplane("XY", origin=(0, 0, 9)).pushPoints(MOUNTS)
                  .circle(1.2).extrude(4)))
    yield _part("wrist_interposer", board, "FR-4", "#14484B", process="buy",
                role="passive bench interposer", holes_mm=2.4, mount_xy_mm=MOUNTS,
                electrical_bom_item="PCB", release="unrouted study")
    for i, digit in enumerate(PORTS):
        for row, y in enumerate((12.5, 35.5)):
            ref = f"J{1 + i + 5 * row}"
            envelope = cq.Workplane().box(7.4, 6, 3).translate((8*i - 16, y, 12.7))
            yield _part(f"interposer_{ref.lower()}", envelope, "connector keepout",
                        "#343B40", ref=ref, digit=digit, keepout=True,
                        role="digit" if row else "wrist", candidate="DF57 four-way")


def _strap():
    def loop(w, h, r):
        return (cq.Workplane("XZ", origin=(0, 3.5, 10.4)).rect(w, h)
                .extrude(2).edges("|Y").fillet(r))
    strap = loop(22.8, 5.4, 1.4).cut(loop(21.2, 3.8, .6))
    return _part("wrist_loom_band", strap, "elastomer", "#30393D", process="cast",
                 role="saddle tie", section_mm=[2, .8], electrical_bom_item="wrist restraint")


def _rail(points):
    """Cubic control polygon. Shared knots keep opposite ribbon edges in sync."""
    n = len(points)
    poles = TColgp_Array1OfPnt(1, n)
    knots = TColStd_Array1OfReal(1, n - 2)
    mult = TColStd_Array1OfInteger(1, n - 2)
    for i, p in enumerate(points, 1):
        poles.SetValue(i, gp_Pnt(*p))
    for i in range(1, n - 1):
        knots.SetValue(i, i - 1)
        mult.SetValue(i, 4 if i in (1, n - 2) else 1)
    curve = Geom_BSplineCurve(poles, knots, mult, 3)
    return cq.Edge(BRepBuilderAPI_MakeEdge(curve).Edge())


def _ribbon(sections):
    """Skin four matching rails. Sections give centre, full width and gauge vectors."""
    c, w, h = np.asarray(sections).transpose(1, 0, 2)
    corners = [c + a*w/2 + b*h/2 for a, b in ((1, 1), (-1, 1), (-1, -1), (1, -1))]
    rails = [_rail(points) for points in corners]
    faces = [cq.Face.makeRuledSurface(rails[i-1], rails[i]) for i in range(4)]
    for i in (0, -1):
        wire = cq.Wire.makePolygon([cq.Vector(*p[i]) for p in corners], close=True)
        faces.append(cq.Face.makeFromWires(wire))
    shape = cq.Solid.makeSolid(cq.Shell.makeShell(faces))

    # The centreline uses the same clamped cubic knot sequence as all four
    # edge curves. These sampled metrics describe the route, not cut lengths.
    stop = len(c) - 3
    spline = BSpline([0]*3 + list(range(stop + 1)) + [stop]*3, c, 3)
    u = np.linspace(0, stop, 64*stop + 1)
    speed = np.linalg.norm(spline(u, 1), axis=1)
    curvature = np.linalg.norm(np.cross(spline(u, 1), spline(u, 2)), axis=1) / speed**3
    length = np.linalg.norm(np.diff(spline(u), axis=0), axis=1).sum()
    return shape, dict(path_mm=round(float(length), 3),
                       excess_over_chord_mm=round(float(length - np.linalg.norm(c[-1]-c[0])), 3),
                       sampled_min_radius_mm=round(float(1 / curvature.max()), 3))


def _locate(route, frame):
    shape, metrics = route
    return place(shape, frame), metrics


def _route(controls, departure=None):
    """Project the specified wide axis into each transverse plane."""
    points, widths = map(np.asarray, zip(*controls))
    sections = []
    tangents = np.gradient(points, axis=0)
    if departure is not None:
        # Keep the inboard edge of the first section on the shoe axis.
        tangents[0] = departure
    for p, w, tangent in zip(points, widths, tangents):
        normal = np.cross(tangent, w)
        normal /= np.linalg.norm(normal)
        width = np.cross(normal, tangent)
        sections.append((p, WIDTH*width/np.linalg.norm(width), GAUGE*normal))
    return _ribbon(sections)


def _wrist(i):
    # Compact 2x2 leads in the tunnel, part into a flat exit after the tie.
    x = 2.9*i
    sections = [((x, y, z), 2.6*X, 2.2*Z)
                for y, z in ((-25, 0), (-21, 1), (-15, 4), (-10, 7), (-5, 10),
                             (-1, 11.2), (1, 11.2), (2, 11.2))]
    # XZ sections widen where the outer bundles cross them obliquely.
    for pitch, y, z, w, h in (
        (3.3, 4, 11.2, 2.9, 2.2), (4.55, 5, 11.2, 4, 2.2),
        (6.45, 6.1, 11.8, 5.7, 2.2), (7.7, 7.15, 12.2, 4.8, 1.5),
        (8, 8.4, 12.2, 4.4, .9), (8, 9.5, 12.2, WIDTH, GAUGE),
    ):
        sections.append(((pitch*i, y, z), w*X, h*Z))
    return _ribbon(sections)


def _spread_feed(x, base):
    # Approach from the dorsal side and turn under the fixed seat.
    bx, by, bz = base[:3, 3]
    side = bx - 11.5
    # Little has the short, opposite hand turn beside the right lid post.
    across = -Y if side > x else Y
    sweep = [
        ((x, 46, 12.2), X),
        (((x+side)/2, (by+35)/2, 12.2), X + across),
        ((side, by - 11, 11), X),
    ] if side < x else [
        ((x + 3, 46, 12.2), X + across),
        ((side - 4, 47, 12.2), X + across),
        ((side - 1, 48, 11), X + across),
    ]
    return _route([
        ((x, 38.5, 12.2), X), ((x, 43, 12.2), X), *sweep,
        ((side, by - 6, 10), X + across), ((side, by - 2, 7), across),
        ((side, by - 1.8, 2), across),
        ((side, by - 1.8, bz - 4), across), ((side, by - 1.8, bz - INLET), across),
        ((bx - 8, by - 1.8, bz - INLET), across),
        ((bx - 6.1, by - 1.8, bz - INLET), across),
    ])


def _thumb_feed(base):
    # Turn out through the open left side, behind the distal lid tower.
    def local(x, lift=0):
        return (base @ [x, 0, INLET + lift, 1])[:3]
    return _route([
        ((-16, 38.5, 12.2), X), ((-16, 41.5, 13.25), X + Z),
        ((-16.5, 44, 13.5), X + Y + 3*Z), ((-19, 44.5, 13.5), Y + 3*Z),
        ((-21.2, 43, 13.5), Y - X + 2*Z), ((-21.6, 39, 13.5), 2*Z - X),
        ((-22.1, 36, 13.3), Y - X + Z), ((-23, 35.5, 12.2), Y),
        ((-26, 35, 12.2), Y), ((-27, 32, 10), Y - X),
        (local(11, 1.6), base[:3, 1]), (local(8.4), base[:3, 1]),
        (local(6.1), base[:3, 1]),
    ], Y)


def _turn(thumb):
    # Local to the base joint (before the motor's fixed clocking rotation).
    if thumb:
        return _route([
            ((0, 0, OUTLET), Y), ((-5, 0, 11.75), Y),
            ((-13, 0, 12.05), Y), ((-14, 1, 6), Y),
            ((-14, 3, -6), Y), ((-13, 7, -18), Y),
            ((-11, 12, -23), Z), ((-INLET, 17, -23), Z),
            ((-INLET, 20, -23), Z),
        ], -X)
    return _route([
        ((0, 0, -OUTLET), X), ((0, 4, -11.45), X),
        ((-4, 8, -OUTLET), X), ((-10.8, 9, -OUTLET), Y),
        ((-11.3, 11, -8), Y), ((-11.3, 13, -2), Y - Z),
        ((-INLET, 16, 0), -Z), ((-INLET, 20, 0), -Z),
    ], Y)


def _span(first, last):
    # Lift away from the shoe before introducing the twist at thumb MCP.
    relative = np.linalg.inv(first) @ last
    def end(y):
        return (relative @ [-INLET, y, 0, 1])[:3], relative[:3, 2]
    length = relative[1, 3]
    controls = [((-OUTLET, 0, 0), Z), ((-11.7, 4, 0), Z)]
    if relative[0, 0] < .9:
        controls.extend([((-11.35, 9, -2), Z),
                         ((-10.65, 12, -8), Z - X), ((-5, 14, -10), -X)])
    else:
        controls.extend([((-11.6, length*.35, 1), Z),
                         ((-11.6, length*.5, min(6, .16*length)), Z),
                         ((-11, length*.65, 1), Z)])
    return _route([*controls, end(-7), end(-4)], Y)


def build() -> list[Part]:
    parts = [*_board(), _strap()]
    neutral = frames()
    shoe = (cq.Workplane().box(SHOE, 8, 12.2).edges("|X").fillet(1)
            .translate((-INLET, 0, 0)))
    for i, digit in enumerate(PORTS):
        chain = [j for j in joints() if j.digit == digit]
        base = neutral[chain[0].name]
        feed = _thumb_feed(base) if digit == "thumb" else _spread_feed(8*i - 16, base)
        routes = [_wrist(i - 2), feed, _locate(_turn(digit == "thumb"), base)]
        for a, b in zip(chain[1:], chain[2:]):
            start = drive_frame(a.name)
            routes.append(_locate(_span(start, drive_frame(b.name)), start))
        for j in chain:
            parts.append(_part(f"tap_{j.name}", place(shoe, drive_frame(j.name)),
                               "insulated rear splice envelope", "#246F71", j.parent,
                               joint=j.name, digit=digit, role="rear tap", keepout=True,
                               shoe_mm=SHOE, axis_tail_depth_mm=TAIL_DEPTH,
                               tap=f"T{JOINTS.index(j.name)+1:02d}"))
        for step, (shape, metrics), link, src, dst in zip(
            range(5), routes, ("palm", *(j.parent for j in chain)),
            ("wrist", f"J{i+6}", *(j.name for j in chain[:-1])),
            (f"J{i+1}", *(j.name for j in chain)), strict=True,
        ):
            parts.append(_part(f"loom_{dst.lower()}", shape, "four-core flex envelope",
                               TEAL, link, digit=digit, source=src, destination=dst,
                               deformable=True, role="loom", span=f"B{i+1}-S{step}", **metrics))
    return parts
