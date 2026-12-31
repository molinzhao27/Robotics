"""Slim electronics: interposer, twenty motor taps and one hundred loose wires.

Same board and part names as the baseline. Wires are separate solids, never a
ribbon. Those crossing a joint deform, so call build(pose) for posed geometry.
Posing the neutral parts as rigid bodies tears them off one tap.
See docs/wiring.md before reading any of this as a cable specification.
"""
from __future__ import annotations

from functools import lru_cache

import cadquery as cq
import numpy as np
from OCP.BRepAdaptor import BRepAdaptor_Curve
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeEdge, BRepBuilderAPI_MakeWire
from OCP.BRepOffsetAPI import BRepOffsetAPI_MakePipe
from OCP.BRepTools import BRepTools_WireExplorer
from OCP.Geom import Geom_TrimmedCurve
from OCP.GeomAbs import GeomAbs_Circle
from OCP.GeomConvert import GeomConvert
from OCP.TopAbs import TopAbs_REVERSED
from OCP.TopExp import TopExp
from OCP.TopoDS import TopoDS_Vertex
from scipy.interpolate import CubicSpline

from handcad.core import place
from slim.profile import JOINTS, Part, delta, drive_frame, pose
from slim.wiring import feeds, routes, shapes, wrist_feed

POSED_WORLD = True
BOARD_XY = tuple((x + feeds.SHIFT[0], y) for x in (-20., 20.) for y in (19., 29.))
BOARD_Z = 10. + feeds.SHIFT[2]
TAP_R, PASS_R = 7.8, 7.95                          # foil, and all of the tap, inside the 16.1 seat bore
FOIL = .50                                        # whole assumed termination allowance
CAP = .75                                         # clamp height over the foil, below 0.80
COLORS = ('#B5483A', '#2B2F31', '#3E7F6B', '#C9A54B')   # supply, return, data pair


def _part(name, shape, material, color, link='palm', process='reference', **meta):
    return Part(name, link, shape, material, process, color, 'electronics', meta)


def _board():
    cx, cy = feeds.SHIFT[0], 24.
    board = (cq.Workplane('XY', origin=(0, 0, BOARD_Z)).moveTo(cx, cy).rect(46, 30).extrude(1.2)
             .cut(cq.Workplane('XY', origin=(0, 0, BOARD_Z - 1)).pushPoints(BOARD_XY)
                  .circle(1.2).extrude(4)))
    yield _part('wrist_interposer', board, 'FR-4', '#14484B', process='buy',
                role='passive bench interposer', holes_mm=2.4, mount_xy_mm=BOARD_XY,
                electrical_bom_item='PCB', release='unrouted study')
    for i, digit in enumerate(feeds.PORTS):
        for row, y in enumerate((12.5, 35.5)):
            ref = f'J{1 + i + 5*row}'
            box = cq.Workplane().box(7.4, 6, 3).translate((feeds.JX[i], y, BOARD_Z + 2.7))
            yield _part(f'interposer_{ref.lower()}', box, 'connector keepout', '#343B40',
                        ref=ref, digit=digit, keepout=True, candidate='DF57 four-way',
                        role='digit' if row else 'wrist')


def _band():
    """Wrist-flush single-pass A-A-52081-C-3 Size 3 lacing band seated at Y=1.00 mm."""
    return _part(
        'wrist_loom_band',
        wrist_feed.band_solid(),
        'waxed lacing tape (A-A-52081-C-3 Size 3, unconfirmed)',
        '#30393D',
        process='buy',
        role='saddle tie',
        section_mm=[round(wrist_feed.TAPE_W_NOM, 2), round(wrist_feed.TAPE_T_NOM, 2)],
        lacing_datum_y_mm=list(wrist_feed.TAPE_Y_WRIST_FLUSH_NOM),
        lacing_max_y_mm=list(wrist_feed.TAPE_Y_WRIST_FLUSH_MAX),
        electrical_bom_item='wrist restraint',
    )


def _bar(box, height):
    """Clamp over one row of wires, with one open wire slot."""
    (cy, cz), (t, n), half = box
    m = np.eye(4)
    m[:3, 1], m[:3, 2] = (0, *t), (0, *n)
    m[:3, 0] = np.cross(m[:3, 1], m[:3, 2])
    back = routes.REAR + FOIL
    length = routes.CLAMP - .1
    bar = cq.Workplane().box(height, length, 2 * half[1] + .4)
    lie = np.sign(m[0, 0]) * (-(back + height / 2) - routes.WIRE_X)
    # One slot for the row. The wires touch side by side, so no webs between them.
    slot = cq.Workplane().box(routes.OD + .1, 2 * length, 3 * routes.PITCH + routes.OD + .1)
    bar = bar.cut(slot.translate((-lie, 0, 0)))
    return m, bar.val()


def _clamp(box, inward):
    c, (t, n), half = box
    # The clamp sits at the free end. The rest of the strip is solder land.
    c = np.asarray(c) - inward * (routes.LAND / 2) * t
    m, bar = _bar((c, (t, n), half), CAP)
    m[:3, 3] = (-(routes.REAR + FOIL + CAP / 2), *c)
    return place(bar, m)


def tap_strips(joint):
    """(box, inward) for each wire row on one motor back."""
    chain = next(c for c in routes.CHAIN.values() if joint in [j.name for j in c])
    names = [j.name for j in chain]
    i, rows = names.index(joint), []
    if i == 0:
        rows.append((feeds.base_box(chain[0].digit), 1))
    else:
        rows.append((routes.in_strip(routes.route(names[i-1])), 1))
    if i < 3:
        rows.append((routes.out_strip(routes.route(joint)), -1))
    return rows


@lru_cache(maxsize=20)
def tap(joint):
    """Foil envelope plus wire clamps in the drive frame. Pads are not modelled."""
    foil = cq.Solid.makeCylinder(TAP_R, FOIL, (-routes.REAR - FOIL, 0, 0), (1, 0, 0))
    body = foil.fuse(*[_clamp(b, s) for b, s in tap_strips(joint)])
    bore = cq.Solid.makeCylinder(PASS_R, 2, (-routes.REAR - 2, 0, 0), (1, 0, 0))
    return max(body.intersect(bore).Solids(), key=lambda s: s.Volume())


def _arcs(points, step=2.6):
    """Tangent chain of true arcs (biarcs) through the wire, all analytic."""
    u = np.r_[0, np.linalg.norm(np.diff(points, axis=0), axis=1).cumsum()]
    curve = CubicSpline(u, points)
    g = np.linspace(0, u[-1], max(4, int(np.ceil(u[-1] / step)) + 1))
    P, T = curve(g), curve(g, 1)
    T /= np.linalg.norm(T, axis=1)[:, None]
    vec = lambda a: cq.Vector(*map(float, a))
    edges = []
    for a, b, ta, tb in zip(P, P[1:], T, T[1:]):
        v, k = b - a, 2 * (1 - ta @ tb)
        h = v @ (ta + tb)
        d = (v @ v) / (h + np.sqrt(h*h + k * (v @ v)))
        ca, cb = a + d * ta, b - d * tb
        mid = (ca + cb) / 2
        tm = cb - ca
        for p, t, q in ((a, ta, mid), (mid, tm / np.linalg.norm(tm), b)):
            w = q - p
            off = np.linalg.norm(w - (w @ t) * t)
            edges.append(cq.Edge.makeLine(vec(p), vec(q)) if off < 1e-5 else
                         cq.Edge.makeTangentArc(vec(p), vec(t), vec(q)))
    return cq.Wire.assembleEdges(edges), vec(P[0]), vec(T[0])


def _moving_arcs(points, step=2.6):
    """Straight clamped tails to canonical rod dual midpoints + exact G1 arcs (moving crossings only)."""
    pts = np.asarray(points, float)
    vec = lambda a: cq.Vector(*map(float, a))
    p0, p1, free = pts[0], pts[-1], pts[1:-1]
    seg = np.diff(free, axis=0)
    lens = np.linalg.norm(seg, axis=1)
    T = seg / lens[:, None]
    M = 0.5 * (free[:-1] + free[1:])
    edges = [cq.Edge.makeLine(vec(p0), vec(M[0]))]

    def append_arc(p, t, q):
        w = q - p
        off = float(np.linalg.norm(w - float(w @ t) * t))
        edges.append(cq.Edge.makeLine(vec(p), vec(q)) if off < 1e-5 else
                     cq.Edge.makeTangentArc(vec(p), vec(t), vec(q)))

    for a, b, ta, tb, la, lb in zip(M, M[1:], T, T[1:], lens, lens[1:]):
        v = b - a
        # Consecutive rod midpoints share coplanar tangents intersecting at free[k+1].
        # When chords match (inextensible rod), one circular arc is exact G1 with R = 1 / |rod.curvature|.
        if abs(la - lb) <= 1e-4 * max(la, lb) and float(np.linalg.norm(v)) <= step:
            append_arc(a, ta, b)
            continue
        k = 2.0 * (1.0 - float(ta @ tb))
        h = float(v @ (ta + tb))
        vv = float(v @ v)
        d = vv / (h + float(np.sqrt(max(h * h + k * vv, 0.0))))
        ca, cb = a + d * ta, b - d * tb
        mid, tm = 0.5 * (ca + cb), cb - ca
        tn = float(np.linalg.norm(tm))
        t_mid = tm / tn if tn > 1e-12 else ta
        append_arc(a, ta, mid)
        append_arc(mid, t_mid, b)
    edges.append(cq.Edge.makeLine(vec(M[-1]), vec(p1)))
    return cq.Wire.assembleEdges(edges), vec(p0), vec(T[0])


def wire_path(points, *, moving=False, step=2.6):
    """Analytic centerline wire path used by CAD export (moving crossings use straight tails + midpoint biarcs)."""
    return _moving_arcs(points, step=step) if moving else _arcs(points, step=step)


def _nurbs_arcs(path: cq.Wire):
    """Exact rational B-Spline representation of circular arc edges for STEP-safe pipe sweeping.

    Avoids OCCT STEP roundtrip SelfIntersectingWire/UnorientableShape defects on short-angle
    TOROIDAL_SURFACE faces while preserving exact centerline geometry and circular section.
    """
    mw = BRepBuilderAPI_MakeWire()
    wexp = BRepTools_WireExplorer(path.wrapped)
    while wexp.More():
        e = wexp.Current()
        c = BRepAdaptor_Curve(e)
        if c.GetType() == GeomAbs_Circle:
            u0, u1 = c.FirstParameter(), c.LastParameter()
            bs = GeomConvert.CurveToBSplineCurve_s(Geom_TrimmedCurve(c.Curve().Curve(), u0, u1))
            v1, v2 = TopoDS_Vertex(), TopoDS_Vertex()
            TopExp.Vertices_s(e, v1, v2, False)
            ne = BRepBuilderAPI_MakeEdge(bs, v1, v2).Edge()
            if e.Orientation() == TopAbs_REVERSED:
                ne.Reverse()
            e = ne
        mw.Add(e)
        wexp.Next()
    return mw.Wire()


def wire(points, *, moving=False):
    """Round insulated wire through the solved nodes."""
    path, start, direction = wire_path(points, moving=moving)
    disc = cq.Face.makeFromWires(cq.Wire.makeCircle(routes.OD / 2, start, direction))
    return cq.Shape.cast(BRepOffsetAPI_MakePipe(_nurbs_arcs(path), disc.wrapped).Shape())


def _looms(p):
    lines = shapes.world(p)
    for i, digit in enumerate(feeds.PORTS):
        chain = routes.CHAIN[digit]
        rows = [('palm', 'wrist', f'J{i+1}'), ('palm', f'J{i+6}', chain[0].name)]
        # A crossing starts on the parent link and ends on this child link.
        rows += [(a.name, a.name, b.name) for a, b in zip(chain, chain[1:])]
        for step, (link, src, dst) in enumerate(rows):
            name = f'loom_{dst.lower()}'
            x = lines[name]
            wires = [wire(w, moving=(step > 1)) for w in x]
            length = np.linalg.norm(np.diff(x, axis=1), axis=2).sum(1)
            yield _part(name, cq.Compound.makeCompound(wires), 'four loose insulated wires',
                        '#1D5F63', link, digit=digit, source=src, destination=dst,
                        role='loom', span=f'B{i+1}-S{step}', deformable=True,
                        crosses=src if step > 1 else None, wire_od_mm=routes.OD,
                        drawn_length_mm=[round(float(v), 2) for v in length])


def build(p='neutral') -> list[Part]:
    """World parts at the requested pose. Wires take their solved shape."""
    q = pose(p)
    move = delta(q)
    parts = [*_board(), _band()]
    for digit in feeds.PORTS:
        for j in routes.CHAIN[digit]:
            shape = place(tap(j.name), move[j.parent] @ drive_frame(j.name))
            parts.append(_part(f'tap_{j.name}', shape, 'insulated tap envelope', '#246F71',
                               j.parent, joint=j.name, digit=digit, role='rear tap', keepout=True,
                               axis_tail_depth_mm=round(FOIL + CAP, 3), assumed_termination_mm=FOIL,
                               tap=f'T{JOINTS.index(j.name)+1:02d}'))
    return parts + list(_looms(q))
