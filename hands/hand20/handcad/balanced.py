"""A Seam: one taut white knit glove for HAND20. World mm, solved per pose.

The skin is a single engineered knit, open at the wrist crease. Its B-rep is
re-solved for each requested pose, so `build(pose)` returns posed geometry and
no rigid link motion may be added. That is a geometric drape. It does not
predict tension, wrinkling, joint drag or contact.
"""
from __future__ import annotations

from dataclasses import replace
from functools import lru_cache
from math import asin, comb, degrees

import cadquery as cq
import numpy as np
from OCP.BRep import BRep_Builder
from OCP.BRepBuilderAPI import (BRepBuilderAPI_MakeEdge, BRepBuilderAPI_MakeFace,
                                BRepBuilderAPI_MakeWire, BRepBuilderAPI_Sewing)
from OCP.BRepLib import BRepLib
from OCP.Geom import Geom_BezierSurface
from OCP.Geom2dAPI import Geom2dAPI_Interpolate
from OCP.gp import gp_Pnt, gp_Pnt2d
from OCP.ShapeFix import ShapeFix_Shape, ShapeFix_Solid
from OCP.ShapeUpgrade import ShapeUpgrade_ShapeDivideArea
from OCP.TColgp import TColgp_Array2OfPnt, TColgp_HArray1OfPnt2d
from OCP.TopAbs import TopAbs_SHELL
from OCP.TopExp import TopExp_Explorer
from OCP.TopoDS import TopoDS, TopoDS_Solid
from scipy.interpolate import CubicSpline

from .balanced_rig import RIG
from .balanced_shape import DIGITS, Rig, fit, tip_faces
from .balanced_surface import solid, solve_limits
from .core import place

POSED_WORLD = True
NO_DRAPE = {"fist"}             # the single sheet folds through itself, see docs
SUPPORTED_POSES = tuple(p for p in RIG.sk.POSES if p not in NO_DRAPE)
WHITE, NAIL, GRIP, PAD = "#F1F0EC", "#F6F5F2", "#E4E4E0", "#E9E8E4"
KNIT_NAME = "White nylon/elastane engineered knit"
TPU = "White TPU 95A"
DOT_R, DOT_H, PITCH = .24, .08, .95
END = {d: f"{d}_{'ip' if d == 'thumb' else 'dip'}" for d in DIGITS}


# --- Reading the fitted surface --------------------------------------------
def _basis(u):
    u = np.asarray(u)[:, None]
    b = np.hstack([(1 - u)**3, 3*u*(1 - u)**2, 3*u*u*(1 - u), u**3])
    d = np.hstack([-3*(1 - u)**2, 3*(1 - u)*(1 - 3*u), 3*u*(2 - 3*u), 3*u*u])
    return b, d


class Skin:
    """Point and normal at a cage face and its (u, v), in the current pose."""

    def __init__(self, shape):
        self.shape = shape
        self.net = (shape.layout.cage.bezier @ shape.control).reshape(-1, 4, 4, 3)

    def at(self, face, u, v):
        (bu, du), (bv, dv) = _basis(u), _basis(v)
        n = self.net[face]
        p = np.einsum("ki,kijc,kj->kc", bu, n, bv)
        a = np.einsum("ki,kijc,kj->kc", du, n, bv)
        b = np.einsum("ki,kijc,kj->kc", bu, n, dv)
        m = np.cross(a, b)
        return p, m / np.linalg.norm(m, axis=1)[:, None], a, b


@lru_cache(maxsize=2)
def _neutral(rig) -> Skin:
    return Skin(fit(rig, "neutral"))


def _seek(skin, target, axis, faces):
    """Face parameters where lines along `axis` meet the skin."""
    m = 9
    g = (np.arange(m) + .5) / m
    uu, vv = np.meshgrid(g, g, indexing="ij")
    f = np.repeat(faces, m * m)
    u, v = np.tile(uu.ravel(), len(faces)), np.tile(vv.ravel(), len(faces))
    p, n, _, _ = skin.at(f, u, v)
    # Allow wide lateral C-curve wrap (~155 deg) while rejecting near-horizon tangents.
    keep = n @ axis > .14
    f, u, v, p = f[keep], u[keep], v[keep], p[keep]
    P = np.eye(3) - np.outer(axis, axis)
    d = np.linalg.norm((p[None] - target[:, None]) @ P, axis=2)
    # Prefer the outermost sheet, seen from the outside along the line.
    best = np.argmin(d - .02 * (p @ axis)[None], axis=1)
    f, u, v = f[best], u[best].copy(), v[best].copy()
    for _ in range(4):
        q, _, a, b = skin.at(f, u, v)
        r = (target - q) @ P
        a, b = a @ P, b @ P
        aa, bb, ab = (a*a).sum(1), (b*b).sum(1), (a*b).sum(1)
        ra, rb = (r*a).sum(1), (r*b).sum(1)
        det = np.maximum(aa*bb - ab*ab, 1e-9)
        u = np.clip(u + (ra*bb - rb*ab) / det, 0, 1)
        v = np.clip(v + (rb*aa - ra*ab) / det, 0, 1)
    q, _, _, _ = skin.at(f, u, v)
    ok = np.linalg.norm((target - q) @ P, axis=1) < .12
    return f[ok], u[ok], v[ok], ok


# --- Glove body -------------------------------------------------------------
def _offset_control(shape, depth):
    """Control points for the surface `depth` inside the skin.

    At tight concave saddles (e.g. the opposed thumb web in `hero`), offsetting
    along vertex normals can contract adjacent edges and crease the inner wall.
    Locally relax the offset only where an edge would shrink below 45% of its
    outer length (clamped >= 0.40 mm), leaving the outer surface untouched.
    """
    cage = shape.layout.cage
    p, n = cage.limit @ shape.control, cage.vertex_normals(shape.control)
    d = np.broadcast_to(depth, len(p)).astype(float).copy()
    edges = np.array(list(cage.edge), dtype=int)
    a, b = edges[:, 0], edges[:, 1]
    l_out = np.linalg.norm(p[a] - p[b], axis=1)
    for _ in range(3):
        q = p - n * d[:, None]
        ratio = np.linalg.norm(q[a] - q[b], axis=1) / np.maximum(l_out, 1e-6)
        pinch = ratio < 0.45
        if not pinch.any():
            break
        hit = np.unique(edges[pinch])
        d[hit] = np.maximum(d[hit] * 0.82, 0.40)
    return solve_limits(cage, p - n * d[:, None], shape.control, smooth=3e-3)


def _lining_control(shape):
    return shape.lining if shape.lining is not None else _offset_control(shape, shape.thickness)


def _offset(shape, depth) -> cq.Solid:
    return solid(shape.layout.cage, _offset_control(shape, depth))


def _wrist_cut(body, hem) -> cq.Shape:
    return body.cut(cq.Solid.makeBox(200, 100, 120, cq.Vector(-100, hem - 100, -60)))


def _sheet(outer, inner) -> cq.Solid:
    """Outer body with the inner one as its cavity. The two never meet, and a
    Boolean between such close surfaces returns the outer body unchanged."""
    hollow = BRep_Builder()
    body = TopoDS_Solid()
    hollow.MakeSolid(body)
    hollow.Add(body, outer.Shells()[0].wrapped)
    hollow.Add(body, inner.Shells()[0].wrapped.Reversed())
    return cq.Solid(body)


def _solid(shape) -> cq.Solid:
    return max(shape.Solids(), key=lambda s: s.Volume())


# --- Grip dots --------------------------------------------------------------
def _hex(rx, ry, pitch):
    out = []
    k = int(ry / (pitch * .866)) + 1
    for j in range(-k, k + 1):
        for i in range(-60, 61):
            x, y = (i + .5 * (j % 2)) * pitch, j * pitch * .866
            if (x / rx)**2 + (y / ry)**2 <= 1:
                out.append((x, y))
    return np.array(out)


@lru_cache(maxsize=2)
def _dot_sites(rig):
    """Fixed knit coordinates of every dot, chosen once on the neutral glove."""
    skin, F = _neutral(rig), rig.sk.frames()
    lengths = rig.sk.lengths
    lay = skin.shape.layout
    tris = np.asarray(lay.cage.quads)
    centre = skin.at(np.arange(len(tris)), np.full(len(tris), .5), np.full(len(tris), .5))[0]
    sites = {}

    def patch(name, link, origin, axis, along, size, near):
        axis = np.asarray(axis, float) / np.linalg.norm(axis)
        y = along - axis * (along @ axis)
        y /= np.linalg.norm(y)
        x = np.cross(y, axis)
        h = _hex(*size, PITCH)
        faces = np.flatnonzero(np.linalg.norm(centre - origin, axis=1) < near)
        f, u, v, _ = _seek(skin, origin + h[:, :1] * x + h[:, 1:] * y, axis, faces)
        sites[name] = (link, f, u, v)

    for digit in DIGITS:
        T, c = F[END[digit]], lengths(digit)[2]
        big = digit == "thumb"
        o = T @ (0, c - (9.2 if big else 8.4), -4., 1)
        patch(f"{digit}_pad", END[digit], o[:3], -T[:3, 2], T[:3, 1],
              (8.2, 9.0) if big else (7.4, 7.6 if digit != "little" else 6.6), 24.)
    # Contact flanks found useful in the early grasp runs (kept palmar of nail edge).
    T, c = F["thumb_ip"], lengths("thumb")[2]
    patch("thumb_flank", "thumb_ip", (T @ (4., c - 9.5, -1.6, 1))[:3], T[:3, 0], T[:3, 1], (2.8, 5.6), 22.)
    T, c = F["index_dip"], lengths("index")[2]
    patch("index_flank", "index_dip", (T @ (-4., c - 8.6, -2.0, 1))[:3], -T[:3, 0], T[:3, 1],
          (2.6, 5.0), 20.)
    return sites


def _dots(skin, faces, u, v) -> cq.Compound:
    p, n, _, _ = skin.at(faces, u, v)
    r = (DOT_R**2 + DOT_H**2) / (2 * DOT_H)
    cap = cq.Solid.makeSphere(r, cq.Vector(0, 0, DOT_H - r), cq.Vector(0, 0, 1),
                              degrees(asin((r - DOT_H) / r)), 90, 360)
    out = []
    for q, m in zip(p, n):
        plane = cq.Plane(cq.Vector(*map(float, q)), normal=cq.Vector(*map(float, m)))
        out.append(cap.moved(plane.location))
    return cq.Compound.makeCompound(out)


# --- Nails ------------------------------------------------------------------
# One even film that follows the fingertip. Long straight sides, a shallow
# cuticle arc and a lip that runs parallel to the fingertip, one closed curve.
# root and lip distance from the hinge as shares of the tip length, half width
# as a share of the fingertip half way along the nail.
NAIL_FIT = {"index": (.345, .974, .895), "middle": (9.80 / 26.187, 25.50 / 26.187, .895),
            "ring": (.35, .974, .895), "little": (.37, .972, .895), "thumb": (.33, .972, .87)}
NAIL_REVEAL = .70               # fingertip ahead of the nail of a long tip
NAIL_T, NAIL_SEAT = .14, .02    # proud of the knit, and the adhesive line below


def _tip_profile(skin, digit, T):
    """Faces and dorsal surface samples of one fingertip in its hinge frame."""
    faces = tip_faces(skin.shape.layout, digit)
    g = (np.arange(9) + .5) / 9
    uu, vv = np.meshgrid(g, g)
    ff = np.repeat(faces, 81)
    p, n, _, _ = skin.at(ff, np.tile(uu.ravel(), len(faces)), np.tile(vv.ravel(), len(faces)))
    q = (p - T[:3, 3]) @ T[:3, :3]
    return faces, q[n @ T[:3, 2] > 0.]


def _plan(q):
    """Left and right outline of the fingertip as smooth functions of y. Widths
    close as a square root at the apex, so fit them against that root."""
    top = q[:, 1].max()
    y = np.linspace(9., top - .25, 40)
    x = np.array([[g.min(), g.max()] for v in y for g in [q[np.abs(q[:, 1] - v) < .3, 0]]])
    centre = np.polynomial.Polynomial.fit(y, x.mean(1), 2)
    root = np.sqrt(top - y)
    half = np.linalg.lstsq(np.stack([root**k for k in (1, 2, 3, 4)], 1), .5 * (x[:, 1] - x[:, 0]), rcond=None)[0]
    return centre, lambda v: sum(k * np.sqrt(np.clip(top - v, 0., None))**(i + 1) for i, k in enumerate(half))


def nail_outline(half, y0, y1, reveal, share, n=2.3, turn=7):
    """Closed plan curve: straight sides blend into a lip parallel to the
    fingertip and into a shallow cuticle arc. Returns radius against bearing."""
    ym, a = .5 * (y0 + y1), .5 * (y1 - y0)
    e = np.linspace(-1, 1, 801)
    y = ym + a * np.sin(.5 * np.pi * e)
    run = (y - y0) / (y1 - y0)
    back = np.clip((y0 + .80 * a - y) / (.80 * a), 0., 1.)
    side = share * half(ym) * (.97 + .05 * run)
    lip = .93 * half(y + reveal * run)
    w = (side**-turn + np.maximum(lip, 1e-6)**-turn)**(-1 / turn) * (1 - back**n)**(1 / n)
    w[[0, -1]] = 0.
    t = np.arctan2((y - ym) / a, np.maximum(w, 0.) / a)
    return ym, a, CubicSpline(*np.array(_rising(t, np.hypot(w, y - ym))))


def _rising(t, r):
    keep = np.r_[True, np.diff(np.maximum.accumulate(t)) > 1e-5]
    return t[keep], r[keep]


def _nail_uv(skin, digit, T, c, m):
    """Parameters of the nail bed on the knit, as smooth grids
    (across, along). A disc map has no diagonal creases, and its four corners lie
    on the outline as shallow, all but invisible turns."""
    root, lip, share = NAIL_FIT[digit]
    long = skin.shape.layout.rig.long_tips.get(digit)
    if long:
        root, lip, share = long[1] / c, 1 - NAIL_REVEAL / c, long[2]
    faces, q = _tip_profile(skin, digit, T)
    centre, half = _plan(q)
    ym, a, radius = nail_outline(half, root * c, lip * c, c - lip * c, share)
    u, v = np.meshgrid(*[np.sin(np.linspace(-1, 1, m) * np.pi / 2)] * 2, indexing="ij")
    keep = .47                  # .5 is a full disc with straight corners
    x, y = u * np.sqrt(1 - keep * v * v), v * np.sqrt(1 - keep * u * u)
    r, t = np.hypot(x, y), np.arctan2(y, np.abs(x))
    # Radius of the mapped square, then of the wanted outline, along each bearing.
    k = np.linspace(0, 1, 101)
    e = np.r_[k, np.ones(201), k[::-1]], np.r_[-np.ones(101), np.linspace(-1, 1, 201), np.ones(101)]
    ex, ey = e[0] * np.sqrt(1 - keep * e[1]**2), e[1] * np.sqrt(1 - keep * e[0]**2)
    square = np.interp(t, np.arctan2(ey, ex), np.hypot(ex, ey))
    side = float(radius(0.))
    ellipse = 1 / np.hypot(np.cos(t) / side, np.sin(t) / a)
    size = ellipse + (radius(t) / square - ellipse) * r * r
    x, y = size * x, ym + size * y
    local = np.c_[(centre(y) + x).ravel(), y.ravel(), 0 * y.ravel(), 1 + 0 * y.ravel()]
    f, fu, fv, ok = _seek(skin, (local @ T.T)[:, :3], T[:3, 2], faces)
    if not ok.all():
        raise ValueError(f"{digit} nail leaves the fingertip")
    return f, fu, fv


def nail_surface(skin, digit, T, c, m=17):
    """Points and outward normals of the nail bed on the knit."""
    f, fu, fv = _nail_uv(skin, digit, T, c, m)
    p, n, _, _ = skin.at(f, fu, fv)
    return p.reshape(m, m, 3), n.reshape(m, m, 3)


def _nail(skin, digit, T, c) -> cq.Shape:
    """The film as two polynomial faces trimmed by one closed outline. A grid
    squeezed into the round outline would collapse at its corners and mesh badly."""
    p, n = nail_surface(skin, digit, T, c)
    q, m = (p - T[:3, 3]) @ T[:3, :3], n @ T[:3, :3]
    rim = np.concatenate([q[:-1, 0], q[-1, :-1], q[:0:-1, -1], q[0, :0:-1]])[:, :2]
    lo, hi = q[..., :2].min((0, 1)) - .2, q[..., :2].max((0, 1)) + .2
    outline = _loop((rim - lo) / (hi - lo))
    top, low = (_bed((q + lift * m).reshape(-1, 3), lo, hi) for lift in (NAIL_T, NAIL_SEAT))
    return place(_film(top, low, outline), T)


def _bed(g, lo, hi, d=7):
    """Bezier face x, y, z(x, y) of degree d through points, in least squares."""
    uv = (g[:, :2] - lo) / (hi - lo)
    basis = lambda t: np.stack([comb(d, k) * t**k * (1 - t)**(d - k) for k in range(d + 1)], 1)
    A = np.einsum("ki,kj->kij", basis(uv[:, 0]), basis(uv[:, 1])).reshape(len(g), -1)
    # The corners lie off the fingertip, second differences keep them calm.
    D = np.diff(np.eye(d + 1), 2, axis=0)
    I = np.eye(d + 1)
    calm = 1e-3 * np.concatenate([np.kron(D, I), np.kron(I, D)])
    z = np.linalg.lstsq(np.concatenate([A, calm]), np.r_[g[:, 2], np.zeros(len(calm))], rcond=None)[0]
    poles = TColgp_Array2OfPnt(1, d + 1, 1, d + 1)
    for i in range(d + 1):
        for j in range(d + 1):
            poles.SetValue(i + 1, j + 1, gp_Pnt(*map(float, (*(lo + (hi - lo) * (i / d, j / d)), z[i * (d + 1) + j]))))
    return Geom_BezierSurface(poles)


def _loop(uv):
    """Smooth closed curve in the unit square, counterclockwise."""
    if np.linalg.det(np.stack([uv, np.roll(uv, -1, 0)], 1)).sum() < 0:
        uv = uv[::-1]
    pts = TColgp_HArray1OfPnt2d(1, len(uv))
    for k, v in enumerate(uv.tolist()):
        pts.SetValue(k + 1, gp_Pnt2d(*v))
    fit2d = Geom2dAPI_Interpolate(pts, True, 1e-9)
    fit2d.Perform()
    return fit2d.Curve()


def _film(top, low, outline) -> cq.Solid:
    """Closed solid between two faces with the same outline and a ruled rim."""
    ends = np.linspace(outline.FirstParameter(), outline.LastParameter(), 5)
    sides = []
    for surface in (top, low):
        edges = [BRepBuilderAPI_MakeEdge(outline, surface, *map(float, ab)).Edge() for ab in zip(ends, ends[1:])]
        wire = BRepBuilderAPI_MakeWire()
        for e in edges:
            BRepLib.BuildCurve3d_s(e, 1e-6)
            wire.Add(e)
        sides.append((cq.Face(BRepBuilderAPI_MakeFace(surface, wire.Wire(), True).Face()),
                      [cq.Edge(e) for e in edges]))
    (a, ea), (b, eb) = sides
    sew = BRepBuilderAPI_Sewing(1e-4)
    for f in (a, b, *(cq.Face.makeRuledSurface(e, g) for e, g in zip(ea, eb))):
        sew.Add(f.wrapped)
    sew.Perform()
    exp = TopExp_Explorer(sew.SewedShape(), TopAbs_SHELL)
    body = ShapeFix_Solid().SolidFromShell(TopoDS.Shell_s(exp.Current()))
    BRepLib.OrientClosedSolid_s(body)
    out = cq.Solid(body)
    if not out.isValid():
        raise ValueError("nail did not close")
    return out


# --- Fingertip pads ----------------------------------------------------------
PAD_GAP = .10


def _pad(core, T, c, floor, fillet=False) -> cq.Solid:
    """Soft filler between the hard fingertip and the inside of the knit."""
    top = floor - PAD_GAP
    # Sit squarely under the thick proximal palmar pulp (y=10.0..c-8.5) so both
    # straight and curled poses avoid thin distal wedges (<0.5% STL vol error).
    y0, y1 = 10.0, max(14.5, c - 8.5)
    edges = cq.Workplane("XY", origin=(0, 0.5 * (y0 + y1), top)).rect(40, y1 - y0).extrude(-20).edges("|X and >Z")
    box = (edges.fillet(.5) if fillet else edges.chamfer(.4)).val()
    M = cq.Matrix([list(map(float, r)) for r in T[:3]])
    # The box also reaches into the next finger when they lie close, and that
    # slab can be the larger one. Keep the piece on this finger's own axis.
    pieces = core.intersect(box.transformGeometry(M)).Solids()
    pad = min(pieces, key=lambda s: abs((np.array(s.Center().toTuple()) - T[:3, 3]) @ T[:3, 0]))
    return _patched(pad)


def _patched(body, area=40.) -> cq.Solid:
    """The same solid with its faces cut into patches of up to `area` mm2.

    OCC meshes one large smooth face too coarsely, .05 mm off where .005 was asked. The
    little and thumb pads then missed the .5% volume limit of the STL export.
    """
    cut = ShapeUpgrade_ShapeDivideArea(body.wrapped)
    cut.MaxArea = area
    cut.Perform()
    fix = ShapeFix_Shape(cut.Result())      # the cut edges fail isValid without it
    fix.Perform()
    BRepLib.SameParameter_s(fix.Shape(), 1e-6, True)
    out, = cq.Shape.cast(fix.Shape()).Solids()
    if not out.isValid() or abs(out.Volume() / body.Volume() - 1) > 1e-5:
        raise ValueError("cutting the faces of a pad changed it")
    return out


# --- Drape ------------------------------------------------------------------
def _closed(body) -> bool:
    """True if the export mesh has no open edge."""
    v, f = body.copy().tessellate(.018, .15)
    _, i = np.unique(np.round([q.toTuple() for q in v], 6), axis=0, return_inverse=True)
    f = i.reshape(-1)[np.array(f)]
    f = f[(f != np.roll(f, 1, 1)).all(1)]
    e = np.sort(np.concatenate([f[:, [0, 1]], f[:, [1, 2]], f[:, [2, 0]]]), axis=1)
    return bool((np.unique(e, axis=0, return_counts=True)[1] == 2).all())


@lru_cache(maxsize=2)
def drape(rig, key):
    """Fitted shape and hollow knit body. A thumb web that creases into itself
    is tried again with another web radius, then refused."""
    for web in range(len(rig.web_fill[2]) if rig.web_fill else 1):
        shape = fit(rig, key, web=web)
        outer = solid(shape.layout.cage, shape.control)
        inner = solid(shape.layout.cage, _lining_control(shape))
        glove = _solid(_wrist_cut(_sheet(outer, inner), rig.hem))
        wall = 2 * glove.Volume() / glove.Area()        # catches a lost cavity
        if glove.isValid() and rig.side < wall < rig.knit * 1.05 and _closed(glove):
            return shape, glove
    raise ValueError(f"the knit cannot be draped in pose {key!r}")


# --- Assembly ---------------------------------------------------------------
def cover(rig: Rig, pose="neutral") -> list:
    """All A Seam parts on one mechanism release, in the requested pose."""
    if isinstance(pose, str) and (pose not in rig.sk.POSES or pose in NO_DRAPE):
        raise ValueError(f"unsupported pose {pose!r}")
    shape, glove = drape(rig, pose if isinstance(pose, str) else tuple(sorted(pose.items())))
    skin, F = Skin(shape), rig.sk.frames(pose)
    # The knit and its ink move. The cut film and bonded pads keep their
    # original tooling surfaces and placements in the fingertip frames.
    pattern = shape if shape.pattern is None else replace(shape, control=shape.pattern, lining=None)
    bed = Skin(pattern)
    core = _offset(pattern, pattern.thickness + .05)

    def part(name, link, body, material, process, color, **meta):
        return rig.part(f"balanced_{name}", link, body, material, process, color, "balanced",
                        {"pose_specific": True, "profile": rig.name, **meta})

    parts = [part("glove", "palm", glove, KNIT_NAME, "textile", WHITE, deformable=True,
                  wall_mm=rig.knit, side_wall_mm=rig.side, note="One knitted item, geometric drape per pose")]
    for digit in DIGITS:
        T = F[END[digit]]
        parts.append(part(f"{digit}_nail", END[digit], _nail(bed, digit, T, rig.sk.lengths(digit)[2]),
                          "White satin PETG", "print", NAIL, deformable=False,
                          fixing="flexible adhesive on the knit"))
        if rig.tip_floor is not None:
            # What the pad rests on: the little tip sits .5 mm higher, and the
            # thumb has its own cast sole down to -6.60, not the hard -6.20.
            fl = rig.tip_floor + {"little": .5, "thumb": -.4}.get(digit, 0.)
            pad = _pad(core, T, rig.sk.lengths(digit)[2], fl, fillet=(digit == "thumb"))
            parts.append(part(f"{digit}_pad", END[digit], pad, TPU, "print", PAD, deformable=True,
                              fixing="bonded inside the knit fingertip"))
    for name, (link, f, u, v) in _dot_sites(rig).items():
        parts.append(part(f"dots_{name}", link, _dots(skin, f, u, v), "White silicone ink",
                          "cast", GRIP, deformable=True, dots=len(f), pitch_mm=PITCH,
                          height_mm=DOT_H))
    parts.append(part("cuff", "palm", rig.cuff(), TPU, "print", PAD, deformable=True))
    return parts


def build(pose="neutral") -> list:
    return cover(RIG, pose)
