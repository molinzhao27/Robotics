"""Conformal natural nail plates for the Pearl organic skin.

Each nail is a thin closed B-spline solid that lies on the solved fingertip
surface itself, so it carries the finger's own transverse arch. The outline is
one smooth squoval, broad at the fold and following the fingertip to a free
edge just behind the lip. It adds no reach.
"""
from __future__ import annotations

import cadquery as cq
import numpy as np
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeFace, BRepBuilderAPI_Sewing
from OCP.BRepLib import BRepLib
from OCP.Geom import Geom_BSplineSurface
from OCP.ShapeFix import ShapeFix_Solid
from OCP.TColgp import TColgp_Array2OfPnt
from OCP.TColStd import TColStd_Array1OfInteger, TColStd_Array1OfReal
from OCP.TopAbs import TopAbs_SHELL
from OCP.TopExp import TopExp_Explorer
from OCP.TopoDS import TopoDS
from OCP.gp import gp_Pnt
from scipy.interpolate import BSpline, make_interp_spline
from scipy.spatial import cKDTree

from .organic_shape import DIGITS, _labels

NAIL_COLOR = "#F7F4EE"          # satin warm white vs matte white skin

# Per digit:
#   width_frac : share of the full skin width covered at the middle of the nail
#   length     : fold to free edge on the midline, middle finger from Panel A
#   tip_inset  : free edge behind the lip
#   embed      : bond line, the underside otherwise lies on the skin itself
#   crown      : proud height, never above the approved 0.14
SPECS = {
    "index":  dict(width_frac=0.80, length=15.4, tip_inset=0.65, embed=0.02, crown=0.14),
    "middle": dict(width_frac=0.80, length=16.7, tip_inset=0.69, embed=0.02, crown=0.14),
    "ring":   dict(width_frac=0.80, length=14.8, tip_inset=0.65, embed=0.02, crown=0.14),
    "little": dict(width_frac=0.80, length=12.9, tip_inset=0.60, embed=0.02, crown=0.14),
    "thumb":  dict(width_frac=0.80, length=17.6, tip_inset=0.95, embed=0.02, crown=0.14),
}
BEND = .78                      # 1 is a rim with no angle at all
SIDE = 1.2                      # least skin left beside a plate, in plan
SOFT = 8                        # how sharply the plate turns in to keep it
GRID = 21                       # points each way across a plate


def _bernstein(t):
    B = np.stack([(1 - t)**3, 3*t*(1 - t)**2, 3*t*t*(1 - t), t**3], -1)
    D = np.stack([-3*(1 - t)**2, 3*(1 - t)*(1 - 3*t), 3*t*(2 - 3*t), 3*t*t], -1)
    return B, D


class _Dorsum:
    """The skin's own patches over one fingertip, solved for height at (x, y)."""

    def __init__(self, s, d, frame, m=6):
        cage, lab = s.layout.cage, _labels(s.layout)
        face = np.flatnonzero(lab[cage.quads].max(1) == d)
        R, o = frame[:3, :3], frame[:3, 3]
        self.net = ((cage.bezier @ s.control).reshape(-1, 4, 4, 3)[face] - o) @ R
        t = (np.arange(m) + .5) / m
        u, v = (x.ravel() for x in np.meshgrid(t, t, indexing="ij"))
        f = np.repeat(np.arange(len(face)), m * m)
        u, v = np.tile(u, len(face)), np.tile(v, len(face))
        self.points, self.normals = self.at(f, u, v)[:2]
        self.f, self.u, self.v = f, u, v
        up = (self.points[:, 1] > 3.) & (self.normals[:, 2] > .12)
        self.top = np.flatnonzero(up)
        self.tree = cKDTree(self.points[up][:, :2])

    def at(self, f, u, v):
        (Bu, Du), (Bv, Dv) = _bernstein(u), _bernstein(v)
        b = self.net[f]
        P = np.einsum("ni,nj,nijk->nk", Bu, Bv, b)
        U, V = np.einsum("ni,nj,nijk->nk", Du, Bv, b), np.einsum("ni,nj,nijk->nk", Bu, Dv, b)
        N = np.cross(U, V)
        return P, N / np.maximum(np.linalg.norm(N, axis=1)[:, None], 1e-12), U, V

    def height(self, xy, tries=28):
        """Exact points and normals above (x, y), by Newton steps on the patches."""
        best = np.full(len(xy), np.inf)
        P, N = np.zeros((len(xy), 3)), np.zeros((len(xy), 3))
        near = self.top[self.tree.query(xy, k=tries)[1]]
        for k in range(tries):
            i = near[:, k]
            f, u, v = self.f[i], self.u[i].copy(), self.v[i].copy()
            for turn in range(14):          # may run past an edge, but not finish there
                pad = .15 if turn < 7 else 0.
                p, _, U, V = self.at(f, u, v)
                r = xy - p[:, :2]
                det = U[:, 0] * V[:, 1] - U[:, 1] * V[:, 0]
                det = np.where(np.abs(det) < 1e-9, 1e-9, det)
                u = np.clip(u + (r[:, 0] * V[:, 1] - r[:, 1] * V[:, 0]) / det, -pad, 1. + pad)
                v = np.clip(v + (U[:, 0] * r[:, 1] - U[:, 1] * r[:, 0]) / det, -pad, 1. + pad)
            p, n = self.at(f, u, v)[:2]
            miss = np.linalg.norm(p[:, :2] - xy, axis=1) + 1e3 * (n[:, 2] <= 0)
            hit = miss < best - 1e-9
            best[hit], P[hit], N[hit] = miss[hit], p[hit], n[hit]
        if best.max() > .02:
            raise ValueError(f"nail outline leaves the fingertip by {best.max():.2f} mm")
        return P, N

    def half_widths(self, y):
        """Plan silhouette of the fingertip, (low, high) X at each y."""
        t = np.linspace(0., 1., 13)
        u, v = (x.ravel() for x in np.meshgrid(t, t, indexing="ij"))
        f = np.repeat(np.arange(len(self.net)), len(u))
        q, out = self.at(f, np.tile(u, len(self.net)), np.tile(v, len(self.net)))[0], []
        for a in y:
            near = q[np.abs(q[:, 1] - a) < .3]
            out.append((near[:, 0].min(), near[:, 0].max()))
        return np.array(out).T


def _bspline_face(grid):
    """Cubic B-spline face through every point of an (nu, nv, 3) grid."""
    ku, kv = min(3, grid.shape[0] - 1), min(3, grid.shape[1] - 1)
    su = make_interp_spline(np.linspace(0, 1, grid.shape[0]), grid, k=ku, axis=0)
    sv = make_interp_spline(np.linspace(0, 1, grid.shape[1]), np.moveaxis(su.c, 1, 0), k=kv, axis=0)
    net = np.moveaxis(sv.c, 0, 1)
    pts = TColgp_Array2OfPnt(1, net.shape[0], 1, net.shape[1])
    for i in range(net.shape[0]):
        for j in range(net.shape[1]):
            pts.SetValue(i + 1, j + 1, gp_Pnt(*map(float, net[i, j])))

    def knots(t):
        value, count = np.unique(t, return_counts=True)
        k, m = TColStd_Array1OfReal(1, len(value)), TColStd_Array1OfInteger(1, len(value))
        for i, (a, b) in enumerate(zip(value, count)):
            k.SetValue(i + 1, float(a))
            m.SetValue(i + 1, int(b))
        return k, m

    (uk, um), (vk, vm) = knots(su.t), knots(sv.t)
    return BRepBuilderAPI_MakeFace(Geom_BSplineSurface(pts, uk, vk, um, vm, ku, kv), 1e-6).Face()


def _fair(grid, spans=4):
    """Least squares surface of a few wide spans through a grid. The polished
    top must not print the seams of the skin patches under it."""
    t = np.linspace(0., 1., len(grid))
    k = np.r_[[0.] * 4, np.linspace(0., 1., spans + 1)[1:-1], [1.] * 4]
    B = BSpline.design_matrix(t, k, 3).toarray()
    A = B @ np.linalg.pinv(B)
    return np.einsum("ai,bj,ijk->abk", A, A, grid)


def _solid_from_grids(top, bot, sew=1e-4) -> cq.Solid:
    """Sew top, bottom, and 4 side ruled B-spline faces into a closed solid."""
    # Ensure outward orientation: top has +normal, bottom flipped, 4 sides connect them.
    side_u0 = np.stack([bot[0, :], top[0, :]], axis=0)
    side_u1 = np.stack([top[-1, :], bot[-1, :]], axis=0)
    side_v0 = np.stack([top[:, 0], bot[:, 0]], axis=1)
    side_v1 = np.stack([bot[:, -1], top[:, -1]], axis=1)
    faces = [
        _bspline_face(top),
        _bspline_face(bot[::-1, :]),
        _bspline_face(side_u0),
        _bspline_face(side_u1),
        _bspline_face(side_v0),
        _bspline_face(side_v1),
    ]
    sewing = BRepBuilderAPI_Sewing(sew)
    for f in faces:
        sewing.Add(f)
    sewing.Perform()
    if sewing.NbFreeEdges() or sewing.NbMultipleEdges():
        raise ValueError(f"open nail solid: {sewing.NbFreeEdges()} free, "
                         f"{sewing.NbMultipleEdges()} multiple edges")
    exp = TopExp_Explorer(sewing.SewedShape(), TopAbs_SHELL)
    shell = TopoDS.Shell_s(exp.Current())
    body = ShapeFix_Solid().SolidFromShell(shell)
    BRepLib.OrientClosedSolid_s(body)
    res = cq.Solid(body)
    if not res.isValid():
        raise ValueError("nail solid failed OCCT validity")
    return res


def _outline(u, v, half, reach, taper=.17, fold=.75, edge=.785):
    """Smooth map of a square on to a squoval plate, v = 1 is the free edge.

    The rim is a rounded square with no corner angle, and the lines inside stay
    smooth, so the plate shows no ripple. ``fold`` and ``edge`` are the diagonal
    points at the two ends, the fold is the rounder one.
    """
    corner = .5 * (fold + edge) + .5 * (edge - fold) * np.sin(.5 * np.pi * v)
    c = 1. - corner
    # At m = corner / c the rim would run straight through the corner and leave
    # the surface singular there, so meshes grow slivers. Keep a few degrees.
    m = BEND * corner / c
    x, y = u * (1 - c * np.abs(v)**m), v * (1 - c * np.abs(u)**m)
    return half * x * (1 - taper * np.clip(y, 0., 1.)**2), reach * y


def build_nails(hand, pose, cage, C, s, Part) -> list:
    """All five plates on the posed skin."""
    F = hand.skeleton.frames(pose)
    t = np.linspace(-1., 1., GRID)
    uu, vv = np.meshgrid(t, t, indexing="ij")
    rim = 1 - (1 - uu**10) * (1 - vv**10)           # 1 on the edge, 0 well inside
    out = []
    for d, digit in enumerate(DIGITS):
        spec = SPECS[digit]
        frame = F["thumb_ip" if digit == "thumb" else f"{digit}_dip"]
        R, o = frame[:3, :3], frame[:3, 3]
        tip = _Dorsum(s, d, frame)
        end = hand.skeleton.lengths(digit)[2] - spec["tip_inset"]
        length = spec["length"]
        middle, reach = end - .5 * length, .5 * length
        lo, hi = tip.half_widths([middle])
        tip_w, centre = float(hi[0] - lo[0]), .5 * float(lo[0] + hi[0])
        nail_w = tip_w * spec["width_frac"]

        # Drawn a little wider, so the limit below leaves exactly nail_w here.
        share = nail_w / (tip_w - 2 * SIDE)
        drawn = .5 * nail_w / (1 - share**SOFT)**(1 / SOFT)
        x, y = _outline(uu, vv, drawn, reach)
        # Skin shows on both sides up to the free edge. The axis follows the tip.
        ys = np.linspace(middle - reach, end, 24)
        lo, hi = tip.half_widths(ys)
        rim_x, rim_y = x[-1], y[-1]                         # one side edge, fold to tip
        room = np.interp(middle + rim_y, ys, .5 * (hi - lo)) - SIDE
        t1 = np.clip((ys - middle) / reach, 0., 1.)
        bend = np.linalg.lstsq(np.stack([t1**2, t1**3], 1), .5 * (lo + hi) - centre, rcond=None)[0]
        t1 = np.clip(y / reach, 0., 1.)
        x = x / (1 + (rim_x / room)**SOFT)**(1 / SOFT)      # whole rows, so the grid stays even
        xy = np.stack([centre + bend[0] * t1**2 + bend[1] * t1**3 + x, middle + y], -1).reshape(-1, 2)
        P, N = (q.reshape(GRID, GRID, 3) for q in tip.height(xy))

        # A constant plate with a softly rolled rim, a little thinner at the fold.
        fold = np.clip(-y / reach, 0., 1.)
        h = spec["crown"] * (1 - .30 * rim) * (1 - .25 * fold**2)
        # Fair the height only. The rim stays square over the edge below it.
        lift = np.einsum("abk,abk->ab", _fair(P + h[..., None] * N) - P, N)
        top = P + np.clip(lift, .6 * h, 1.3 * h)[..., None] * N
        bottom = P - spec["embed"] * N
        body = _solid_from_grids(top @ R.T + o, bottom @ R.T + o)
        out.append(Part(
            f"organic_nail_{digit}", "palm", body,
            "Satin warm-white nail plate (thin bonded TPU/PC or in-mold satin zone)",
            "cast", NAIL_COLOR, "organic", {
                "render": "nail",
                "pose": pose if isinstance(pose, str) else "custom",
                "digit": digit,
                "deformable": True,
                "dorsal_tip_width_mm": round(tip_w, 2),
                "nail_width_mm": round(nail_w, 2),
                "nail_length_mm": round(length, 2),
                "width_ratio": round(nail_w / tip_w, 3),
                "aspect_ratio": round(length / nail_w, 2),
                "proud_free_edge_mm": spec["crown"],
            }))
    return out
