"""Trial keeper for the four thumb CMC wires: a low bridge on the thumb MCP motor back.

The wires leave their clamp on that back and cross its rim in one narrow fan. The bridge
stands on the back beside the fan and its roof stops them lifting there. Everything is in
the drive frame of `thumb_mcp`, mm and degrees. Nothing in slim imports this file.

The feet stand on the .50 mm foil envelope of the tap, which is an assumed allowance. Real
pads are not modelled, so whether that land is free, and how to fix the feet, is open.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from slim.wiring import routes

MOTOR = 'thumb_mcp'
FLOOR = routes.REAR + routes.TERM           # 10.05, top of the foil envelope


@dataclass(frozen=True)
class Bridge:
    middle: float = 195.    # direction of the roof's middle from local +Y toward +Z
    near: float = 5.75      # inner straight edge of the roof, from the motor axis
    rim: float = 7.8        # outer edge, inside the 7.95 seat passage
    under: float = 10.88    # roof underside, 0.20 over a clamped jacket
    roof: float = .25
    feet: tuple = ((158.5, 7.05), (232.5, 6.85))     # direction of each foot, and its inner edge
    foot: float = 1.        # foot width along the rim

    @property
    def top(self):
        return self.under + self.roof

    def reach(self):
        """Roof ends along the roof, flush with the outer sides of the feet."""
        side = [self.rim * np.sin(np.radians(d - self.middle)) for d, _ in self.feet]
        return side[0] - self.foot / 2, side[1] + self.foot / 2


def _axes(deg):
    a = np.radians(deg)
    u = np.array([0., np.cos(a), np.sin(a)])
    return u, np.array([0., -u[2], u[1]])


@dataclass(frozen=True, eq=False)
class Convex:
    """Block with flat faces and one round rim, for the rod solver. Outside distance is
    exact off one face or a square edge and close elsewhere."""
    frame: np.ndarray
    normals: np.ndarray
    levels: np.ndarray
    rim: float

    def gap(self, x):
        R, o = self.frame[:3, :3], self.frame[:3, 3]
        p = (x - o) @ R
        rho = np.maximum(np.hypot(p[:, 1], p[:, 2]), 1e-9)
        out = np.stack([0 * rho, p[:, 1] / rho, p[:, 2] / rho], 1)
        d = np.concatenate([p @ self.normals.T - self.levels, (rho - self.rim)[:, None]], 1)
        n = np.concatenate([np.broadcast_to(self.normals, (len(p), *self.normals.shape)), out[:, None]], 1)
        pos = np.maximum(d, 0)
        size = np.linalg.norm(pos, axis=1)
        worst = d.argmax(1)
        g = np.where((size > 0)[:, None], np.einsum('ij,ijk->ik', pos, n), n[np.arange(len(p)), worst])
        g /= np.maximum(np.linalg.norm(g, axis=1), 1e-9)[:, None]
        return np.where(size > 0, size, d.max(1)), g @ R.T


def _faces(deg):
    u, v = _axes(deg)
    ex = np.array([1., 0, 0])
    return np.stack([ex, -ex, -u, v, -v])


def _blocks(b: Bridge):
    """(faces, levels) of roof and feet. The roof is made 2 mm deep for the solver only."""
    lo, hi = b.reach()
    out = [(_faces(b.middle), np.array([-b.under, b.under + 2., -b.near, hi, -lo]))]
    for deg, near in b.feet:
        out.append((_faces(deg), np.array([-FLOOR, b.under, -near, b.foot / 2, b.foot / 2])))
    return out


def obstacles(b: Bridge = Bridge(), name='thumb_cmc'):
    """Functions of the joint angle for `model.sweep(extra=...)`: roof, upper foot, lower foot."""
    return [lambda q, n=n, w=w: Convex(routes._relative(name, float(q)), n, w, b.rim) for n, w in _blocks(b)]


def solid(b: Bridge = Bridge(), ease=.12):
    """The part itself. The two long roof edges the wires can reach are rounded."""
    import cadquery as cq

    def block(deg, near, lo, hi, x0, x1):
        u, v = _axes(deg)
        p = cq.Plane(origin=tuple(-x0 * np.array([1., 0, 0])), xDir=tuple(v), normal=(-1, 0, 0))
        s = np.sign(np.dot(p.yDir.toTuple(), u))
        return cq.Workplane(p).center((lo + hi) / 2, s * (near + 5.)).rect(hi - lo, 10.).extrude(x1 - x0).intersect(rim)
    back = cq.Plane(origin=(-FLOOR + 1, 0, 0), xDir=(0, 1, 0), normal=(-1, 0, 0))
    rim = cq.Workplane(back).circle(b.rim).extrude(4)
    lo, hi = b.reach()
    # Round each long edge on its own simple solid. The roof's ends taper to nothing.
    disc = cq.Workplane(back).workplane(offset=b.under - FLOOR + 1).circle(b.rim).extrude(b.roof)
    bar = cq.Workplane(cq.Plane(origin=(-b.under, 0, 0), xDir=tuple(_axes(b.middle)[1]), normal=(-1, 0, 0)))
    s = np.sign(np.dot(bar.plane.yDir.toTuple(), _axes(b.middle)[0]))
    bar = bar.center((lo + hi) / 2, s * (b.near + 5.)).rect(hi - lo, 10.).extrude(b.roof)
    if ease:
        disc = disc.faces('>X').edges().fillet(ease)
        u = _axes(b.middle)[0] * b.near
        bar = bar.edges(cq.selectors.NearestToPointSelector((-b.under, *(u + _axes(b.middle)[1] * (lo + hi) / 2)[1:]))).fillet(ease)
    roof = disc.intersect(bar)
    for deg, near in b.feet:
        roof = roof.union(block(deg, near, -b.foot / 2, b.foot / 2, FLOOR, b.top).intersect(
            block(b.middle, b.near - 1., lo, hi, FLOOR, b.top)))
    return roof.clean().val()
