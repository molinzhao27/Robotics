"""Static press on the guard: brick elements, linear material, one-way contact.

The foot under the screw is held. The tab, palm land, distal post and shoulder
ribs only push back once their gap closes. The cheek is treated as rigid. A sizing screen, not
a strength rating.
"""
from __future__ import annotations

import numpy as np
import scipy.sparse as sp
import trimesh
from scipy.linalg import solve_triangular
from scipy.optimize import nnls
from scipy.sparse.linalg import splu
from scipy.spatial import cKDTree

from slim import links
from slim.wiring import routes
from . import core

E_PETG, NU = 1600., .38         # MPa, assumed low for a printed part


def mesh(shape, tol=.02) -> trimesh.Trimesh:
    v, f = shape.tessellate(tol, .1)
    return trimesh.Trimesh([p.toTuple() for p in v], f)


def _brick(h, E, nu):
    """Unit brick stiffness with incompatible bending modes condensed out."""
    c = np.array([(i, j, k) for i in (-1, 1) for j in (-1, 1) for k in (-1, 1)], float)
    lam, mu = E * nu / (1 + nu) / (1 - 2 * nu), E / 2 / (1 + nu)
    D = np.zeros((6, 6)); D[:3, :3] = lam; D[range(3), range(3)] += 2 * mu; D[range(3, 6), range(3, 6)] = mu

    def strain(g):
        B = np.zeros((6, 3 * len(g)))
        for n, (x, y, z) in enumerate(g):
            B[:, 3*n:3*n+3] = [(x, 0, 0), (0, y, 0), (0, 0, z), (y, x, 0), (0, z, y), (z, 0, x)]
        return B
    K = np.zeros((33, 33)); a = 1 / np.sqrt(3)
    for p in c * a:
        g = np.array([[c[n, d] * np.prod([1 + c[n, e] * p[e] for e in range(3) if e != d]) / 8
                       for d in range(3)] for n in range(8)])
        g = np.vstack((g, np.diag(-2 * p))) * 2 / h
        B = strain(g); K += B.T @ D @ B * (h / 2) ** 3
    centre = strain(c / 8 * 2 / h)
    return K[:24, :24] - K[:24, 24:] @ np.linalg.solve(K[24:, 24:], K[24:, :24]), D @ centre, c


class Model:
    def __init__(self, h=.25, E=E_PETG, shape=None):
        shape = core.guard() if shape is None else shape
        box = shape.BoundingBox()
        # Line the grid up with the outer face so the wall keeps its true thickness.
        lo = np.array([box.xmin, box.ymin, box.zmin]); hi = np.array([box.xmax, box.ymax, box.zmax])
        n = np.ceil((hi - lo) / h - 1e-6).astype(int)
        ax = [lo[i] + h * (np.arange(n[i]) + .5) for i in range(3)]
        yy, zz = np.meshgrid(ax[1], ax[2], indexing='ij')
        o = np.c_[np.full(yy.size, lo[0] - 5.), yy.ravel() + 1.3e-4, zz.ravel() + 1.7e-4]
        pts, ray, _ = mesh(shape).ray.intersects_location(o, np.tile([1., 0, 0], (len(o), 1)))
        fill = np.zeros((n[0], len(o)), bool)
        for r in np.unique(ray):
            x = np.unique(np.round(np.sort(pts[ray == r, 0]), 5))
            for a, b in zip(x[::2], x[1::2]):
                fill[(ax[0] > a) & (ax[0] < b), r] = True
        cells = np.argwhere(fill.reshape(n))
        Ke, self.S, c = _brick(h, E, NU)
        corner = ((c + 1) / 2).astype(int)
        ids = (cells[:, None] + corner[None]).reshape(-1, 3)
        uniq, inv = np.unique(ids, axis=0, return_inverse=True)
        self.h, self.cells, self.elem = h, cells, inv.reshape(-1, 8)
        self.x = lo + h * uniq
        dof = (3 * self.elem[:, :, None] + np.arange(3)).reshape(len(cells), 24)
        self.dof = dof
        N = 3 * len(uniq)
        K = sp.coo_matrix((np.tile(Ke.ravel(), len(cells)),
                           (np.repeat(dof, 24, 1).ravel(), np.tile(dof, (1, 24)).ravel())), (N, N)).tocsc()
        x, y, z = self.x.T
        at = lambda X: abs(x - X) < .51 * h
        deep = x > x.max() - .1 * h
        foot = deep & (z < 0)
        self.free = np.repeat(~foot, 3)
        tab = deep & (z > 0)
        # Everything else touches the cheek along its normal, where cheek exists. No friction.
        used = np.bincount(self.elem.ravel(), minlength=len(uniq))
        row = np.round((y - y.min()) / h).astype(int) % 2 == 0      # every other row is enough
        skin, clear = (used < 8) & row, abs(y - core.SCREW_Y) > links.CHEEK_THROAT_R
        cx, cz = links.REAR + 3.2, np.sign(z) * (links.TOP - 3.2)
        dx, dz = cx - x, np.where(abs(z) > abs(cz), cz - z, 0.)
        far = np.hypot(dx, dz)
        near = np.where(skin & clear & (abs(far - 3.2 - core.FIT) < .6 * h) & (x < core.HOOK_X + .1 * h))[0]
        n = np.c_[dx, 0 * dx, dz][near] / far[near, None]
        solid = mesh(links._cheek(core.JOINT, core.TARGET))
        there = solid.contains(self.x[near] + n * (far[near, None] - 3.2 + .3))
        near, n = near[there], n[there]
        # The foot also meets the wall of its screw throat.
        fy, fz = y - core.SCREW_Y, z + core.SCREW_Z
        rad = np.hypot(fy, fz)
        bore = np.where(skin & (abs(rad - core.TAB) < .6 * h) & (fz > -.2) & (x > links.REAR + .3) & (z < 0))[0]
        tab = np.where(tab)[0]
        self.contact = np.r_[tab, near, bore]
        self.kind = np.r_[0 * tab, np.where(z[near] < 0, 1, np.where(y[near] > 33., 2, 3)), 0 * bore + 4]
        self.gap = np.where(self.kind == 0, 0., core.FIT)
        into = np.r_[np.tile([1., 0., 0.], (len(tab), 1)), n,
                     np.c_[0 * bore, fy[bore], fz[bore]] / rad[bore, None]]
        self.map = np.cumsum(self.free) - 1
        self.lu = splu(K[self.free][:, self.free], permc_spec='MMD_AT_PLUS_A', options={'SymmetricMode': True})
        m = len(self.contact)
        rows = self.map[3 * self.contact[:, None] + np.arange(3)]
        self.R = sp.csr_matrix((into.ravel(), (rows.ravel(), np.repeat(np.arange(m), 3))), (self.free.sum(), m))
        self.G = self.lu.solve(self.R.toarray()); self.C = self.R.T @ self.G
        # Each contact node also squashes about 2 mm of printed cheek under its own area.
        self.C[np.diag_indices(m)] += 2. / (E * 2 * h * h)
        self.C = (self.C + self.C.T) / 2
        self.L = np.linalg.cholesky(self.C)
        self.N = N
        self.inner = at(core.INNER)

    def press(self, y, z, force, dy=8., dz=8.):
        """Even +X push on a rectangle of the outer face. Returns a result dict."""
        x, yy, zz = self.x.T
        k = (x < x.min() + .1 * self.h) & (abs(yy - y) <= dy / 2 + 1e-6) & (abs(zz - z) <= dz / 2 + 1e-6)
        f = np.zeros(self.N); f[3 * np.where(k)[0]] = force / k.sum()
        u = self.lu.solve(f[self.free])
        v = self.R.T @ u - self.gap                 # press past each land if it gave no push back
        # Push back is never negative: minimise r.C.r/2 - v.r over r >= 0.
        r, _ = nnls(self.L.T, solve_triangular(self.L, v, lower=True), maxiter=20 * len(v))
        assert (v - self.C @ r).max() < 1e-6
        full = np.zeros(self.N); full[self.free] = u - self.G @ r
        s = full[self.dof] @ self.S.T
        vm = np.sqrt(((s[:, 0]-s[:, 1])**2 + (s[:, 1]-s[:, 2])**2 + (s[:, 2]-s[:, 0])**2) / 2
                     + 3 * (s[:, 3:]**2).sum(1))
        return dict(u=full.reshape(-1, 3), stress=float(np.percentile(vm, 99.9)),
                    lands=[round(float(r[self.kind == i].sum()), 2) for i in range(5)])

    def dip(self, result, footprint=None):
        """Largest inward move of the inner face, over the swept wires if given."""
        k = self.inner.copy()
        if footprint is not None:
            k &= footprint(self.x[:, 1], self.x[:, 2])
        return float(result['u'][k, 0].max())


def swept_mask(margin=.35, step=.5):
    """True where a point (y, z) lies over any swept wire, plus a small margin."""
    pts = np.concatenate([p[:, 1:] for _, _, p in core.sweep(mcp=np.arange(-5., 95.1, 5.), pip=(0., 55., 110.))])
    pts = pts[(pts[:, 0] > core.Y0 - 1) & (pts[:, 0] < core.Y1 + 1)]
    tree = cKDTree(pts)
    return lambda y, z: tree.query(np.c_[y, z])[0] <= routes.OD / 2 + margin


def force_to_touch(model, y, z, mask, top=60., **patch):
    """Force that closes the air gap over the swept wires, or `top` if it never does."""
    lo, hi = 0., top
    if model.dip(model.press(y, z, top, **patch), mask) < core.GAP:
        return top
    while hi - lo > .25:
        mid = (lo + hi) / 2
        lo, hi = (mid, hi) if model.dip(model.press(y, z, mid, **patch), mask) < core.GAP else (lo, mid)
    return lo
