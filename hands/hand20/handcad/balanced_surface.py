"""Closed quad cages to smooth, untrimmed NURBS solids for the A Seam knit.

Forked from the Pearl cover kernel (organic_surface.py) so that the two covers
can be revised separately. Merge them once both are settled.

A cage vertex layout is evaluated as a Catmull-Clark style surface using the
bicubic patch construction of Loop and Schaefer (2008). Regular quads give
exact uniform cubic B-splines. The few patches at extraordinary vertices meet
position exactly and tangent planes closely. Rectangular runs of quads are
merged to single B-spline faces, so the STEP file holds a few hundred smooth
faces and no triangles.
"""
from __future__ import annotations

from collections import defaultdict

import cadquery as cq
import numpy as np
import scipy.sparse as sp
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


class Cage:
    """Connectivity of an oriented, closed or open quad mesh."""

    def __init__(self, quads, count):
        self.quads = np.asarray(quads, dtype=int)
        self.n = int(count)
        self.edge = {}
        for f, q in enumerate(self.quads):
            for k in range(4):
                key = (int(q[k]), int(q[(k + 1) % 4]))
                if key in self.edge:
                    raise ValueError(f"edge {key} is used twice in one direction")
                self.edge[key] = (f, k)
        self.boundary = [e for e in self.edge if e[::-1] not in self.edge]
        self.valence = np.zeros(self.n, dtype=int)
        np.add.at(self.valence, self.quads.ravel(), 1)
        self.bezier = self._bezier()
        # A limit position is the shared corner of its surrounding patches.
        rows = np.full(self.n, -1)
        for f, q in enumerate(self.quads):
            rows[q] = 16 * f + np.array([0, 12, 15, 3])
        self.limit = self.bezier[rows]

    # Bezier point i,j of a face runs v0->v1 along i and v0->v3 along j.
    def _bezier(self):
        F, q = len(self.quads), self.quads
        corner_inner = (5, 9, 10, 6)  # 4*i+j of the interior point at v0..v3
        rows, cols, vals = [], [], []
        n = self.valence[q].astype(float)
        for k in range(4):
            w = n[:, k] + 5
            for d, c in ((0, n[:, k]), (1, np.full(F, 2.)), (3, np.full(F, 2.)), (2, np.ones(F))):
                rows.append(np.arange(F) * 4 + k)
                cols.append(q[:, (k + d) % 4])
                vals.append(c / w)
        I = sp.csr_matrix((np.concatenate(vals), (np.concatenate(rows), np.concatenate(cols))),
                          shape=(4 * F, self.n))
        if self.boundary:
            raise ValueError("the cage must be closed")
        # vertex corners
        flat = q.ravel()
        V = sp.csr_matrix((1. / self.valence[flat], (flat, np.arange(4 * F))),
                          shape=(self.n, 4 * F)) @ I
        # Edge points: mean of the two interior points beside each edge end.
        er, ec = [], []
        for f in range(F):
            for k in range(4):
                g, m = self.edge[(int(q[f, (k + 1) % 4]), int(q[f, k]))]
                # end at vertex k, then end at vertex k+1
                er += [8 * f + 2 * k, 8 * f + 2 * k, 8 * f + 2 * k + 1, 8 * f + 2 * k + 1]
                ec += [4 * f + k, 4 * g + (m + 1) % 4, 4 * f + (k + 1) % 4, 4 * g + m]
        E = sp.csr_matrix((np.full(len(er), .5), (er, ec)), shape=(8 * F, 4 * F)) @ I
        stack = sp.vstack([I, V, E]).tocsr()
        order = np.empty((F, 16), dtype=int)
        base = np.arange(F)
        for k, slot in enumerate(corner_inner):
            order[:, slot] = 4 * base + k
        for k, slot in enumerate((0, 12, 15, 3)):
            order[:, slot] = 4 * F + q[:, k]
        edge_slots = ((4, 8), (13, 14), (11, 7), (2, 1))
        for k, (a, b) in enumerate(edge_slots):
            order[:, a] = 4 * F + self.n + 8 * base + 2 * k
            order[:, b] = 4 * F + self.n + 8 * base + 2 * k + 1
        return self._join(stack[order.ravel()], corner_inner, edge_slots)

    def _join(self, B, inner, edge_slots):
        """Make the patches around an irregular vertex share tangent planes.

        A spoke keeps one plane along its length if the derivatives leaving it
        on both sides add up to (a0 (1 - t) - a1 t) times its own tangent, with
        a = 2 cos(2 pi / valence) at each end. The first edge points are flattened
        to their first harmonic, then the inner points solve that condition."""
        a = 2 * np.cos(2 * np.pi / self.valence)
        a[self.valence == 4] = 0.
        fans = []
        for v in np.flatnonzero(self.valence != 4):
            f, k = next((f, int(np.flatnonzero(q == v)[0])) for f, q in enumerate(self.quads) if v in q)
            fan = []
            while not fan or fan[0] != (f, k):
                fan.append((f, k))
                f, k = self.edge[(int(v), int(self.quads[f][k - 1]))]
            fans.append((v, fan))

        def replace(rows):
            keep = np.ones(B.shape[0])
            keep[list(rows)] = 0.
            r, c, w = zip(*((r, c, w) for r, t in rows.items() for c, w in t))
            return sp.diags(keep) + sp.csr_matrix((w, (r, c)), shape=(B.shape[0],) * 2)

        def spoke(fan, j):
            """Bezier rows v, E1, E2, w along spoke j, and E1, E2 seen from behind."""
            (f, k), (g, m) = fan[j], fan[j - 1]
            near, far = edge_slots[k]
            far_b, near_b = edge_slots[m - 1]
            corner = (0, 12, 15, 3)
            return (16*f + corner[k], 16*f + near, 16*f + far, 16*f + corner[(k + 1) % 4],
                    16*g + near_b, 16*g + far_b)

        rows = {}
        for v, fan in fans:
            n = len(fan)
            S = [spoke(fan, j) for j in range(n)]
            for j, (_, e1, e2, w, b1, b2) in enumerate(S):
                turn = 2 / n * np.cos(2 * np.pi * (j - np.arange(n)) / n)
                rows[e1] = rows[b1] = [(S[l][1], turn[l]) for l in range(n)] + [(S[j][0], 1.)]
                f, k = fan[j]
                if self.valence[self.quads[f][(k + 1) % 4]] == 4:
                    h = 1 - a[v] / 6
                    rows[e2] = rows[b2] = [(e2, 1 / h), (w, -a[v] / 6 / h)]
        B = replace(rows) @ B
        rows = {}
        for v, fan in fans:
            n = len(fan)
            ring = np.eye(n) + np.roll(np.eye(n), 1, 0)      # inner points beside each spoke
            fix = np.linalg.pinv(ring)
            own = [16*f + inner[k] for f, k in fan]
            for i in range(n):
                terms = [(own[l], float(i == l) - fix[i] @ ring[:, l]) for l in range(n)]
                for j in range(n):
                    c, e1, e2, *_ = spoke(fan, j)
                    f, k = fan[j]
                    a0, a1 = a[v], a[self.quads[f][(k + 1) % 4]]
                    terms += [(e1, fix[i, j] * (2 - 2 * a0 / 3 - a1 / 3)),
                              (e2, fix[i, j] * 2 * a0 / 3), (c, fix[i, j] * a1 / 3)]
                rows[own[i]] = terms
        return (replace(rows) @ B).tocsr()

    def sampler(self, m=3):
        """Linear maps from cage to surface points and tangents, m x m per quad."""
        u = (np.arange(m) + .5) / m
        B = np.stack([(1 - u)**3, 3*u*(1 - u)**2, 3*u*u*(1 - u), u**3], 1)
        D = np.stack([-3*(1 - u)**2, 3*(1 - u)*(1 - 3*u), 3*u*(2 - 3*u), 3*u*u], 1)
        F = len(self.quads)

        out = []
        for P, Q in ((B, B), (D, B), (B, D)):
            W = np.einsum("ai,bj->abij", P, Q).reshape(m * m, 16)
            out.append((sp.kron(sp.identity(F), sp.csr_matrix(W)) @ self.bezier).tocsr())
        return tuple(out)

    def laplacian(self, points):
        """Inverse length weighted graph Laplacian with row sums of zero."""
        e = np.array(list(self.edge))
        w = 1. / np.maximum(np.linalg.norm(points[e[:, 0]] - points[e[:, 1]], axis=1), .5)
        A = sp.csr_matrix((w, (e[:, 0], e[:, 1])), shape=(self.n, self.n))
        d = np.asarray(A.sum(1)).ravel()
        return sp.identity(self.n) - sp.diags(1. / d) @ A

    def vertex_normals(self, C):
        """Unit normals at the limit vertices from adjoining patch tangents."""
        b = (self.bezier @ C).reshape(-1, 4, 4, 3)
        N = np.zeros((self.n, 3))
        for k, (i, j, a, c) in enumerate(((0, 0, (1, 0), (0, 1)), (3, 0, (3, 1), (2, 0)),
                                          (3, 3, (2, 3), (3, 2)), (0, 3, (0, 2), (1, 3)))):
            n = np.cross(b[:, a[0], a[1]] - b[:, i, j], b[:, c[0], c[1]] - b[:, i, j])
            n /= np.maximum(np.linalg.norm(n, axis=1)[:, None], 1e-12)
            np.add.at(N, self.quads[:, k], n)
        return N / np.linalg.norm(N, axis=1)[:, None]

    # ---- merge quads to rectangular charts -------------------------------------
    def charts(self):
        """Grid of (face, rotation) per chart, cut on lines from odd vertices."""
        cut = set()
        out = defaultdict(list)
        for a, b in self.edge:
            out[a].append(b)

        def ahead(a, b):
            """Continue a->b straight through a regular vertex b."""
            if self.valence[b] != 4:
                return None
            f, k = self.edge[(a, b)]
            c = int(self.quads[f][(k + 2) % 4])   # b->c lies in the same face
            g, m = self.edge[(c, b)]              # cross to the next face
            return int(self.quads[g][(m + 2) % 4])

        for v in np.flatnonzero(self.valence != 4):
            for b in out[int(v)]:
                a = int(v)
                while b is not None:
                    key = (min(a, b), max(a, b))
                    if key in cut:
                        break
                    cut.add(key)
                    a, b = b, ahead(a, b)
        seen, charts = set(), []

        def step(f, r, side):
            """Neighbour over side (0:+i 1:+j 2:-i 3:-j) in a consistent frame."""
            q = self.quads[f]
            # local corner order in the chart frame: r is the quad index at (0,0)
            pairs = {0: (1, 2), 1: (2, 3), 2: (3, 0), 3: (0, 1)}
            a, b = (int(q[(r + s) % 4]) for s in pairs[side])
            if (min(a, b), max(a, b)) in cut:
                return None
            g, m = self.edge[(b, a)]
            # quad g has edge b->a at m. In the chart frame a is its near corner.
            near = {0: 0, 1: 1, 2: 2, 3: 3}[side]
            return g, ((m + 1) - near) % 4

        for f0 in range(len(self.quads)):
            if f0 in seen:
                continue
            f, r = f0, 0
            for side in (2, 3):
                start = (f, r)
                while (nxt := step(f, r, side)) is not None and nxt != start:
                    f, r = nxt
            grid, row = [], (f, r)
            first = row
            while row is not None:
                line, cell = [], row
                while cell is not None and (not line or cell != row):
                    line.append(cell)
                    cell = step(*cell, 1)
                grid.append(line)
                row = step(*row, 0)
                if row == first:
                    break
            if len({len(x) for x in grid}) != 1:
                raise ValueError("chart is not rectangular")
            seen.update(c[0] for x in grid for c in x)
            charts.append(grid)
        if sum(len(g) * len(g[0]) for g in charts) != len(self.quads):
            raise ValueError("charts overlap")
        return charts

    def chart_net(self, b, grid):
        """Joined Bezier net for a chart. Shared rows agree by construction."""
        m, n = len(grid), len(grid[0])
        net = np.empty((3 * m + 1, 3 * n + 1, 3))
        for i, line in enumerate(grid):
            for j, (f, r) in enumerate(line):
                p = b[f]
                for _ in range(-r % 4):     # make quad corner r the origin
                    p = np.swapaxes(p, 0, 1)[::-1, :]
                net[3*i:3*i + 4, 3*j:3*j + 4] = p
        return net


def _knots(n, mult=3):
    k, m = TColStd_Array1OfReal(1, n + 1), TColStd_Array1OfInteger(1, n + 1)
    for i in range(n + 1):
        k.SetValue(i + 1, float(i))
        m.SetValue(i + 1, 4 if i in (0, n) else mult)
    return k, m


def _surface(net, tolerance=1e-7):
    nu, nv = net.shape[:2]
    pts = TColgp_Array2OfPnt(1, nu, 1, nv)
    for i in range(nu):
        for j in range(nv):
            pts.SetValue(i + 1, j + 1, gp_Pnt(*map(float, net[i, j])))
    uk, um = _knots((nu - 1) // 3)
    vk, vm = _knots((nv - 1) // 3)
    s = Geom_BSplineSurface(pts, uk, vk, um, vm, 3, 3)
    # Remove Bezier knots wherever the surface really is C2 (or C1).
    for count, remove in ((s.NbUKnots, s.RemoveUKnot), (s.NbVKnots, s.RemoveVKnot)):
        for i in range(count() - 1, 1, -1):
            for mult in (2, 1):
                if not remove(i, mult, tolerance):
                    break
    return s


def solid(cage: Cage, C: np.ndarray, sew=1e-5) -> cq.Solid:
    """Sew chart surfaces to one closed body."""
    b = (cage.bezier @ C).reshape(-1, 4, 4, 3)
    sewing = BRepBuilderAPI_Sewing(sew)
    charts = cage.charts()
    for grid in charts:
        face = BRepBuilderAPI_MakeFace(_surface(cage.chart_net(b, grid)), 1e-7)
        sewing.Add(face.Face())
    sewing.Perform()
    if sewing.NbFreeEdges() or sewing.NbMultipleEdges():
        raise ValueError(f"open skin: {sewing.NbFreeEdges()} free, "
                         f"{sewing.NbMultipleEdges()} multiple edges")
    explorer = TopExp_Explorer(sewing.SewedShape(), TopAbs_SHELL)
    shell = TopoDS.Shell_s(explorer.Current())
    body = ShapeFix_Solid().SolidFromShell(shell)
    BRepLib.OrientClosedSolid_s(body)
    result = cq.Solid(body)
    if not result.isValid():
        raise ValueError("the sewn skin is not a valid solid")
    return result


def solve_limits(cage: Cage, targets, reference, smooth=0.):
    """Cage whose limit vertices meet targets, lightly regularised."""
    from scipy.sparse.linalg import spsolve
    M = cage.limit
    A = (M.T @ M).tocsc()
    rhs = M.T @ targets
    if smooth:
        L = cage.laplacian(reference)
        R = (L @ L)
        R = (R.T @ R) * smooth
        A = (A + R).tocsc()
        # Regularise the change from the reference cage, not its shape.
        rhs = rhs + R @ reference
    return spsolve(A, rhs)
