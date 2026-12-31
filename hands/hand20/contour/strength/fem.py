"""Small-strain linear elastic FEA with 10-node tetrahedra (N, mm, MPa).

Gmsh meshes a CadQuery solid. Assembly, springs, tractions and stress recovery
are plain NumPy, so every load and reaction can be summed and checked. MKL
Pardiso does the sparse Cholesky. Set OMP_NUM_THREADS and MKL_NUM_THREADS
before importing to limit cores.
"""
from __future__ import annotations

import tempfile
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
import scipy.sparse as sp

# Gmsh node order: corners, then edges 01 12 20 30 23 13.
EDGES = ((0, 1), (1, 2), (2, 0), (3, 0), (2, 3), (1, 3))
_a, _b = .5854101966249685, .1381966011250105
GAUSS = np.array([[_b, _b, _b], [_a, _b, _b], [_b, _a, _b], [_b, _b, _a]])
# Six-point degree-4 rule on the reference triangle, weights sum to 1/2.
_p, _q = .445948490915965, .091576213509771
TRI_PTS = np.array([[_p, _p], [1 - 2*_p, _p], [_p, 1 - 2*_p],
                    [_q, _q], [1 - 2*_q, _q], [_q, 1 - 2*_q]])
TRI_W = np.array([.223381589678011]*3 + [.109951743655322]*3) / 2


def _tet_shape(r):
    x, y, z = r
    L = np.array([1 - x - y - z, x, y, z])
    dL = np.array([[-1., -1, -1], [1, 0, 0], [0, 1, 0], [0, 0, 1]])
    N = [*(L*(2*L - 1)), *(4*L[i]*L[j] for i, j in EDGES)]
    dN = [*((4*L[i] - 1)*dL[i] for i in range(4)),
          *(4*(L[i]*dL[j] + L[j]*dL[i]) for i, j in EDGES)]
    return np.array(N), np.array(dN)


def _tri_shape(r):
    x, y = r
    L = np.array([1 - x - y, x, y])
    dL = np.array([[-1., -1], [1, 0], [0, 1]])
    e = ((0, 1), (1, 2), (2, 0))
    return (np.array([*(L*(2*L - 1)), *(4*L[i]*L[j] for i, j in e)]),
            np.array([*((4*L[i] - 1)*dL[i] for i in range(3)),
                      *(4*(L[i]*dL[j] + L[j]*dL[i]) for i, j in e)]))


_DN = np.array([_tet_shape(g)[1] for g in GAUSS])
_TN, _TD = (np.array(v) for v in zip(*(_tri_shape(g) for g in TRI_PTS)))
# Linear extrapolation from the four Gauss points to the four corners.
_EXTRAP = np.linalg.inv(np.column_stack([1 - GAUSS.sum(1), GAUSS]))


def elasticity(E: float, nu: float) -> np.ndarray:
    lam, G = E*nu/((1 + nu)*(1 - 2*nu)), E/(2*(1 + nu))
    D = np.diag([2*G]*3 + [G]*3)
    D[:3, :3] += lam
    return D


@dataclass
class Mesh:
    xyz: np.ndarray                 # nodes
    tet: np.ndarray                 # (n, 10)
    tri: np.ndarray                 # (m, 6), whole boundary
    quality: dict = field(default_factory=dict)

    @property
    def dofs(self):
        return 3*len(self.xyz)


def mesh(shape, size, order=2, h_max=1.2, threads=1) -> Mesh:
    """`size(x, y, z)` is the target edge length in mm, capped at h_max."""
    import gmsh
    with tempfile.TemporaryDirectory() as tmp:
        brep = str(Path(tmp)/'part.brep')
        shape.exportBrep(brep)
        gmsh.initialize(interruptible=False)
        try:
            opt = gmsh.option.setNumber
            for k, v in {'General.Terminal': 0, 'General.NumThreads': threads,
                         'Mesh.Algorithm3D': 1, 'Mesh.MeshSizeExtendFromBoundary': 0,
                         'Mesh.MeshSizeFromPoints': 0, 'Mesh.MeshSizeFromCurvature': 0,
                         'Mesh.MeshSizeMax': h_max, 'Mesh.HighOrderOptimize': 2}.items():
                opt(k, v)
            gmsh.model.occ.importShapes(brep)
            gmsh.model.occ.synchronize()
            gmsh.model.mesh.setSizeCallback(
                lambda dim, tag, x, y, z, lc: min(h_max, size(x, y, z)))
            gmsh.model.mesh.generate(3)
            gmsh.model.mesh.optimize('Netgen')
            gmsh.model.mesh.setOrder(2)
            gmsh.model.mesh.optimize('HighOrderElastic')
            tags, xyz, _ = gmsh.model.mesh.getNodes()
            xyz = xyz.reshape(-1, 3)
            lookup = np.zeros(int(tags.max()) + 1, int)
            lookup[tags.astype(int)] = np.arange(len(tags))
            ids, conn = gmsh.model.mesh.getElementsByType(11)
            tet = lookup[conn.astype(int)].reshape(-1, 10)
            _, conn = gmsh.model.mesh.getElementsByType(9)
            tri = lookup[conn.astype(int)].reshape(-1, 6)
            q = gmsh.model.mesh.getElementQualities(ids, 'minSICN')
        finally:
            gmsh.finalize()
    used = np.unique(tet)
    back = np.full(len(xyz), -1)
    back[used] = np.arange(len(used))
    m = Mesh(xyz[used], back[tet], back[tri],
             {'min_sicn': float(q.min()), 'p1_sicn': float(np.percentile(q, 1))})
    m.quality['straightened'] = straighten(m)
    return m


def straighten(m: Mesh) -> int:
    """Pull midside nodes back to the chord where curving folded an element."""
    corner = np.array([_tet_shape(c)[1] for c in np.vstack([np.zeros(3), np.eye(3), GAUSS])])
    fixed = set()
    for _ in range(5):
        det = np.concatenate([np.linalg.det(np.einsum('gai,eaj->egij', corner, m.xyz[m.tet[i:i + 20000]]))
                              for i in range(0, len(m.tet), 20000)])
        bad = np.flatnonzero(det.min(1) <= 0)
        if not len(bad):
            return len(fixed)
        fixed.update(bad.tolist())
        for k, (a, b) in enumerate(EDGES, 4):
            m.xyz[m.tet[bad, k]] = (m.xyz[m.tet[bad, a]] + m.xyz[m.tet[bad, b]])/2
    raise ValueError(f'{len(bad)} elements stay folded')


def _gradients(X):
    """Physical shape gradients and |J| at the four Gauss points."""
    J = np.einsum('gai,eaj->egij', _DN, X)
    det = np.linalg.det(J)
    if det.min() <= 0:
        raise ValueError(f'{(det <= 0).any(1).sum()} inverted elements')
    return np.einsum('egij,gaj->egai', np.linalg.inv(J), _DN), det


def _strain_matrix(g):
    B = np.zeros((*g.shape[:2], 6, 3*g.shape[2]))
    x, y, z = np.moveaxis(g, 3, 0)
    B[:, :, 0, 0::3] = B[:, :, 3, 1::3] = B[:, :, 5, 2::3] = x
    B[:, :, 1, 1::3] = B[:, :, 3, 0::3] = B[:, :, 4, 2::3] = y
    B[:, :, 2, 2::3] = B[:, :, 4, 1::3] = B[:, :, 5, 0::3] = z
    return B


def stiffness(m: Mesh, D, chunk=8000) -> tuple[sp.csr_matrix, float]:
    """Upper triangle of K, and the meshed volume."""
    K, volume = sp.csr_matrix((m.dofs, m.dofs)), 0.
    iu = np.triu_indices(30)
    for i in range(0, len(m.tet), chunk):
        t = m.tet[i:i + chunk]
        g, det = _gradients(m.xyz[t])
        B = _strain_matrix(g)
        w = det/24
        volume += w.sum()
        ke = np.einsum('egki,egkj->eij', B, np.einsum('kl,eglj,eg->egkj', D, B, w, optimize=True),
                       optimize=True)
        d = (3*t[:, :, None] + np.arange(3)).reshape(len(t), 30)
        r, c = d[:, iu[0]].ravel(), d[:, iu[1]].ravel()
        K = K + sp.csr_matrix((ke[:, iu[0], iu[1]].ravel(), (np.minimum(r, c), np.maximum(r, c))),
                              shape=K.shape)
    return K, float(volume)


@dataclass
class Patch:
    """Quadrature points of the boundary triangles picked by a predicate."""
    nodes: np.ndarray               # (p, 6)
    N: np.ndarray                   # (p, 6)
    x: np.ndarray                   # (p, 3)
    w: np.ndarray                   # area weights
    size: int

    @classmethod
    def pick(cls, m: Mesh, pick) -> 'Patch':
        X = m.xyz[m.tri]
        x = np.einsum('ga,fai->fgi', _TN, X)
        t = np.einsum('gai,faj->fgij', _TD, X)
        w = np.linalg.norm(np.cross(t[:, :, 0], t[:, :, 1]), axis=2)*TRI_W
        on = pick(x.reshape(-1, 3)).reshape(w.shape)
        f, g = np.nonzero(on)
        if not len(f):
            raise ValueError('No boundary matches the patch')
        return cls(m.tri[f], _TN[g], x[f, g], w[f, g], m.dofs)

    @property
    def area(self):
        return self.w.sum()

    def subset(self, on):
        return Patch(self.nodes[on], self.N[on], self.x[on], self.w[on], self.size)

    def springs(self, k) -> sp.csr_matrix:
        """Upper triangle of distributed springs, k in N/mm3 per axis (p, 3)."""
        k = np.broadcast_to(np.asarray(k, float), (len(self.w), 3))
        a, b = np.triu_indices(6)
        rows, cols, vals = [], [], []
        for i in range(3):
            r, c = 3*self.nodes[:, a] + i, 3*self.nodes[:, b] + i
            rows.append(np.minimum(r, c).ravel())
            cols.append(np.maximum(r, c).ravel())
            vals.append((self.N[:, a]*self.N[:, b]*(k[:, i]*self.w)[:, None]).ravel())
        return sp.csr_matrix((np.concatenate(vals), (np.concatenate(rows), np.concatenate(cols))),
                             shape=(self.size, self.size))

    def traction(self, t) -> np.ndarray:
        """Consistent nodal forces for traction t (p, 3) in MPa."""
        f = np.zeros(self.size)
        v = self.N[:, :, None]*(np.broadcast_to(t, (len(self.w), 3))*self.w[:, None])[:, None]
        np.add.at(f, 3*self.nodes[:, :, None] + np.arange(3), v)
        return f

    def wrench(self, force, moment, about) -> np.ndarray:
        """Linear traction field whose resultant is exactly this wrench."""
        c = self.w @ self.x/self.area
        r = self.x - c
        J = np.einsum('p,p,ij', self.w, (r*r).sum(1), np.eye(3)) - np.einsum('p,pi,pj', self.w, r, r)
        m = np.asarray(moment, float) + np.cross(np.asarray(about, float) - c, force)
        return self.traction(np.asarray(force)/self.area + np.cross(np.linalg.solve(J, m), r))

    def rigid_body(self, k, about):
        """Tie the patch through springs k (N/mm3) to one free rigid body.

        Returns the coupling columns and the body's own 6 x 6 stiffness.
        Its six unknowns are translation and rotation at `about`.
        """
        r = self.x - np.asarray(about, float)
        A = np.zeros((len(r), 3, 6))
        A[:, range(3), range(3)] = 1
        A[:, 0, 4], A[:, 0, 5], A[:, 1, 3] = r[:, 2], -r[:, 1], -r[:, 2]
        A[:, 1, 5], A[:, 2, 3], A[:, 2, 4] = r[:, 0], r[:, 1], -r[:, 0]
        columns = np.column_stack([self.traction(-k*A[:, :, i]) for i in range(6)])
        return columns, k*np.einsum('p,pia,pib', self.w, A, A)

    def displacement(self, u):
        return np.einsum('pa,pai->pi', self.N, u.reshape(-1, 3)[self.nodes])

    def rigid(self, u, about):
        """Area least-squares translation at `about` and small rotation."""
        c = self.w @ self.x/self.area
        r, d = self.x - c, self.displacement(u)
        J = np.einsum('p,p,ij', self.w, (r*r).sum(1), np.eye(3)) - np.einsum('p,pi,pj', self.w, r, r)
        th = np.linalg.solve(J, (self.w[:, None]*np.cross(r, d)).sum(0))
        return self.w @ d/self.area + np.cross(th, np.asarray(about) - c), th


def with_body(upper, columns, own):
    """Append a rigid body's six unknowns after the nodal ones."""
    return sp.bmat([[upper, sp.csr_matrix(columns)], [None, sp.csr_matrix(np.triu(own))]], format='csr')


def resultant(xyz, f, about=(0., 0, 0)):
    f = f.reshape(-1, 3)
    return f.sum(0), np.cross(xyz - np.asarray(about), f).sum(0)


class Factor:
    """Cholesky of an upper triangle. Residuals use the unfactored matrix."""

    def __init__(self, upper):
        import pypardiso
        self.U = sp.csr_matrix(upper)
        self.U.sort_indices()
        self.solver = pypardiso.PyPardisoSolver(mtype=2)
        self.solver.factorize(self.U)

    def __matmul__(self, u):
        return self.U @ u + self.U.T @ u - (self.U.diagonal()*u.T).T

    def solve(self, f):
        u = self.solver.solve(self.U, np.asfortranarray(f))
        res = np.linalg.norm(self @ u - f, axis=0)/np.linalg.norm(f, axis=0)
        return u, np.atleast_1d(res)

    def close(self):
        self.solver.free_memory(everything=True)


def stress(m: Mesh, D, u, chunk=20000):
    """Nodal mean stress (xx yy zz xy yz zx) and element scatter per node.

    Gauss values are extrapolated to corners and averaged. Scatter is the
    largest von Mises spread between elements sharing a node, an error flag.
    """
    n, u = len(m.xyz), u.reshape(-1, 3)
    total, count = np.zeros((n, 6)), np.zeros(n)
    lo, hi = np.full(n, np.inf), np.zeros(n)
    for i in range(0, len(m.tet), chunk):
        t = m.tet[i:i + chunk]
        g, _ = _gradients(m.xyz[t])
        s = np.einsum('kl,egli,ei->egk', D, _strain_matrix(g), u[t].reshape(len(t), 30), optimize=True)
        c = np.einsum('ag,egk->eak', _EXTRAP, s)
        c = np.concatenate([c, np.stack([(c[:, a] + c[:, b])/2 for a, b in EDGES], 1)], 1)
        v = von_mises(c)
        np.add.at(total, t, c)
        np.add.at(count, t, 1)
        np.minimum.at(lo, t, v)
        np.maximum.at(hi, t, v)
    return total/count[:, None], hi - lo


def von_mises(s):
    x, y, z, a, b, c = np.moveaxis(s, -1, 0)
    return np.sqrt(((x - y)**2 + (y - z)**2 + (z - x)**2)/2 + 3*(a*a + b*b + c*c))


def principal(s):
    """Principal stresses, ascending."""
    x, y, z, a, b, c = np.moveaxis(s, -1, 0)
    return np.linalg.eigvalsh(np.stack([np.stack([x, a, c], -1), np.stack([a, y, b], -1),
                                        np.stack([c, b, z], -1)], -2))
