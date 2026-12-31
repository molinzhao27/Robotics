"""Distances used by the checks: hard parts to a closed triangle surface."""
from __future__ import annotations
import numpy as np
import vtk
from vtk.util import numpy_support as ns


class Surface:
    """Signed distance to a closed mesh, negative inside, from angle weighted normals at the closest feature."""

    def __init__(self, v, f):
        p = vtk.vtkPoints(); p.SetData(ns.numpy_to_vtk(np.ascontiguousarray(v, float), deep=1)); a = vtk.vtkCellArray()
        a.SetCells(len(f), ns.numpy_to_vtkIdTypeArray(np.c_[np.full(len(f), 3), f].astype(np.int64).ravel(), deep=1)); self.pd = vtk.vtkPolyData(); self.pd.SetPoints(p); self.pd.SetPolys(a)
        self.d = vtk.vtkImplicitPolyDataDistance(); self.d.SetInput(self.pd)

    def __call__(self, P):
        out = vtk.vtkDoubleArray(); self.d.FunctionValue(ns.numpy_to_vtk(np.ascontiguousarray(P, float), deep=1), out); return ns.vtk_to_numpy(out).copy()


def inside_by_rays(v, f, P):
    """Point in closed mesh by counting crossings along three axes, majority vote. Slow but independent of normals."""
    t = np.asarray(v)[f]; votes = np.zeros((len(P), 3), int)
    for k in range(3):
        a, b = (k+1) % 3, (k+2) % 3; T = t[:, :, [a, b]]; lo, hi = T.min(1), T.max(1)
        for i, p in enumerate(np.asarray(P, float)+[1.3e-5, 2.1e-5, .7e-5]):
            q = p[[a, b]]; m = np.flatnonzero((lo[:, 0] <= q[0]) & (hi[:, 0] >= q[0]) & (lo[:, 1] <= q[1]) & (hi[:, 1] >= q[1]) & (t[:, :, k].max(1) > p[k])); A, B, C = T[m, 0], T[m, 1], T[m, 2]
            c = lambda u, w: (u[:, 0]-q[0])*(w[:, 1]-q[1])-(u[:, 1]-q[1])*(w[:, 0]-q[0]); w = np.stack([c(B, C), c(C, A), c(A, B)], 1); s = w.sum(1); h = np.all(w*np.sign(s)[:, None] > 0, 1); w, s, m = w[h], s[h], m[h]
            votes[i, k] = ((w*t[m][:, :, k]).sum(1)/s > p[k]).sum() % 2
    return votes.sum(1) >= 2


def hardware_gap(surface, field, names, P, J, offset=0., cuff_y=-25., band=2.5):
    """Per part: smallest depth of the part below the surface in mm (negative means it pokes through).

    The field only picks which samples are near enough to matter; the distance comes from the mesh. Past 0.8 mm
    the field settles the sign, because closest-facet normals are unreliable beside sliver facets."""
    m = np.flatnonzero(P[:, 1] > cuff_y); g = field(P[m])+offset; k = g > -band; m, g = m[k], g[k]
    d = surface(P[m]); d = np.where(np.abs(d) > .8, np.abs(d)*np.sign(g), d); o = np.lexsort((-d, J[m])); j = J[m][o]; i = o[np.r_[True, np.diff(j) > 0]]
    return sorted((float(-d[k]), str(names[J[m[k]]]), P[m[k]].round(2).tolist()) for k in i)
