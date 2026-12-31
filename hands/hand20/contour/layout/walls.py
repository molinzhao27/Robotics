"""Wall thickness of the printed parts: from each face centre straight in to the far side. Lists thin spots."""
import sys
import numpy as np, vtk
from vtk.util.numpy_support import numpy_to_vtk, numpy_to_vtkIdTypeArray
from . import scene as S
rng = np.random.default_rng(0)
for n, l, v, f in S.load('palm.npz'):
    if n not in ('palm_frame', 'palm_lid'): continue
    p = vtk.vtkPolyData(); q = vtk.vtkPoints(); q.SetData(numpy_to_vtk(v, deep=1)); p.SetPoints(q); a = vtk.vtkCellArray(); a.ImportLegacyFormat(numpy_to_vtkIdTypeArray(np.c_[np.full(len(f), 3), f].astype(np.int64).ravel(), deep=1)); p.SetPolys(a)
    L = vtk.vtkStaticCellLocator(); L.SetDataSet(p); L.BuildLocator(); t = v[f]; N = np.cross(t[:, 1]-t[:, 0], t[:, 2]-t[:, 0]); A = np.linalg.norm(N, axis=1); N = N/np.maximum(A, 1e-12)[:, None]; A = A/2
    k = rng.choice(len(f), 30000, p=A/A.sum()); u = rng.random((30000, 2)); s = np.sqrt(u[:, :1]); P = (1-s)*t[k, 0]+s*(1-u[:, 1:])*t[k, 1]+s*u[:, 1:]*t[k, 2]; T = np.full(len(k), 99.)
    tt, x, pc, si, ci = vtk.reference(0.), [0]*3, [0]*3, vtk.reference(0), vtk.reference(0)
    for i, (c, d) in enumerate(zip(P, -N[k])):
        if L.IntersectWithLine(c+d*1e-3, c+d*30, 1e-6, tt, x, pc, si, ci): T[i] = np.linalg.norm(np.array(x)-c)
    print(n, 'area share under 0.8 / 1.1 mm:', (T < .8).mean().round(4), (T < 1.1).mean().round(4), ' median', np.median(T).round(2))
    B = P[T < .8]; cells = {}
    for b, h in zip(B, T[T < .8]): cells.setdefault(tuple((b//6*6).astype(int)), []).append(h)
    for c, h in sorted(cells.items(), key=lambda z: -len(z[1]))[:14]: print('   near', c, 'hits', len(h), 'thinnest', round(min(h), 2), 'mid', round(float(np.median(h)), 2))
