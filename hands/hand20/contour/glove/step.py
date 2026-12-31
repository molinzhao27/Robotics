"""Exact B-rep nail plates. The knit itself is a blended field with no B-rep, so it ships only as a mesh.

    python -m contour.glove.step <out dir> [pose ...]
"""
from __future__ import annotations
import json, sys
from pathlib import Path
import numpy as np
from contour.glove import cover, field as fd, nails, sections as sc
from contour.layout import frames as fr


def plate(N, m=25):
    """Six B-spline patches with shared edges, sewn: back, underside and four ruled rims, in Contour world mm.

    The square grid is mapped onto the nail outline. The mesh plate's soft rim is a sharp edge here."""
    from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeFace, BRepBuilderAPI_MakeSolid, BRepBuilderAPI_Sewing
    from OCP.BRepLib import BRepLib
    from OCP.GeomAPI import GeomAPI_PointsToBSplineSurface
    from OCP.GeomFill import GeomFill
    from OCP.TColgp import TColgp_Array2OfPnt
    from OCP.TopAbs import TopAbs_SHELL
    from OCP.TopExp import TopExp_Explorer
    from OCP.TopoDS import TopoDS
    from OCP.gp import gp_Pnt
    s = np.sin(np.linspace(-1, 1, m)*np.pi/2*.92)/np.sin(np.pi/2*.92); U, W = np.meshgrid(s, s, indexing='ij'); a, b = U*np.sqrt(1-W*W/2), W*np.sqrt(1-U*U/2); x, y = N.plan(np.minimum(np.hypot(a, b), 1).ravel(), np.arctan2(b, a).ravel())

    def sheet(level):
        q = N.world(np.stack([x, y, N.height(x, y, np.full(x.size, level))], 1)).reshape(m, m, 3); T = TColgp_Array2OfPnt(1, m, 1, m)
        for i in range(m):
            for j in range(m): T.SetValue(i+1, j+1, gp_Pnt(*map(float, q[i, j])))
        g = GeomAPI_PointsToBSplineSurface(); g.Interpolate(T); return g.Surface()

    c = N.c; top, low = sheet(c['proud']), sheet(c['proud']-c['thickness']); u0, u1, v0, v1 = top.Bounds(); l0, l1, k0, k1 = low.Bounds(); S = [top, low]
    S += [GeomFill.Surface_s(top.UIso(e), low.UIso(f)) for e, f in ((u0, l0), (u1, l1))]+[GeomFill.Surface_s(top.VIso(e), low.VIso(f)) for e, f in ((v0, k0), (v1, k1))]; w = BRepBuilderAPI_Sewing(2e-3)
    for f in S: w.Add(BRepBuilderAPI_MakeFace(f, 1e-6).Face())
    w.Perform(); e = TopExp_Explorer(w.SewedShape(), TopAbs_SHELL); r = BRepBuilderAPI_MakeSolid(TopoDS.Shell_s(e.Current())).Solid(); BRepLib.OrientClosedSolid_s(r); return r


def main(out, poses):
    import cadquery as cq
    from contour.glove import measure
    out = Path(out)/'step'; out.mkdir(parents=True, exist_ok=True); r = {}
    for p in poses:
        F = fd.Field(p)
        for d in fr.DIGITS:
            N = nails.Nail(F, d); f = out/f'contour_nail_{d}_{p}.step'; cq.exporters.export(cq.Workplane(obj=cq.Shape.cast(plate(N))), str(f)); s = cq.importers.importStep(str(f)).val()
            v, t = N.solid(N.c['proud'], N.c['proud']-N.c['thickness']); V, _ = s.tessellate(.02, .15); e = np.abs(measure.Surface(v, t)(np.array([q.toTuple() for q in V])))
            r[f.name] = dict(valid=bool(s.isValid()), solids=len(s.Solids()), volume_mm3=round(s.Volume(), 3), mesh_volume_mm3=round(cover.solid(v, t).volume(), 3), max_deviation_mm=round(float(e.max()), 4)); print(f.name, r[f.name], flush=True)
    (out/'step_check.json').write_text(json.dumps(r, indent=1)+'\n')


if __name__ == '__main__': main(sys.argv[1], sys.argv[2:] or ['neutral'])
