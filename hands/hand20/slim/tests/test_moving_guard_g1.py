"""The motion guard must describe the actual CAD wire paths, including their pinned ends."""
import numpy as np
import pytest

from slim import profile as P
from slim.architecture import motion_guard as G
from slim.wiring import routes, shapes


def _occt_samples(wire, sag):
    from OCP.BRepAdaptor import BRepAdaptor_Curve
    from OCP.BRepTools import BRepTools_WireExplorer
    from OCP.GeomAbs import GeomAbs_Circle, GeomAbs_Line
    edges = BRepTools_WireExplorer(wire.wrapped)
    pts, worst = [], 0.
    while edges.More():
        c = BRepAdaptor_Curve(edges.Current())
        lo, hi = c.FirstParameter(), c.LastParameter()
        if c.GetType() == GeomAbs_Circle:
            r = c.Circle().Radius()
            n = max(1, int(np.ceil((hi - lo)*np.sqrt(r/(8*sag)))))
            worst = max(worst, r*(1-np.cos((hi-lo)/(2*n))))
        else:
            assert c.GetType() == GeomAbs_Line
            n = 1
        pts.extend(c.Value(float(t)).Coord() for t in np.linspace(lo, hi, n, endpoint=False))
        edges.Next()
    pts.append(c.Value(hi).Coord())
    assert worst <= sag
    return np.asarray(pts)


@pytest.mark.parametrize('joint', routes.CROSSINGS)
def test_moving_guard_matches_occt(joint):
    from slim import electronics
    lo, hi = P._BY_NAME[joint].limits
    for q in np.unique([lo, hi, 0., lo + .413*(hi-lo)]):
        for w in shapes._tails(shapes.crossing(joint, q)):
            cad = electronics.wire_path(w, moving=True)[0]
            sample = G._moving_curve(w)
            np.testing.assert_allclose(sample, _occt_samples(cad, .002), atol=1.e-8, rtol=0.)
            np.testing.assert_array_equal(sample[[0,-1]], w[[0,-1]])
            free = G._moving_curve(w, tails=False)
            np.testing.assert_array_equal(free[1:-1], sample[1:-1])
            np.testing.assert_array_equal(free[[0,-1]], w[[1,-2]])


def _guard():
    obj = object.__new__(G.Guard)
    obj.J = P._BY_NAME
    obj._shapes, obj._od = shapes, routes.OD
    obj._tubes = {}
    obj._bvh = lambda v, f: (v, f)
    return obj


def test_moving_and_static_guard_mesh_dispatch():
    guard = _guard()
    for name, lines in shapes.world().items():
        to = name.removeprefix('loom_')
        flex = next((j for j in routes.CROSSINGS if routes.following(j)[1].name == to), None)
        body = G._Body(('palm', 'loom', to), [name], None, None, flex)
        guard._shape_loom(body, 0.)
        sample = G._moving_curve if flex else G._smooth
        v, f = G._tube([sample(w) for w in lines], routes.OD / 2)
        np.testing.assert_array_equal(body.obj[0], v)
        np.testing.assert_array_equal(body.obj[1], f)


def test_actual_export_and_displaced_mesh(tmp_path):
    from slim import electronics
    from handcad.core import place
    from handcad.export_mesh import write_stl
    guard = _guard()
    name = 'loom_thumb_mcp'
    part = next(p for p in electronics._looms('neutral') if p.name == name)
    T = P.frames()[part.link]
    path = tmp_path / 'moving.stl'
    mesh = write_stl(path, place(part.shape, np.linalg.inv(T)), part.shape.Volume(1.e-6), False, T)
    tri = G._stl(path, mesh['stl_sha256']) @ T[:3,:3].T + T[:3,3]
    lines = shapes.world()[name]
    guard.parts = {name: (part.link, tri)}
    guard._loom_fits(name, lines)
    axis = P.drive_frame('thumb_cmc')[:3,0]
    guard.parts = {name: (part.link, tri + .10*axis)}
    with pytest.raises(G.SceneError, match='stand'):
        guard._loom_fits(name, lines)


def test_cubic_does_not_represent_the_straight_clamp():
    def dist(path, point):
        d = np.diff(path, axis=0)
        v = point - path[:-1]
        t = np.clip((v*d).sum(1)/(d*d).sum(1), 0., 1.)
        return np.linalg.norm(v - t[:,None]*d, axis=1).min()
    offsets = []
    for w in shapes._tails(shapes.crossing('thumb_cmc', 65.)):
        for p in (.5*(w[0] + w[1]), .5*(w[-1] + w[-2])):
            assert dist(G._moving_curve(w), p) < 1.e-11
            offsets.append(dist(G._smooth(w), p))
    assert max(offsets) > G.LOOM_MESH
