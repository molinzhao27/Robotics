"""Fast checks that need no hardware files: python -m pytest contour/glove/test_glove.py"""
import json
import numpy as np
import pytest
from contour.glove import crossing, field as fd, glb, nails, sections as sc, surface, verify
from contour.layout import frames as fr
from contour.tip import curves as tip


def medial_error(d, shift=0., cfg=None):
    F = fd.Field('neutral', cfg=cfg); N = nails.Nail(F, d); L = fr.lengths(d)[2]; y = np.linspace(7, L-.02, 160); zd, zp, _ = tip.pure_panel_a_outer_station(d, y); x = N.x0(y)-N.shift
    return max(np.abs(F(N.world(np.stack([x, y, z+shift], 1)))).max() for z in (zd, zp))


@pytest.mark.parametrize('d', fr.FINGERS)
def test_skin_is_on_panel_a(d): assert medial_error(d) < .06


def test_shifted_curve_is_rejected(): assert medial_error('middle', .5) > .2


def test_little_finger_has_no_palmar_bulge():
    r = sc.shape()['digits']['little']['relief']['fitted']; assert max(r['palmar']) < .02 and max(r['lateral']) < 1.


def test_bulge_would_be_caught():
    c = json.loads(json.dumps(sc.shape())); r = c['digits']['little']['relief']['fitted']; r['palmar'] = [3.1*x for x in (.2, .5, .8, 1, 1, .8, .4, 0)]; assert medial_error('little', cfg=c) > .5


def test_far_field_never_reaches_across():
    """A curled fingertip must not pull on skin far away from it."""
    F = fd.Field('graceful'); y = np.arange(40., 79, .1); g = F.parts(np.stack([0*y+8, y, 0*y-17], 1)); assert np.abs(np.diff(g[2], 2)).max() < .02


def test_nail_is_closed_and_proud():
    F = fd.Field('neutral')
    for d in fr.DIGITS:
        N = nails.Nail(F, d); v, f = N.plate(); assert verify.solid_ok(verify.solidity(v, f)); assert abs(F(v).max()-sc.shape()['nails']['proud']) < .03


def test_glb_round_trip_and_open_mesh_control(tmp_path):
    F = lambda X: np.linalg.norm(X-[1, 2, 3], axis=1)-5.
    v, f = surface.extract(F, (-6, -5, -4), (8, 9, 10), .8); j, b = glb.add(*glb.empty(), [('contour_cover_shell', v, f, glb.KNIT)]); p = tmp_path/'a.glb'; glb.write(p, j, b)
    V, G = glb.meshes(p)['contour_cover_shell']; assert np.abs(V-v).max() < 1e-4 and verify.solid_ok(verify.solidity(V, G)); assert abs(np.linalg.norm(V-[1, 2, 3], axis=1)-5).max() < .02
    with pytest.raises(ValueError): verify.solidity(V, G[1:])


# Two facets from the first rest-pose export: opposite walls of the ring-little web that traded places by 0.037 mm.
WITNESS = np.array([[[26.6125, 91.4960, .2730], [26.7306, 91.0500, .7202], [26.7649, 91.0370, .4863]], [[26.7402, 91.0887, .2700], [26.7315, 91.0465, .7229], [26.8664, 91.4985, .2691]]])


def test_old_web_crossing_is_caught():
    v = WITNESS.reshape(-1, 3); f = np.arange(6).reshape(2, 3); c, _ = crossing.crossings(v, f); assert len(c) == 1 and c[0][3] > .02
    v = v.copy(); v[3:, 0] += .2; assert not crossing.crossings(v, f)[0]


def test_no_depth_cut_off():
    """A tip 1e-7 mm through a facet counts, the same tip 1e-7 mm short of it does not."""
    A = np.array([[0., 0, 0], [1, 0, 0], [0, 1, 0]])
    for z, n in ((-1e-7, 1), (1e-7, 0)): assert len(crossing.crossings(np.r_[A, [[.2, .2, z], [.2, .3, 1], [.3, .2, 1]]], np.arange(6).reshape(2, 3))[0]) == n


def test_facets_sharing_a_corner_are_tested():
    v = np.array([[0., 0, 0], [1, 0, 0], [0, 1, 0], [.5, .1, -.2], [.1, .5, .3]]); assert len(crossing.crossings(v, np.array([[0, 1, 2], [0, 3, 4]]))[0]) == 1
    v[3, 2] = .2; assert not crossing.crossings(v, np.array([[0, 1, 2], [0, 3, 4]]))[0]


WEB = 'pose, lo, hi', [('rest', (18, 80, -16.), (36, 104, 12)), ('neutral', (18, 80, -16.), (36, 104, 12)), ('neutral', (-4, 90, -14.), (14, 114, 14))]


def web(pose, lo, hi, shift, project=4):
    F = fd.Field(pose)
    for g, h in ((F, .45), (lambda X: F(X)+.5-.16*F.crowd(X), .585)): yield surface.extract(g, np.array(lo)+shift, hi, h, project=project)


@pytest.mark.parametrize('shift', [0., .13, .29])
@pytest.mark.parametrize(*WEB)
def test_finger_webs_do_not_cross(pose, lo, hi, shift):
    for (v, f), (v0, f0) in zip(web(pose, lo, hi, shift), web(pose, lo, hi, shift, 0)):
        assert not crossing.crossings(v, f)[0] and len(crossing.folds(v, f, 170.)) <= len(crossing.folds(v0, f0, 170.))      # marching cubes may leave a sliver of its own


def test_webs_would_cross_without_the_mesh_guard(monkeypatch):
    monkeypatch.setattr(surface, 'untangle', lambda raw, v, f: v); assert any(crossing.crossings(v, f)[0] for v, f in web(*WEB[1][0], 0.))


def test_closed_mesh_with_a_corner_through_the_wall_is_rejected():
    """Solidity alone passes this mesh, which is how the web defect got out."""
    import manifold3d as m3
    s = m3.Manifold.sphere(6., 96)-m3.Manifold.sphere(5.5, 96); q = s.to_mesh(); v, f = np.asarray(q.vert_properties[:, :3], float), np.asarray(q.tri_verts, np.int64); assert not crossing.crossings(v, f)[0]
    w, g = crossing.control(v, f); assert crossing.crossings(w, g)[0]


def test_little_finger_is_narrowest_and_index_is_slim():
    T = {d: sc.table(d) for d in fr.FINGERS}
    def size(d, s): r = T[d][1][int(round((s-T[d][0])/sc.STEP))]; k = 2*np.sqrt(1-min(r[7], 1)); return r[1]*k, r[3]*k
    for u in (.35, .5, .65): w = {d: size(d, sum(fr.lengths(d)[:2])+u*fr.lengths(d)[2])[0] for d in fr.FINGERS}; assert min(w[d] for d in ('index', 'middle', 'ring'))-w['little'] > .7
    assert size('index', fr.lengths('index')[0])[1] < 23
