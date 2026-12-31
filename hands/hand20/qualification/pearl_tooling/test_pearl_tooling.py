"""PEARL_SKIN=organic_skin.step PEARL_TOOLS=OUT python -m pytest qualification/pearl_tooling

`PEARL_SKIN` is an exported neutral skin with its lip, `PEARL_TOOLS` the folder `export` wrote from it. Tests without the
file they need are skipped, so read the count."""
import hashlib, json, os
from functools import lru_cache
from pathlib import Path
import cadquery as cq
import numpy as np
import pytest
import trimesh
from qualification.cuff_release import collar as K
from . import cavity as V, export as E, parts as T, release as R

SKIN, OUT = (Path(os.environ[k]) if os.environ.get(k) else None for k in ('PEARL_SKIN', 'PEARL_TOOLS'))
needs_skin = pytest.mark.skipif(not (SKIN and SKIN.is_file()), reason='set PEARL_SKIN'); needs_out = pytest.mark.skipif(not (OUT and (OUT / 'report.json').is_file()), reason='set PEARL_TOOLS')


@lru_cache(maxsize=1)
def made(): s = V.load(SKIN)[0]; body, wire = V.cavity(s); return s, body, wire, T.former(T.lined(body, wire))
@lru_cache(maxsize=1)
def coarse(): return {n: V.mesh(s, .06) for n, s in made()[3].items()}
def report(): return json.loads((OUT / 'report.json').read_text())


def test_gauge_lines_have_their_girths():
    m = V.mesh(T.gauge(), .01, .1)
    for g in T.GIRTHS: assert R.hull_girth(m.section(plane_origin=(0, T.gauge_height(g) + (.6 if g < T.GIRTHS[-1] else 2.), 0), plane_normal=(0, 1, 0)).vertices[:, [0, 2]]) == pytest.approx(g, abs=.9)


def test_lip_matches_the_collar_it_was_made_for():
    assert T.GIRTHS[0] == pytest.approx(2 * (K.W + K.H) - (8 - 2 * np.pi) * K.R, abs=.01); y = [float(k) for k in K.pearl_opening()]; assert (min(y), max(y)) == T.LIP


@needs_skin
def test_pieces_fill_the_skin_and_do_not_overlap():
    _, body, _, P = made(); M = coarse(); assert len(P) == 8; gone = body.Volume() - sum(s.Volume() for s in P.values())
    assert 0 < gone < .06 * body.Volume()                           # kerfs, driver lanes, screw pockets and key grooves only
    names = list(P)
    for i, a in enumerate(names):
        for b in names[i + 1:]: assert P[a].intersect(P[b]).Volume() < .01, (a, b)
    # no thin horn beside the thumb web: 2 mm above the joint nothing thinner than 2.5 mm may stand on either piece
    for n, axis, at in (('side_thumb', T.AXIS, T.THUMB_D + 2.), ('thumb', T.AXIS, T.THUMB_D + 2.)):
        q = M[n].section(plane_origin=axis * at, plane_normal=axis)
        for g in (q.to_2D()[0].polygons_full if q else ()):
            x = g.centroid; assert not g.buffer(-1.25).is_empty or g.area < 1e-3 or n == 'side_thumb' and _cone(g), (n, round(g.area, 2), x)


def _cone(g): return g.area < np.pi * 5**2 and g.exterior.length**2 / (4 * np.pi * g.area) < 1.1


@needs_skin
def test_every_piece_leaves_without_stretching_the_lip():
    for n, r in R.girths(coarse()).items(): assert r['lip_stretch_percent'] == 0, (n, r)
    for n, r in R.paths(coarse()).items(): assert r['overlap_mm'] < .02, (n, r)


@needs_skin
def test_wrong_orders_are_caught():
    M = coarse(); rest = lambda n: {k: m for k, m in M.items() if k != n}; go = dict(R.ORDER)
    assert R.path(M['side_thumb'], rest('side_thumb'), go['side_thumb'])['overlap_mm'] > 1          # side before the core
    fingers = {k: M[k] for k in ('index', 'ring', 'little', 'thumb')}; assert R.path(M['middle'], fingers, [(-.0175 * 60, -60, 0)])['overlap_mm'] > .1      # middle first, along its own axis


@needs_skin
def test_one_piece_needs_far_more():
    r = R.one_piece(V.mesh(made()[1], .06).triangles, step=3., tilts=range(-60, 61, 10)); assert r['least_peak_girth_mm'] > 1.8 * R.lip_length()


@needs_skin
def test_skin_without_lip_and_wrong_files_are_refused(tmp_path):
    s, body, *_ = made(); assert E.lip_depth(V.mesh(body, .03))['grooved']
    top = T.LIP[1] * V.SHRINK + .1; face = max((f for f in body.intersect(V._slab(top - .05, top)).Faces() if abs(f.normalAt().y) > .99), key=lambda f: f.Center().y)
    filled = body.fuse(cq.Solid.extrudeLinear(V._smooth(face.outerWire(), top, -.02), [], cq.Vector(0, -3., 0))); assert not E.lip_depth(V.mesh(filled, .03))['grooved']
    f = tmp_path / 'skin.stl'; f.write_text('solid'); pytest.raises(ValueError, V.load, f)
    K.collar().exportBrep(str(tmp_path / 'collar.brep')); pytest.raises(ValueError, V.load, tmp_path / 'collar.brep')


@needs_out
def test_report_holds_and_belongs_to_this_skin():
    r = report(); assert r['problems'] == [] == E.problems(r); assert set(r['parts']) == set(E.UP)
    if SKIN and SKIN.is_file(): assert r['skin']['sha256'] == hashlib.sha256(SKIN.read_bytes()).hexdigest()
    r['removal_paths']['core']['overlap_mm'] = .5; r['lip_depth']['grooved'] = False; assert len(E.problems(r)) == 2


@needs_out
def test_files_match_the_manifest_and_fit_the_printer():
    d = json.loads((OUT / 'manifest.json').read_text()); assert '/Users/' not in json.dumps(d)
    for f, r in d['files'].items(): assert hashlib.sha256((OUT / f).read_bytes()).hexdigest() == r['sha256'], f
    for n in E.UP: b = trimesh.load(OUT / 'stl' / f'{n}.stl').bounds; assert abs(b[0][2]) < 1e-3 and (np.ptp(b, axis=0) < 250).all()
    for n, names in E.PLATES.items():
        m = trimesh.load(OUT / 'plates' / f'{n}.stl'); assert (m.bounds[0] > -1e-3).all() and (m.bounds[1] < E.BED).all(); q = m.split(only_watertight=False); assert len(q) == sum(E.COUNT.get(k, 1) for k in names)
        for i, a in enumerate(q):
            for b in q[i + 1:]: assert (np.maximum(a.bounds[0], b.bounds[0]) - np.minimum(a.bounds[1], b.bounds[1]))[:2].max() > E.GAP - .1
