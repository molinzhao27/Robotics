"""Tests of the Seam glove pattern.

The first half runs anywhere. The second half needs the exported neutral glove and is skipped without it:

    HAND20_SEAM_TEST_STL=.../reference/balanced_glove.stl python -m pytest qualification/seam_pattern

HAND20_SEAM_TEST_REST_STL, the same glove in the rest pose, adds the string loop over the whole thumb.
Nails and grip dots are looked for beside the glove, and in `stl` and `reference` folders next to it.
"""
from __future__ import annotations

import ast
import copy
import json
import os
from pathlib import Path
from unittest import mock

import numpy as np
import pytest
import trimesh
from shapely import LineString, Point, Polygon
from shapely.ops import unary_union

from qualification.cuff_release import pattern as cuff
from qualification.seam_pattern import cli, flatten, pattern, render, seams, surface, verify

HERE = Path(__file__).parent
STL, REST = (os.environ.get(k) for k in ('HAND20_SEAM_TEST_STL', 'HAND20_SEAM_TEST_REST_STL'))


# --- anywhere ---------------------------------------------------------------------------------

def _patch(shape, n=25, size=20.):
    """Square grid bent by `shape(x, y) -> xyz`, seen from outside."""
    x, y = np.meshgrid(np.linspace(-size, size, n), np.linspace(-size, size, n))
    V = shape(x.ravel(), y.ravel())
    i = np.arange(n * n).reshape(n, n)
    a, b, c, d = i[:-1, :-1].ravel(), i[:-1, 1:].ravel(), i[1:, 1:].ravel(), i[1:, :-1].ravel()
    return V, np.vstack([np.c_[a, b, c], np.c_[a, c, d]])


def test_a_bent_sheet_lies_flat_at_its_eased_size():
    V, F = _patch(lambda x, y: np.c_[30 * np.sin(x / 30), y + 100, 30 * np.cos(x / 30)])
    U, W = flatten.lay_flat(V, F, .97, .945)
    assert np.ptp(U[:, 0]) == pytest.approx(40 * .945, rel=2e-3)
    assert np.ptp(U[:, 1]) == pytest.approx(40 * .97, rel=2e-3)
    assert np.linalg.det(flatten.gradients(U, F, W)).min() > 0


@pytest.mark.parametrize('sign', [1, -1])
def test_a_dome_and_a_saddle_spread_their_strain_without_folding(sign):
    V, F = _patch(lambda x, y: np.c_[x, y + 100, (x * x + sign * y * y) / -60])
    U, W = flatten.lay_flat(V, F, 1., 1.)
    s = np.linalg.svd(flatten.gradients(U, F, W), compute_uv=False)
    assert np.linalg.det(flatten.gradients(U, F, W)).min() > 0
    assert .75 < s.min() and s.max() < 1.25
    rim = U[flatten.loop(F)]
    assert Polygon(rim).is_valid and Polygon(rim).exterior.is_ccw


def test_a_firm_edge_keeps_its_length():
    V, F = _patch(lambda x, y: np.c_[x, y + 100, (x * x + y * y) / -60])
    rim, firm = flatten.loop(F), V[:, 0] > 19.99
    size = lambda U: sum(np.linalg.norm(U[a] - U[b]) for a, b in zip(rim, np.roll(rim, -1)) if firm[a] and firm[b])
    plain, held = (size(flatten.lay_flat(V, F, 1., 1., firm=f)[0]) for f in (None, firm))
    assert abs(held - size(V)) < .8 * abs(plain - size(V))


def test_cutting_triangles_adds_no_gap_and_loses_no_area():
    V, F = _patch(lambda x, y: np.c_[x, y, 0 * x])
    f = V[:, 0] * .3 + V[:, 1] - 1.234
    V2, F2, f2, (x,) = seams._split(V, F, f, [V[:, 0].copy()])
    m = trimesh.Trimesh(V2, F2, process=False)
    assert m.area == pytest.approx(1600., rel=1e-3)
    assert m.euler_number == 1
    s = np.sign(np.where(np.abs(f2) < 1e-9, 0, f2))[F2]
    assert not ((s.min(1) < 0) & (s.max(1) > 0)).any()       # every triangle lies on one side
    assert np.abs(x - V2[:, 0]).max() < 3.5                  # carried values follow their vertices


@pytest.mark.parametrize('way', [lambda P, a, b: pattern._inside(P, a, b), lambda P, a, b: verify._on_the_cloth(P, a, b)], ids=['pattern', 'checker'])
def test_a_line_of_cloth_goes_round_a_gap(way):
    """Across a U the straight line runs through air. The cloth goes round the bottom of the gap."""
    U = np.array([[0., 0.], [30., 0.], [30., 40.], [20., 40.], [20., 10.], [10., 10.], [10., 40.], [0., 40.]])
    a, b = np.array([[10., 30.], [5., 5.]]), np.array([[20., 30.], [25., 5.]])
    d = way(U, a, b)
    assert np.allclose(np.diag(d), [50., 20.], atol=.3)
    assert np.allclose(way(U[::-1], a, b), d, atol=1e-6)      # the direction of the outline does not matter


def test_long_triangles_are_split_without_changing_the_surface():
    V = np.array([[0., 0, 0], [50, 0, 0], [50, 9, 0], [0, 9, 0], [25, 4, 12]])
    F = np.array([[0, 1, 4], [1, 2, 4], [2, 3, 4], [3, 0, 4]])
    a = trimesh.Trimesh(V, F, process=False)
    b = trimesh.Trimesh(*surface.refine(V, F), process=False)
    assert b.edges_unique_length.max() <= surface.LONGEST and np.array_equal(b.vertices[:5], V)
    assert b.area == pytest.approx(a.area, rel=1e-9)
    assert trimesh.proximity.closest_point(a, b.triangles_center)[1].max() < 1e-9
    assert b.euler_number == a.euler_number            # still one sheet, no split edge left hanging
    assert (np.einsum('ij,ij->i', b.face_normals, a.face_normals[trimesh.proximity.closest_point(a, b.triangles_center)[2]]) > .999).all()


def test_laps_have_square_ends_and_stop_in_the_middle_of_a_slit():
    side = lambda x, y0, y1: np.c_[np.full(41, x), np.linspace(y0, y1, 41)]
    ring = np.array([[0., 0.], [20., 0.], [20., 30.], [12., 30.], [12., 10.], [10., 10.], [10., 30.], [0., 30.]])
    left, right = side(10., 10., 30.), side(12., 30., 10.)   # two sides of a 2 mm slit, cloth on the left
    w = [pattern._room(q, ring, 3.) for q in (left, right)]
    assert max(w[0].max(), w[1].max()) < 1.0
    cut = Polygon(pattern._lap(ring, list(zip((left, right), w))))
    assert cut.is_valid and cut.contains(Polygon(ring).buffer(-.05))
    assert cut.bounds == pytest.approx(Polygon(ring).bounds, abs=.05)
    outer = side(20., 0., 30.)
    big = Polygon(pattern._lap(ring, [(outer, pattern._room(outer, ring, 3.))]))
    assert big.area - Polygon(ring).area == pytest.approx(90., rel=.02)


def test_skirt_halves_are_the_cuff_release_strip_without_its_fold():
    back, palm, coupon, info = pattern._collar_skirt([87., 90.5])
    q = cuff.strip()
    half, low = q['length'] / 2, cuff.WRAP
    whole = [back.cut + [0., low], palm.cut + [half, low]]
    assert np.vstack(whole).min(0) == pytest.approx([0., low]) and np.vstack(whole).max(0) == pytest.approx([q['length'], q['height']])
    strip = Polygon([[0, low], [q['length'], low], [q['length'], q['height']], [0, q['height']]])
    for p in whole:
        assert Polygon(p).is_valid and strip.buffer(.001).contains(Polygon(p))
    screws = [r for w, *r in q['holes'] if w == 'screw']                # same place, both on the palm half
    assert not back.holes and len(palm.holes) == 2
    for (_, h), (x0, x1, y0, y1) in zip(palm.holes, screws):
        assert (*(h.min(0) + [half, low]), *(h.max(0) + [half, low])) == pytest.approx((x0, y0, x1, y1))
    x0, x1, y0, y1 = next(r for w, *r in q['holes'] if w == 'key')       # nothing is left where the key and the cord ends go
    key = Polygon([[x0, y0], [x1, y0], [x1, y1], [x0, y1]])
    assert all(Polygon(p).intersection(key).area < .01 for p in whole)
    assert info['stretch_while_bonding_pct'] == dict(BACK=round(100 * (87. / half - 1), 1), PALM=round(100 * (90.5 / half - 1), 1))
    lines = [p[0, 0] for k, p, _ in coupon.lines if k == 'gauge']
    assert lines[1] - lines[0] == 50.


def test_cord_stitches_stay_on_cloth_and_leave_both_ends_free():
    back, palm, *_ = pattern._collar_skirt([87., 90.5])
    for p, free in ((back, 0.), (palm, palm.cut[:, 0].max())):          # the end at the little finger
        cloth = Polygon(p.cut).difference(unary_union([Polygon(h) for _, h in p.holes]))
        rows = [q for k, q, _ in p.lines if k == 'cord']
        for (a, y), (b, _) in rows:
            assert y + pattern.RAW_Y == pytest.approx(np.mean(pattern.ROWS))
            for x in np.linspace(a + .01, b - .01, 20):                  # both needle rows of the zigzag have cloth
                assert all(cloth.buffer(.001).contains(Point(x, r - pattern.RAW_Y)) for r in pattern.ROWS)
        assert min(abs(q[:, 0] - free).min() for q in rows) == pytest.approx(pattern.BARE / 2 * cuff.EASE, abs=.01)
    q = cuff.strip()['cord'] + pattern.TO_KNOT                           # drawn in once the glove is seated, so it only has to go round the wrist
    assert (pattern.CORD_CUT - q) / 2 == pytest.approx(pattern.CORD_END, abs=1.)
    assert pattern.CORD < pattern.SPACER < abs(np.ptp(pattern.ROWS))     # room for the joint, and still between the needle rows


def _arc(radius, turn, n=61):
    t = np.linspace(-turn / 2, turn / 2, n)
    return radius * np.c_[np.sin(t), -np.cos(t)]                         # bulges down, cloth above, on the left


@pytest.mark.parametrize('kind, sign', [('notch', 1), ('snip', -1)])
def test_a_lap_gets_notches_where_it_is_long_and_snips_where_it_is_short(kind, sign):
    q = _arc(9., 2.4)                                                    # a fingertip, 2 mm lap
    if sign < 0:
        q = (q * [1, -1])                                                # a web: the edge curves into the piece
    n = pattern._right(q)
    w = np.full(len(q), 2.)
    cloth = np.vstack([q, [[30., 40.], [-30., 40.]]])
    cut = pattern._lap(cloth, [(q, w)])
    assert not pattern._relief(q, q.copy(), w, cut, [])                  # edges that already lie flat together need nothing
    got = pattern._relief(q, q * [1, -1], w, cut, [])                    # both pieces curve the same way, as round a tip or in a web
    assert got and {k for k, _ in got} == {kind}
    for _, c in got:
        assert LineString(q).distance(Point(c[1])) == pytest.approx(.8, abs=.05)
        assert LineString([*cut, cut[0]]).distance(Point(c[0])) < .01
    ring = LineString([*cut, cut[0]])
    at = sorted(ring.project(Point(c[0])) for k, c in got if k == 'snip')
    assert not at or min(np.diff(at)) >= pattern.MOUTHS - .01            # no narrow tabs between two snips
    straight = np.c_[np.linspace(0, 30, 61), np.zeros(61)]
    assert not pattern._relief(straight, straight, w, pattern._lap(np.vstack([straight, [[30., 20.], [0., 20.]]]), [(straight, w)]), [])


def test_a_web_too_tight_for_its_snips_is_refused():
    q = _arc(3., 2.4) * [1, -1]
    cut = pattern._lap(np.vstack([q, [[30., 40.], [-30., 40.]]]), [(q, np.full(len(q), 2.5))])
    with pytest.raises(ValueError, match='No room for .* snips'):
        pattern._relief(q, q * [1, -1], np.full(len(q), 2.5), cut, [])


def test_no_strip_lap_reaches_a_nail():
    seam = np.c_[np.zeros(81), np.linspace(0, 40, 81)]
    nail = np.array([[-9., 30.], [-1.5, 30.], [-1.5, 42.], [-9., 42.]])
    for web_last in (False, True):
        q = seam[::-1] if web_last else seam
        i = pattern._switch(q, web_last, {'index': nail}, 3.)
        assert 26. < q[i, 1] < 28.                                       # 3.5 mm before the nail, counted from the web
        assert Point(q[i]).distance(Polygon(nail)) >= 3. + pattern.NAIL_CLEAR - .5
    assert pattern._switch(seam, False, {'thumb': nail + [100., 0.]}, 3.) is None
    assert seam[pattern._switch(seam, False, {}, 3.), 1] == pytest.approx(40. - pattern.NO_NAIL, abs=.5)


def _small_kit():
    """A made-up kit that has every kind of drawing in it."""
    ring = np.array([[0., 0.], [80., 0.], [80., 150.], [0., 150.]])
    names = ['BACK', 'PALM', *seams.SIDES]
    P = {}
    for i, n in enumerate(names):
        s = 1. if i < 2 else .3
        o = ring * [s, s * 1.3 if i > 1 else 1.]
        p = pattern.Piece(n, n, o, {'S1': (0., 80 * s)}, o * 1.02)
        p.marks = [('S1.1', np.array([40. * s, 0.]), np.array([0., 1.]), np.zeros(3))]
        p.notes = [(n[-6:], o.mean(0), 2.)]
        P[n] = p
    *extra, info = pattern._collar_skirt([87., 90.5])
    P.update({p.name: p for p in extra})
    return dict(pieces=P, release='p58', revision=7, kit_id='0123456789', thumb_end_mark='S2.3', source_plan='poses62', source_stl_sha256='0' * 64, skirt=info, dots=dict(total=9, left_off=1),
                stretch=dict(BACK=dict(max_pct=30., p95_pct=20.)), ease=[dict(seam='S2', between=['S2.1', 'S2.2'], longer='PALM', by_mm=1.3, over_mm=20., pct=6.5)],
                entry=dict(must_pass_mm=dict(rest=300.), stretch_above_openings_pct=dict(rest=-6.), stretch_with_openings_spread_deg_pct={'60': dict(rest=-2.)},
                           second_check=dict(loop_mm=350., stretch_above_openings_pct=9., stretch_with_openings_spread_deg_pct={'60': 22.})))


@pytest.fixture
def laps(monkeypatch):
    kit = _small_kit()
    kit['pieces']['BACK'].laps = {f'B{i}': [.5, 2.] for i in range(1, 9)}
    return kit


@pytest.mark.parametrize('paper', ['a4', 'letter'])
def test_pages_hold_whole_pieces_and_a_square_to_measure(laps, paper):
    sheets = render.pages(laps, paper)
    assert [n for s in sheets for n in s['names']] == list(laps['pieces'])
    assert all(s['scale'][1] >= 30. for s in sheets)


def test_a_piece_too_big_for_the_page_is_refused(laps):
    laps['pieces']['BACK'].cut = laps['pieces']['BACK'].cut * 2.5
    with pytest.raises(ValueError, match='does not fit whole'):
        render.pages(laps, 'a4')


def test_svg_is_one_to_one_and_not_mirrored(laps, tmp_path):
    render.render_master_svg(laps, tmp_path / 'k.svg')
    text = (tmp_path / 'k.svg').read_text()
    drawn = [np.array([[float(v) for v in xy.split()] for xy in d.split('L')]) * [1, -1]
             for d in __import__('re').findall(r'<path d="M([^"Z]+)Z" class="cut"', text)]
    for p in laps['pieces'].values():
        assert min(verify._match(p.cut, d) for d in drawn) < .002
    odd = np.array([[0., 0.], [9., 0.], [4., 7.], [0., 5.]])
    assert verify._match(odd, odd * [-1, 1]) > 1.            # a mirrored outline never matches


def test_pdf_reads_back_at_full_size(laps, tmp_path):
    pytest.importorskip('reportlab')
    pymupdf = pytest.importorskip('pymupdf')
    info = render.render_pdf(laps, tmp_path / 'k.pdf', 'letter')
    assert info['pages'] == 5 and info['pieces_split_over_pages'] == 0
    with pymupdf.open(str(tmp_path / 'k.pdf')) as d:
        assert [d[0].rect.width * 25.4 / 72, d[0].rect.height * 25.4 / 72] == pytest.approx([215.9, 279.4], abs=.01)
        words = ' '.join(p.get_text() for p in d)
    assert 'never bond' in words.lower() and 'No glove has been sewn' in words
    assert words.count('HOLD') >= 5 and 'do not cut a full glove' in words and 'UNPOWERED' in words


def _table(path):
    """Cut lines of a DXF, as the checker reads them."""
    lines = {n: [(np.array([q[:2] for q in e.get_points()]), e.closed) for e in __import__('ezdxf').readfile(str(path)).modelspace().query(f'LWPOLYLINE[layer=="{n}"]')] for n in ('CUT', 'RELIEF')}
    return [([q for q, shut in lines['CUT'] if shut], [q for q, _ in lines['RELIEF']])]


def test_dxf_and_pdf_hold_the_same_cuts_and_any_difference_shows(laps, tmp_path):
    pytest.importorskip('reportlab')
    pytest.importorskip('ezdxf')
    pymupdf = pytest.importorskip('pymupdf')
    p = laps['pieces']['PALM']
    p.cut = np.array([[0., 0.], [80., 0.], [80., 120.], [55., 150.], [0., 140.]])                      # no two sides alike
    p.relief = [('snip', np.array([[80., 60.], [78., 60.]])), ('notch', np.array([[0., 40.], [2., 41.], [0., 42.]]))]
    render.render_pdf(laps, tmp_path / 'k.pdf', 'a4')
    render.render_dxf(laps, tmp_path / 'k.dxf')
    first = (tmp_path / 'k.dxf').read_bytes()
    render.render_dxf(laps, tmp_path / 'k.dxf')
    assert first == (tmp_path / 'k.dxf').read_bytes()                    # the same kit gives the same file
    table = _table(tmp_path / 'k.dxf')
    with pymupdf.open(str(tmp_path / 'k.pdf')) as d:
        paper = verify._black(d)
    assert len(table[0][1]) == 2 and verify._same_cuts(table, paper) < .01
    change = lambda f: [([f(q) for q in shut], [f(q) for q in open_]) for shut, open_ in table]
    assert verify._same_cuts(change(lambda q: q * 1.002), paper) > .05                                 # scaled by 0.2 %
    assert verify._same_cuts(change(lambda q: q * [-1, 1]), paper) > .05                               # mirrored
    shut, open_ = table[0]
    assert verify._same_cuts([(shut, [open_[0] + [0., .3], *open_[1:]])], paper) > .05                 # one relief cut moved by 0.3 mm
    assert verify._same_cuts([(shut, open_[1:])], paper) > .05 and verify._same_cuts([(shut[1:], open_)], paper) > .05


def test_missing_reportlab_names_the_file_and_the_way_round():
    with mock.patch.dict('sys.modules', {'reportlab': None, 'reportlab.pdfgen': None}):
        with pytest.raises(RuntimeError, match='requirements-drawings.txt.*--papers none'):
            render._require_reportlab()


def test_verifier_shares_no_code_with_the_generator():
    names = set()
    for node in ast.walk(ast.parse((HERE / 'verify.py').read_text())):
        if isinstance(node, ast.ImportFrom):
            names.add(('.' * node.level) + (node.module or ''))
    assert not [n for n in names if n.startswith('.') or 'seam_pattern' in n]


# --- with the exported glove ------------------------------------------------------------------

real = pytest.mark.skipif(not STL, reason='set HAND20_SEAM_TEST_STL to the exported neutral balanced_glove.stl')


@pytest.fixture(scope='module')
def made(tmp_path_factory):
    out = tmp_path_factory.mktemp('kit')
    papers = ('a4', 'letter')
    try:
        import reportlab  # noqa: F401
    except ImportError:
        papers = ()
    r = cli.generate_full_seam_kit(STL, out, papers=papers)
    data = json.loads(next(out.glob('*_data.json')).read_text())
    with np.load(next(out.glob('*_net.npz'))) as z:
        net = {k: z[k] for k in z.files}
    return out, r, data, net


def _nails():
    folder = Path(STL).parent
    return next(f for f in (folder, folder / 'stl', folder.parent / 'stl') if (f / 'balanced_index_nail.stl').exists())


@real
def test_real_kit_passes_the_independent_check(made):
    out, r, data, _ = made
    got = verify.verify(out, STL, _nails(), rest_stl=REST)
    assert got['passed'], got['failures']
    assert len(data['pieces']) == 13 and len(data['seam_graph']['joins']) == 25          # the skirt is two halves
    assert [r['manifest'][k] for k in ('joins', 'openings')] == [25, 2]
    assert [f[0] for f in data['seam_graph']['flaps']] == ['BACK.E2', 'BACK.E3']
    assert '/Users' not in (out / 'pattern_manifest.json').read_text() + json.dumps(data)


@real
def test_real_kit_asks_no_more_of_the_cloth_than_it_says(made):
    s = made[1]['kit']['stretch']
    assert max(v['max_pct'] for v in s.values()) < 40. and max(v['turned_over_mm2'] for v in s.values()) < .05


def _mirror_palm(d, n):
    p = d['pieces']['PALM']
    for k in ('stitch', 'cut'):
        p[k] = [[-x, y] for x, y in p[k]]
    p['marks'] = [[k, [-q[0], q[1]], x] for k, q, x in p['marks']]
    a, b = n['flat_start'][1:3]
    n['flat'][a:b, 0] *= -1


def _stretch_back(d, n):
    d['pieces']['BACK']['stitch'] = [[x * 1.06, y] for x, y in d['pieces']['BACK']['stitch']]


def _move_a_mark(d, n):
    m = next(m for m in d['pieces']['PALM']['marks'] if m[0] == 'S3.3')
    m[1] = next(q for k, q, _ in d['pieces']['PALM']['marks'] if k == 'S3.4')


def _lose_a_patch(d, n):
    keep = np.linalg.norm(n['hand'][n['faces']].mean(1) - n['hand'][n['faces'][5000]].mean(0), axis=1) > 3.
    n['faces'], n['panel'] = n['faces'][keep], n['panel'][keep]


def _sew_end_for_end(d, n):
    j = next(j for j in d['seam_graph']['joins'] if j[0].endswith('.S1'))
    j[2] = 'start-start'


def _outward(line):
    t = np.gradient(line, axis=0)
    return np.c_[t[:, 1], -t[:, 0]] / np.linalg.norm(t, axis=1, keepdims=True)


def _band(p, seam, width):
    """Cloth of the given width outside one edge of a piece."""
    e = verify._edge(p, seam)
    return Polygon([*e, *(e + width * _outward(e))[::-1]]).buffer(0)


def _set_cut(p, shape):
    p['cut'] = np.array(shape.buffer(.02).buffer(-.02).exterior.coords)[:-1].tolist()


def _lap_under_the_nails(d, n):
    """The strip lap runs on to the tip, under the nail, and BACK has none. Only the outlines change, no table does."""
    p, b = d['pieces']['FOURCHETTE_INDEX_OUTER'], d['pieces']['BACK']
    _set_cut(p, Polygon(p['cut']).union(_band(p, 'B1', 3.)))
    _set_cut(b, Polygon(b['cut']).difference(_band(b, 'B1', 4.)).union(Polygon(b['stitch'])))


def _slit_laps_as_in_revision_1(d, n):
    """BACK carries a lap of half a millimetre in its finger slit and the strip has none."""
    p, b = d['pieces']['FOURCHETTE_MIDDLE_INNER'], d['pieces']['BACK']
    _set_cut(p, Polygon(p['cut']).difference(_band(p, 'B2', 4.)).union(Polygon(p['stitch'])))
    _set_cut(b, Polygon(b['cut']).union(_band(b, 'B2', .5)))


def _no_relief(name):
    def fault(d, n):
        d['pieces'][name]['relief'] = []
    fault.__name__ = f'no_relief_on_{name.lower()}'
    return fault


def _snip_through_the_stitches(d, n):
    p = d['pieces']['FOURCHETTE_MIDDLE_INNER']
    c = next(c for k, c in p['relief'] if k == 'snip')
    c[1] = (np.array(c[0]) + 1.25 * (np.array(c[1]) - c[0])).tolist()


def _two_snips_in_one_place(d, n):
    """As happened while this was written."""
    p = d['pieces']['FOURCHETTE_MIDDLE_INNER']
    c = next(c for k, c in p['relief'] if k == 'snip')
    p['relief'].append(['snip', [[x + .4, y] for x, y in c]])


def _ripple(p, seam, more):
    """The same line, but its cloth edge is longer by this share. Too small to see on paper."""
    e, q = verify._edge(p, seam), np.array(p['stitch'])
    along = lambda q: np.r_[0, np.cumsum(np.linalg.norm(np.diff(q, axis=0, append=q[:1]), axis=1))]
    old = along(q)
    v, step = _outward(e), np.linalg.norm(np.diff(e, axis=0), axis=1).mean()
    for i, x in enumerate(e[2:-2:2], 2):
        j = np.linalg.norm(q - x, axis=1).argmin()
        if np.linalg.norm(q[j] - x) < .01:
            q[j] += v[2 * (i - 2) + 2] * step * np.sqrt((1 + more) ** 2 - 1)
    p['stitch'], new = q.tolist(), along(q)
    p['edges'] = {k: np.interp(ab, old, new).tolist() for k, ab in p['edges'].items()}       # edges are kept as places along the line


def _surplus_on_the_sewn_part_of_the_thumb(d, n):
    """As in revision 2: too long where it is sewn. The open part below it can take none of that up."""
    _ripple(d['pieces']['PALM'], 'S2', .04)


def _both_edges_too_long_for_the_hand(d, n):
    for k in ('BACK', 'PALM'):
        _ripple(d['pieces'][k], 'S1', .06)


def _narrow_tab_between_two_snips(d, n):
    p = d['pieces']['FOURCHETTE_MIDDLE_INNER']
    a, b = [c for k, c in p['relief'] if k == 'snip'][:2]
    ring = LineString([*p['cut'], p['cut'][0]])
    s, t = (ring.project(Point(c[0])) for c in (a, b))
    b[0] = list(ring.interpolate(s + 1.4 * np.sign(t - s)).coords[0])


def _loop_told_too_short(d, n):
    d['entry']['must_pass_mm'] = {k: 263.38 for k in d['entry']['must_pass_mm']}


def _straight_hand_called_easy(d, n):
    d['entry']['second_check']['stretch_above_openings_pct'] = 2.


def _one_pull_thread_through_both_halves(d, n):
    d['skirt']['pull_threads'] = 1


def _cord_too_short_to_tie(d, n):
    d['skirt']['cord_cut_mm'] = 240.


def _no_room_for_the_cord_joint(d, n):
    d['skirt']['sew_over_mm'] = d['skirt']['cord_mm']


def _hide_the_thumb_easing(d, n):
    d['ease'] = [e for e in d['ease'] if e['seam'] != 'B7']


def _ease_the_wrong_piece(d, n):
    next(e for e in d['ease'] if e['seam'] == 'B7')['longer'] = 'BACK'


def _swap_web_and_tip(d, n):
    """As happened while this was written."""
    q = d['pieces']['BACK']['points']
    i, j = (next(i for i, x in enumerate(q) if x[0] == k) for k in ('W1', 'tip 1'))
    q[i][0], q[j][0], q[i][1], q[j][1] = 'tip 1', 'W1', 'tip', 'web'


def _sew_one_opening_shut(d, n):
    g = d['seam_graph']
    g['joins'].append(g['flaps'].pop())
    g['open'] = [x for x in g['open'] if not x.endswith('.E3')]


def _narrow_flap(d, n):
    b = d['pieces']['BACK']
    e = verify._edge(b, 'E3')
    v = _outward(e)
    _set_cut(b, Polygon(b['cut']).difference(Polygon([*(e + 3. * v), *(e + 12. * v)[::-1]]).buffer(0)))


def _thumb_slit_as_short_as_in_revision_6(d, n):
    """The upper 40 mm of the thumb opening sewn shut: the relaxed hand would need elastic cloth again."""
    for q in ('BACK', 'PALM'):
        e = d['pieces'][q]['edges']
        (a, b), (c, f) = e['E2'], e['S2']
        if abs(b - c) < 1e-6:
            e['E2'], e['S2'] = [a, b - 40.], [b - 40., f]
        else:
            e['E2'], e['S2'] = [a + 40., b], [c, a + 40.]


def _no_lap_beside_the_thumb(d, n):
    b = d['pieces']['BACK']
    e = verify._edge(b, 'E2')
    e = e[:60] if b['edges']['E2'][0] > b['edges']['S2'][0] else e[-60:]
    v = _outward(e)
    _set_cut(b, Polygon(b['cut']).difference(Polygon([*(e + 1.5 * v), *(e + 6. * v)[::-1]]).buffer(0)))


def _flap_as_wide_as_in_revision_3(d, n):
    b = d['pieces']['BACK']
    _set_cut(b, Polygon(b['cut']).union(_band(b, 'E2', 8.)))


def _thumb_lap_over_the_wires(d, n):
    b = d['pieces']['BACK']
    _set_cut(b, Polygon(b['cut']).union(_band(b, 'E2', 6.4)))


def _tell_less_stretch(d, n):
    d['entry']['stretch_with_openings_spread_deg_pct']['60'] = {k: 11. for k in d['entry']['must_pass_mm']}


def _other_skin(d, n):
    d['source_stl_sha256'] = '0' * 64


CAUGHT_BY = dict(lap_under_the_nails='lap_edge_to_nail_mm', slit_laps_as_in_revision_1='least_lap_mm', no_relief_on_fourchette_middle_inner='lap_edge_short',
                 no_relief_on_back='lap_edge_short', snip_through_the_stitches='relief_cuts_stop', two_snips_in_one_place='relief_cuts_least', hide_the_thumb_easing='easing_not_as_printed',
                 ease_the_wrong_piece='easing_not_as_printed', swap_web_and_tip='junction_faults', sew_one_opening_shut='wrist_openings',
                 narrow_flap='flap_width', thumb_slit_as_short_as_in_revision_6='stretch_above_openings', no_lap_beside_the_thumb='lap_of_the_narrow_part', flap_as_wide_as_in_revision_3='flap_width_above_the_collar', thumb_lap_over_the_wires='lap_to_loose_wires_least', tell_less_stretch='entry_stretch_told',
                 surplus_on_the_sewn_part_of_the_thumb='sewn_edges_differ', both_edges_too_long_for_the_hand='edge_longer_than_the_hand', narrow_tab_between_two_snips='cloth_between_relief',
                 loop_told_too_short='loop_designed_for', straight_hand_called_easy='straight_hand_told', one_pull_thread_through_both_halves='pull_threads', cord_too_short_to_tie='cord_left_to_tie', no_room_for_the_cord_joint='room_for_cord')


@real
@pytest.mark.parametrize('fault', [_mirror_palm, _stretch_back, _move_a_mark, _lose_a_patch, _sew_end_for_end, _lap_under_the_nails, _other_skin,
                                   _slit_laps_as_in_revision_1, _no_relief('FOURCHETTE_MIDDLE_INNER'), _no_relief('BACK'), _snip_through_the_stitches,
                                   _two_snips_in_one_place, _hide_the_thumb_easing, _ease_the_wrong_piece, _swap_web_and_tip, _sew_one_opening_shut, _narrow_flap, _thumb_slit_as_short_as_in_revision_6, _no_lap_beside_the_thumb, _flap_as_wide_as_in_revision_3, _thumb_lap_over_the_wires, _tell_less_stretch,
                                   _surplus_on_the_sewn_part_of_the_thumb, _both_edges_too_long_for_the_hand, _narrow_tab_between_two_snips, _loop_told_too_short, _straight_hand_called_easy,
                                   _one_pull_thread_through_both_halves, _cord_too_short_to_tie, _no_room_for_the_cord_joint],
                         ids=lambda f: f.__name__.strip('_'))
def test_planted_faults_are_caught(made, fault):
    out, _, data, net = made
    d, n = copy.deepcopy(data), {k: v.copy() for k, v in net.items()}
    fault(d, n)
    got = verify.verify(out, STL, _nails(), data=d, net=n, samples=8000, prints=False)
    assert not got['passed']
    if fault.__name__.strip('_') in CAUGHT_BY:                           # and for the right reason
        assert any(f.startswith(CAUGHT_BY[fault.__name__.strip('_')]) for f in got['failures']), got['failures']


@real
def test_a_black_line_that_is_not_a_cut_is_caught(made, tmp_path):
    pymupdf = pytest.importorskip('pymupdf')
    out, _, data, _ = made
    f = next(out.glob('*_a4_1to1.pdf'), None)
    if f is None:
        pytest.skip('needs reportlab')
    seen = {}
    with pymupdf.open(str(f)) as doc:
        verify._ink('as made', doc, data, lambda k, v, ok: seen.update({k: ok}))
        assert all(seen.values())
        doc[2].draw_line((3., 100.), (60., 100.), color=(0, 0, 0))       # black, and 1 mm from the edge of the paper
        verify._ink('spoilt', doc, data, lambda k, v, ok: seen.update({k: ok}))
        doc[4].insert_text((200., 60.), 'caption', fontsize=8)
        doc[4].draw_rect((190., 58., 330., 200.), color=(.04, .48, .36))     # as happened: the scale square drawn over a caption
        verify._ink('square', doc, data, lambda k, v, ok: seen.update({k: ok}))
    assert not seen['spoilt: black lines that are not cuts'] and not seen['spoilt: least margin of any ink mm']
    assert seen['spoilt: text on a cut line, the square or other text'] and not seen['square: text on a cut line, the square or other text']


@real
def test_pages_of_another_kit_at_another_size_or_without_words_are_caught(made):
    pymupdf = pytest.importorskip('pymupdf')
    out, _, data, _ = made
    f = next(out.glob('*_a4_1to1.pdf'), None)
    if f is None:
        pytest.skip('needs reportlab')
    number = f'Kit {data["kit_id"]}'

    def failed(doc, number=number):
        seen = {}
        verify._sheets('x', doc, data, number, lambda k, v, ok: seen.update({k[3:9]: ok}))
        return {k for k, ok in seen.items() if not ok}
    with pymupdf.open(str(f)) as doc, pymupdf.open() as small:
        assert not failed(doc)
        assert failed(doc, 'Kit 0000000000') == {'pages '}               # a page of another kit
        for page in doc:                                                 # printed with "fit to page"
            small.new_page(width=page.rect.width, height=page.rect.height).show_pdf_page(page.rect * .97, doc, page.number)
        assert failed(small) == {'pages '}
        doc.new_page()                                                   # no crosses, no words
        assert failed(doc) == {'pages ', 'words '}


@real
def test_a_changed_dxf_or_kit_number_fails_the_whole_check(made, tmp_path):
    ezdxf = pytest.importorskip('ezdxf')
    out, *_ = made
    if not list(out.glob('*.pdf')):
        pytest.skip('needs reportlab')
    __import__('shutil').copytree(out, tmp_path / 'k')
    f = next((tmp_path / 'k').glob('*.dxf'))
    doc = ezdxf.readfile(str(f))
    for e in doc.modelspace().query('LWPOLYLINE'):
        e.scale(1.002, 1.002, 1.)
    doc.saveas(str(f))
    g = next((tmp_path / 'k').glob('*_data.json'))
    g.write_text(json.dumps({**json.loads(g.read_text()), 'kit_id': '0000000000'}))
    got = verify.verify(tmp_path / 'k', STL, _nails(), samples=8000)
    assert not got['passed']
    for start in ('kit_number', f'{f.name}: worst outline', f'{f.stem[:-5]}_a4_1to1.pdf: cut lines against the DXF', f'{f.stem[:-5]}_letter_1to1.pdf: cut lines against the DXF'):
        assert any(x.startswith(start) for x in got['failures']), (start, got['failures'])


def test_a_label_stays_on_its_own_finger():
    two = Polygon([[0, 0], [21, 0], [21, 30], [11, 30], [11, 3], [10, 3], [10, 30], [0, 30]])          # two fingers, a narrow slit
    label = render._label_box(np.array([7., 20.]), 1.6, 'tip 4')
    full = Polygon([[1, 4], [9.9, 4], [9.9, 29], [1, 29]])                  # no room left high on its own finger
    free = render._find(label, two.buffer(-.1), full, 20.)
    held = render._find(label, two.buffer(-.1), full, 40., anchor=np.array([9.8, 20.]))
    assert free is not None and 7. + free[0] > 11.                       # it used to jump over
    assert held is None or 7. + held[0] < 10.
