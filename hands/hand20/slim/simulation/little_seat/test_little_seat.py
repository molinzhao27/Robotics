"""The offline exercise preserves the full R120 L8 approach. Needs no export."""
import numpy as np
import pytest

from slim import profile as P
from slim.architecture import motion_guard as G
from slim.simulation.little_seat import check as C


def test_candidate_is_the_production_approach_without_press_approval():
    from slim import reach
    c, q = C.candidate(), C.poses()
    assert c['authoritative'] is False and c['motor_approval'] is False and c['retreat'] == c['approach'][::-1]
    assert c['approach'] == ['rest', 'transit', 'pregrasp', 'near', 'seat']
    assert q['seat'] == P.pose('pinch_little') and q['transit'] == P.pose('open')
    assert q['rest'] == P.pose('rest')
    native = reach.get_path('rest', 'contact_little')['waypoints']
    assert [w['q_deg'] for w in native] == [[q[k][j] for j in P.JOINTS] for k in c['approach']]
    for name in ('pregrasp', 'near'):
        moved = {j for j in q[name] if q[name][j] != q['seat'][j]}
        assert moved and all(j.startswith(('little_', 'thumb_')) for j in moved)
    for name in c['approach']:
        assert not P.motion_warnings(q[name]) and not G.plate_warnings(q[name])
        assert min(P.curl_gaps(q[name]).values()) >= 2.2


def test_loaded_contact_is_weighted_by_force_and_needs_the_whole_hold():
    hit = lambda n, y: (n, np.array([0, y, 0.]), np.zeros(3), np.array([n, 0, 0]))
    rows = [(1.2, [hit(1., 10.), hit(3., 14.)]), (1.3, [hit(1., 10.), hit(3., 14.)])]
    r = C.loaded(rows)
    assert r['little_mm'][1] == 13. and r['normal_N'] == 4. and r['drift_mm'] == 0
    assert C.loaded(rows + [(1.4, [])]) is None and C.loaded([]) is None


def test_mesh_fills_the_solid():
    trimesh = pytest.importorskip('trimesh')
    m = trimesh.creation.icosphere(subdivisions=3, radius=4.)
    x, t, skin = C.tets(m, .8)
    v = C._vol6(x, t) / 6
    assert (v > 0).all() and v.sum() == pytest.approx(m.volume, rel=.03)
    assert np.median(abs(np.linalg.norm(x[skin], axis=1) - 4)) < .1 * .8                # a tenth of a cell


def test_another_pad_study_is_refused(tmp_path):
    for f in C.METHOD_SHA:
        (tmp_path / f).write_text('{}')
    with pytest.raises(ValueError, match='not the pad study'):
        C.method(tmp_path)
