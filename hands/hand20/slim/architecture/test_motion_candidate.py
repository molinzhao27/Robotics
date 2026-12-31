"""Tests for motion_candidate.py. They hold for any skeleton, so no angle of one hand is pinned here."""
import numpy as np
import pytest

from slim import profile as P
from slim import reach
from slim.architecture import motion_candidate as C
from slim.architecture import motion_guard as G

KINDS = {'axis_limit', 'thumb_cmc_floor', 'neighbour_gap', 'pip_cap', 'self_curl', 'drive_box'}


@pytest.fixture(scope='module')
def result():
    return C.report()


def test_records_match_the_profile_warnings_one_to_one():
    rng, seen = np.random.default_rng(7), set()
    lo, hi = np.array([j.limits for j in P.joints()], float).T
    for i in range(400):
        q = dict(zip(P.JOINTS, rng.uniform(lo - 2 * (i % 2), hi + 2 * (i % 2)).tolist()))
        rows = C.constraints(q)
        assert tuple(r['text'] for r in rows) == P.motion_warnings(q)
        for r in rows:
            assert r['margin'] < 0 and set(r['joints']) <= set(P.JOINTS)
            assert (r['scope'] == 'axis') == (r['kind'] == 'axis_limit')
            words = {'axis_limit': 'outside', 'thumb_cmc_floor': 'below 5', 'neighbour_gap': 'strip gap',
                     'pip_cap': 'is over', 'self_curl': 'curls to', 'drive_box': 'box gap'}
            assert words[r['kind']] in r['text']
            seen.add(r['kind'])
    assert seen == KINDS


def test_an_unknown_profile_rule_is_not_dropped(monkeypatch):
    monkeypatch.setattr(P, 'motion_warnings', lambda q, **k: ('a new rule',))
    with pytest.raises(RuntimeError, match='a new rule'):
        C.constraints('neutral')


def test_all_published_moves_are_kept_and_only_changed_ends_are_moved(result):
    table = reach.load_table(verify_endpoints=False)
    rows = C.published_paths()
    assert [r['id'] for r in rows] == [r['id'] for r in table['paths']] and len(rows) == 44
    for r, t in zip(rows, table['paths']):
        old = [dict(zip(P.JOINTS, w['q_deg'])) for w in t['waypoints']]
        assert len(old) == len(r['waypoints']) and r['waypoints'][1:-1] == old[1:-1]
        assert r['ends_moved'] or r['waypoints'] == old
    changed = {**P.POSES, 'fist': {**P.pose('fist'), 'index_mcp': P.pose('fist')['index_mcp'] - 1.}}
    moved = {n for r in C.published_paths(changed) for n in r['ends_moved']}
    assert {'fist', 'fist+fan'} <= moved


def test_probes_bracket_the_curl_surface(result):
    assert result['unexpected'] == []
    kinds = {r['id'].split(':')[1] for r in result['moves'] if r['kind'] == 'inside'}
    assert kinds == set(P.FINGERS)
    for r in result['moves']:
        assert r['verdict'] in ('refused', 'needs_mesh')
        if r['kind'] == 'outside':
            assert {c['kind'] for c in r['constraints']} & {'self_curl', 'pip_cap', 'plate_curl'}
            assert all(c['scope'] == 'coupled' for c in r['constraints'])


def test_two_allowed_ends_do_not_allow_the_straight_leg():
    """The curl surface is hollow: open DIP before trading PIP for DIP."""
    top = P.CONFIG['finger_limits']['mcp'][1]
    ends = [r['waypoints'][-1] for r in C.limit_probes() if r['kind'] == 'inside' and ':little:' in r['id']
            and r['waypoints'][-1]['little_mcp'] == top]
    a, b = ends[0], ends[-1]
    assert not P.motion_warnings(a) and not P.motion_warnings(b)
    assert C.screen([a, b])['verdict'] == 'refused'
    assert C.screen([a, {**a, 'little_dip': 0.}, {**b, 'little_dip': 0.}, b])['verdict'] == 'needs_mesh'


def test_slider_ranges_keep_the_axis_travel():
    pose = {'little_mcp': 95., 'little_pip': 90., 'little_dip': 0.}
    r = C.bend_ranges(pose, 'little')
    assert r['little_dip']['axis'] == [0., 80.] and 0. < r['little_dip']['now'][1] < 80.
    at = r['little_dip']['now'][1]
    assert not G.plate_warnings({**pose, 'little_dip': at}) and G.plate_warnings({**pose, 'little_dip': at + .01})
    assert C.bend_ranges({**pose, 'little_dip': 80.}, 'little')['little_dip']['now'] is None


def test_same_samples_as_the_guard():
    rng = np.random.default_rng(3)
    lo, hi = np.array([j.limits for j in P.joints()], float).T
    for scale in (.1, .3, .6):
        for _ in range(12):
            a, b = rng.uniform(lo, hi) * scale, rng.uniform(lo, hi) * scale
            mine, guard = C.screen([dict(zip(P.JOINTS, v.tolist())) for v in (a, b)]), G._screen_leg(a, b)
            assert (mine['verdict'] == 'refused') == bool(guard)
            if guard:
                assert guard == f"broad screen at {mine['at']:.3f}: {mine['constraints'][0]['text']}"
