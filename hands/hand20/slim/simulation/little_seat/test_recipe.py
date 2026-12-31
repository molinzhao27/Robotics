"""The recipe refuses anything it was not recorded for. Needs no export."""
import copy
import hashlib
import json

import numpy as np
import pytest

from slim import profile as P
from slim.architecture import motion_guard as G
from slim.simulation.little_seat import check as C, recipe as R


def good():
    c = dict(steady_N=1.19, least_hold_N=1.18, peak_normal_N=1.2, peak_total_N=1.2, little_mm=[-8., 17.4, 1.2], from_skirt_edge_mm=9.8,
             stray_pad_N=0., stray_pad_touches=0, open_gap_mm=1.7, end_q=[0.] * 20)
    return dict(cycles=[dict(copy.deepcopy(c), cycle=i) for i in (1, 2, 3)], planned=3, other_contacts={}, peak_torque_Nm=.07, past_limit_deg=0., thumb_cmc_deg=19.)


def test_recipe_is_the_candidate_and_nothing_else():
    r, q = R.load(), C.poses()
    w = r['waypoints_deg']
    assert set(w) == set(R.WAY) and all(set(v) == set(P.JOINTS) for v in w.values())
    assert w['rest'] == P.pose('rest') and w['pregrasp'] == q['pregrasp'] and w['seat'] == q['seat']
    assert r['motor_approval'] is False and r['inherits_checked_moves'] is False and r['nominal_squeeze_mm'] == 1.5
    assert R.digest(w) == r['identity']['waypoints_sha256'] and R.digest(P.pose('pinch_little')) == r['identity']['production_pinch_little_sha256']
    assert not any(P.motion_warnings(v) or G.plate_warnings(v) for v in w.values())
    assert [w[g] for _, g, _, _ in R.STEPS][-1] == w['rest'] and r['limits']['force_N'] == 2.
    assert r['press_validated'] is False and r['order'] == [*R.APPROACH, 'loaded', 'open', *reversed(R.APPROACH[:-1])]
    assert r['order'] == [key for i, (_, key, _, _) in enumerate(R.STEPS) if not i or R.STEPS[i - 1][1] != key]
    assert r['identity']['schedule_sha256'] == R.digest(R.STEPS)
    assert r['identity']['candidate_file_sha256'] == hashlib.sha256((C.HERE / 'candidate.json').read_bytes()).hexdigest()
    assert r['identity']['candidate_sha256'] == R.digest(C.candidate())
    assert r['identity']['wire_stamp'] == C.candidate()['sources']['wire_stamp'] == '0ba8aacb2a20a409'
    assert r['identity']['skeleton_sha256'] == G.profile_sha()
    for name in R.APPROACH:
        assert w[name] == q[name]
    for hand in ('working', 'plate'):
        assert r['identity'][hand + '_manifest_sha256'] == C.candidate()['sources'][hand + '_manifest_sha256']


def test_path_uses_every_intermediate_in_both_directions(monkeypatch):
    from types import SimpleNamespace
    visited = []
    def capture(legs, **kw):
        visited.append((legs, kw))
        return SimpleNamespace(accepted=False, verdict='blocked', reasons=['test case'], scene_sha256='', legs=[])
    monkeypatch.setattr(C, 'hands', lambda *_: [('working', SimpleNamespace(check=capture))])
    q = C.poses()
    response = C.path(SimpleNamespace(working=None, plate=None))
    assert not response['working approach']['accepted']
    poses = [q[k] for k in R.APPROACH]
    assert visited == [(poses, {'goal_meets': 'little'}), (poses[::-1], {'start_meets': 'little'})]


def test_old_tap_is_refused_before_using_a_study(tmp_path):
    from types import SimpleNamespace
    tap = tmp_path / 'tap.json'
    tap.write_text('{"cases": {}}')
    with pytest.raises(R.Refused, match='tap or working hand'):
        C.pad(SimpleNamespace(tap=tap, working=tmp_path))


def test_a_changed_recipe_is_refused(tmp_path, monkeypatch):
    d = json.loads(R.FILE.read_text())
    d['limits']['force_N'] = 3.
    f = tmp_path / 'recipe.json'
    f.write_text(json.dumps(d))
    monkeypatch.setattr(R, 'FILE', f)
    with pytest.raises(R.Refused, match='not the recorded one'):
        R.load()


def test_other_hands_and_poses_are_refused(tmp_path, monkeypatch):
    r = R.load()
    for hand in ('working', 'plate'):
        (tmp_path / hand).mkdir()
        (tmp_path / hand / 'manifest.json').write_text('{"parts": []}')
    with pytest.raises(R.Refused, match='working_manifest_sha256.*plate_parts_sha256'):
        R.identify(r, tmp_path / 'working', tmp_path / 'plate')
    r['waypoints_deg']['seat']['little_mcp'] += .1
    with pytest.raises(R.Refused, match='waypoints_sha256.*waypoint seat'):
        R.identify(r, tmp_path / 'working', tmp_path / 'plate')
    assert R.main(['--working', str(tmp_path / 'none'), '--plate', str(tmp_path), '--out', str(tmp_path / 'o')]) == 2
    assert not (tmp_path / 'o').exists()


def test_three_millimetres_is_refused_even_when_the_solver_is_clean():
    L = R.load()['limits']
    assert R.judge(good(), L, 1.5) == []
    assert any('past the 2.2 mm limit' in x for x in R.judge(good(), L, 3.))


@pytest.mark.parametrize('change, word', [
    (lambda s: s['cycles'][1].update(peak_total_N=2.01), 'limit 2.0'), (lambda s: s['cycles'][1].update(peak_normal_N=np.nan), 'limit 2.0'),
    (lambda s: s['cycles'][0].update(peak_total_N=np.nan), 'limit 2.0'), (lambda s: s['other_contacts'].update({'a / b': 0.}), 'other contact'),
    (lambda s: s['cycles'][2].update(open_gap_mm=.1), 'after opening'), (lambda s: s['cycles'][2].update(stray_pad_touches=1), 'outside the press'),
    (lambda s: s['cycles'][0].update(little_mm=None, from_skirt_edge_mm=None), 'incomplete'), (lambda s: s['cycles'][0].update(least_hold_N=0.), 'stay pressed'),
    (lambda s: s['cycles'][0].update(from_skirt_edge_mm=5.9), 'pad edge'), (lambda s: s['cycles'].pop(), 'not every cycle'),
    (lambda s: s['cycles'][2].update(steady_N=1.3), 'not repeated'), (lambda s: s['cycles'][1].update(end_q=[1.] * 20), 'come back'),
    (lambda s: s.update(peak_torque_Nm=.21), 'torque'), (lambda s: s.pop('past_limit_deg'), 'incomplete')])
def test_each_fault_is_refused(change, word):
    s = good()
    change(s)
    assert any(word in x for x in R.judge(s, R.load()['limits'], 1.5))


def test_clearance_needs_both_hands_and_room_for_soft_pads():
    L, ran = R.load()['limits'], dict(wrong=[], frames=9, left_out=1)
    ok = dict(accepted=dict(approach=True, retreat=True), opening=ran, achieved=ran, clear_to_give_mm=.8)
    assert R.clear_reasons(dict(working=ok, plate=ok), L) == []
    assert R.clear_reasons(dict(working=ok), L) and R.clear_reasons({}, L)
    for bad in (dict(achieved=dict(ran, wrong=[1])), dict(opening=dict(ran, left_out=2)), dict(accepted={}), dict(clear_to_give_mm=.6),
                dict(clear_to_give_mm=None), dict(clear_to_give_mm=np.nan)):
        assert R.clear_reasons(dict(working=ok, plate=ok | bad), L)


def test_checked_legs_stay_near_every_step():
    t = np.linspace(0, 1, 400)
    q = np.zeros((400, 20))
    q[:, 0], q[:, 1] = 30 * t, 5 * np.sin(6 * t)
    k, off = R.line(dict(q=q, cycle=np.zeros(400, int)), .02)
    assert k[0] == 0 and k[-1] == 399 and len(k) < 100 and off <= .02
    near = np.interp(q[:, 0], q[k, 0], q[k, 1])
    assert abs(near - q[:, 1]).max() < .03
