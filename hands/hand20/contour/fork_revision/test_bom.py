"""Parts-list and load-screen checks. No export needed. Run from hand20: python -m pytest contour/fork_revision/test_bom.py

Set FORK_GEOMETRY and FORK_LIST to an export and its list to check the real files as well.
"""
import copy, os
from pathlib import Path
import pytest
from . import bom as B, walls

OLD_TIP = dict(revision='tip70_true3d_brep_verified', conical_seat_land_depth_mm=.75, body_behind_csk_mm=1.1, true_3d_socket_wall_mm=1., modeled_screw_head_proud_vs_tip_mm=0., mass_7075_g=1.)


def solid(i): return dict(volume_mm3=400. + i, surface_area_mm2=500. + i, bbox_dip_mm=[-7., 7., 12.85, 20. + i, -6., 6.], centre_of_volume_dip_mm=[0., 17., 0.])


@pytest.fixture
def made():
    """A made-up 399-part base whose 12 old records carry fields and volumes of the previous tip."""
    names = [*B.SWAP, *B.ENVELOPES]; names += [f'part_{i}' for i in range(399 - len(names))]
    rows = [dict(name=n, subsystem='s', family=n, bucket='a', material_hint='m', volume_mm3=1., **(OLD_TIP if n in B.SWAP else {})) for n in names]
    groups = [dict(subsystem='s', bucket='a', family=n, qty=1, material='m', process='p', qualification_hurdle='q', sample_part_names=[n]) for n in names]
    base = dict(all_399_parts=rows, grouped_bom=groups, bucket_totals_399=dict(a=dict(part_instances=399, unique_groups=399)))
    solids = {n: solid(i) for i, n in enumerate(B.SWAP)}
    return base, solids, B.revise(base, solids, source_sha256='0' * 64)


def tip(b): return next(r for r in b['all_399_parts'] if r['name'] == 'metal_index_distal_tip')


def test_nothing_measured_is_carried_over(made):
    base, solids, b = made
    assert B.check_list(b, solids) == [] and tip(base)['revision'] == OLD_TIP['revision']       # the base is not edited
    for r in b['all_399_parts']:
        if r['name'] not in B.SWAP: assert r in base['all_399_parts']; continue
        assert r['revision'] == B.REVISION and r['volume_mm3'] == solids[r['name']]['volume_mm3'] and r['status'].startswith('HOLD')
        assert not (set(OLD_TIP) - {'revision', 'mass_7075_g'}) & set(r)
    assert 'mass_7075_g' not in tip(b)                                                        # a printed cap has no aluminum mass
    assert b['revised_parts_totals']['all']['volume_mm3'] == pytest.approx(sum(s['volume_mm3'] for s in solids.values()))


@pytest.mark.parametrize('k', [k for k in OLD_TIP if k != 'revision'])
def test_old_field_is_caught(made, k):
    _, solids, b = made; tip(b)[k] = OLD_TIP[k]
    assert any('do not belong' in x for x in B.check_list(b, solids))


def change(k, v): return lambda b: tip(b).__setitem__(k, v)


@pytest.mark.parametrize('spoil, says', [
    (change('revision', OLD_TIP['revision']), 'revision'), (change('volume_mm3', 365.74), 'measurements'), (change('bbox_dip_mm', [0] * 6), 'measurements'),
    (change('mass_pa12_g', .1), 'mass'), (change('status', 'ready'), 'no hold'), (lambda b: b['all_399_parts'].pop(), '398 parts'),
    (lambda b: b['all_399_parts'].remove(tip(b)), 'not all 12'), (lambda b: b['grouped_bom'].pop(), 'grouped'),
    (lambda b: b['revised_parts_totals']['all'].__setitem__('volume_mm3', 0), 'totals'),
    (lambda b: b['step_names_that_differ'].pop('pcb'), 'name map'), (lambda b: b['step_names_that_differ'].__setitem__('loom_0', 'loom_0'), 'name map')])
def test_wrong_list_is_caught(made, spoil, says):
    _, solids, b = made; b = copy.deepcopy(b); spoil(b)
    assert any(says in x for x in B.check_list(b, solids))


def test_step_names_match_the_envelope_source():
    from contour.layout.step_envelopes.envelopes import build_envelopes
    assert {e.glb_name: e.step_name for e in build_envelopes()} == {n: B.step_name(n) for n in B.ENVELOPES} and len(B.ENVELOPES) == 16
    assert B.step_name('metal_index_distal_tip') == 'metal_index_distal_tip'


@pytest.mark.parametrize('y, press, free, nose', [(19.3, 25.7, 51.7, 11.8), (20.29, 30.0, 68.2, 17.6), (22.5, 39.4, 105.0, 30.6), (24.17, 46.5, 132.8, 40.4)])
def test_load_screen_follows_the_reach(y, press, free, nose):
    k = walls.screen(y)
    assert (k['screw_tension_press_N'], k['screw_tension_pull_before_nose_touches_N'], k['screw_tension_pull_on_nose_N']) == (press, free, nose)


def test_load_screen_is_per_finger_and_not_a_rating():
    a, b = walls.screen_finger('middle', 24.17), walls.screen_finger('index', 22.75)
    assert a['at_pad_centre']['load_y_mm'] == 22.5 and 'at_pad_centre' not in b and 'not a rating' in b['note']
    assert a['at_hard_end']['bearing_MPa_press_plus_clamp'] == {'0N': 23.1, '40N': 43.0, '80N': 62.9}


@pytest.mark.skipif(not {'FORK_GEOMETRY', 'FORK_LIST'} <= set(os.environ), reason='no export given')
def test_real_files(): assert B.check(Path(os.environ['FORK_GEOMETRY']), Path(os.environ['FORK_LIST'])) == []
