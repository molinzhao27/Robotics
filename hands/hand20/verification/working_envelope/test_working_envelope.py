"""Controls for the working envelope check: each measure must fail when the geometry is made wrong.

The scene tests need the two frozen exports: HAND20_CORE_EXPORT and HAND20_PLATE_EXPORT.
"""
import json
import os
from pathlib import Path

import fcl
import numpy as np
import pytest

from slim import profile as P
from slim.wiring import routes, shapes, simulate  # shapes first: simulate imports it back
from tools.working_protection import cmc_guard, strength

from . import check as C
from . import measure as M
from . import tolerance as T
from .scene import R, SIX, Hand, StaleInput, allowed, angles, behind, gap, local

RESULTS = Path(__file__).parent / 'results.json'
# G1 CAD centreline plus the 0.315 mm jacket radius. Negative is inside.
WORST = {'index_spread': .33379, 'middle_spread': .05931, 'ring_spread': .09366, 'little_spread': .30097,
         'thumb_opposition': .46408, 'thumb_cmc': -.17000}


@pytest.fixture(scope='module')
def results():
    return json.loads(RESULTS.read_text())


@pytest.fixture(scope='module')
def hand():
    roots = [os.environ.get(k) for k in ('HAND20_CORE_EXPORT', 'HAND20_PLATE_EXPORT')]
    if not all(roots):
        pytest.skip('set HAND20_CORE_EXPORT and HAND20_PLATE_EXPORT')
    return Hand(*roots)


def test_results_belong_to_these_wires_and_this_method(results):
    assert results['inputs']['wire_stamp'] == simulate.stamp()
    assert results['inputs']['profile_sha256'] == C.G.profile_sha()
    assert results['inputs']['method_sha256'] == C.code()
    for name in SIX:
        assert results['strict_10_85'][name]['passed'] is (name == 'thumb_cmc')
        assert results['strict_10_85'][name]['over'] == pytest.approx(WORST[name], abs=.004)
    assert results['strict_10_85_passed'] is False


@pytest.mark.parametrize('name', SIX)
def test_the_strict_overrun_stays_visible(name):
    over, _ = C.overrun(name)
    assert over == pytest.approx(WORST[name], abs=.004)
    assert (over <= 0.) is (name == 'thumb_cmc')


@pytest.mark.parametrize('name', SIX)
def test_pocket_holds_the_wire_and_notices_one_pushed_out(name):
    q, x = (np.asarray(C.M.shapes._data()[f'{name}.{k}'], float) for k in ('angles', 'nodes'))
    assert C.pocket_holds(name, C.swept(name, [])) >= 0
    past = C.POCKETS[name][0] - C.swept(name, [])[0] + .1
    pushed = C.swept(name, [(q, x - [past, 0, 0])])
    # The floor is missed by exactly the push. A wider part of the bow is then past 10.85, so a side may miss by more.
    assert C.POCKETS[name][0] - pushed[0] == pytest.approx(-.1, abs=.005)
    assert C.pocket_holds(name, pushed) <= -.095


def test_pocket_rule_notices_a_part_or_a_wire_too_close():
    good = dict(smallest_wall=.05, nearest_part=dict(gap=.45), nearest_wires=dict(gap=.15))
    assert C.pocket_ok(good)
    assert not C.pocket_ok(good | dict(nearest_part=dict(gap=.43)))
    assert not C.pocket_ok(good | dict(nearest_wires=dict(gap=.13)))
    assert not C.pocket_ok(good | dict(smallest_wall=-.01))


def test_guard_stands_clear_of_the_pocket_and_the_wires():
    s = cmc_guard.build()
    assert s.isValid() and len(s.Solids()) == 1
    roof = -cmc_guard.UNDER + routes.OUTER_X
    assert roof - C.POCKETS['thumb_cmc'][0] - C.MESH >= C.RIGID_REAR
    least = lambda g: min(gap(C.placed(g['model'], np.eye(4)),
                              fcl.CollisionObject(M.thread(local('thumb_cmc', float(a), True)), fcl.Transform()))
                          for a in angles('thumb_cmc', 5.)) - R
    assert least(C.guard_model()) == pytest.approx(1.0, abs=.03)
    assert least(C.guard_model(shift=1.1)) < 0       # lowered onto the wires


def test_guard_sits_on_the_yoke_without_cutting_into_it(monkeypatch):
    r = C.seating()
    assert r['overlap_with_yoke_mm3'] == 0 and r['gap_to_yoke_sides_at_least'] > cmc_guard.FIT
    assert all(f['on_rim_mm2'] > 10 for f in r['feet'].values())
    monkeypatch.setattr(cmc_guard, 'NOTCH_Y', -20.)                  # the corner left on, as it first was
    assert C.seating()['overlap_with_yoke_mm3'] > .01


def test_guard_stack_keeps_the_thread_and_has_no_plastic_in_it():
    r = C.seating()
    s = r['stack_mm']
    assert s['foot'] + s['yoke'] + s['ear'] == pytest.approx(s['screw'])
    assert r['plastic_in_the_clamp'] is False and 'aluminium' in cmc_guard.MATERIAL
    assert cmc_guard.HEAD_D > cmc_guard.BORE and cmc_guard.DRIVER_D > cmc_guard.HEAD_D


def test_strength_uses_the_same_shape():
    g, volume = .2, 0
    x, y, z = (np.arange(a, b, g) + g / 2 for a, b in ((cmc_guard.UNDER - cmc_guard.THICK, cmc_guard.SEAT_X), (-14, 14), (-14, 14)))
    p = np.stack(np.meshgrid(x, y, z, indexing='ij'), -1).reshape(-1, 3)
    volume = strength.inside(p).sum() * g ** 3
    assert volume == pytest.approx(cmc_guard.build().Volume(), rel=.02)


def test_guard_is_excluded_from_416_and_strength_scales(results):
    # Pressing the optional part is a separate calculation. No measured guard gap
    # is available on the working assembly, which does not contain this part.
    assert 'guard' not in results and results['physical_release'] is False
    r = strength.press(-50., 11.)
    assert strength.press(-50., 11., newtons=20.)['sinks_mm'] == pytest.approx(2 * r['sinks_mm'], rel=.05)


def test_optional_guard_deflection_against_separate_study():
    path = os.environ.get('HAND20_GUARD_STUDY')
    if not path:
        pytest.skip('optional guard study is separate from the 416-part hand')
    study = json.loads(Path(path).read_text())
    assert study['inputs']['method_sha256'] == C.code()
    assert study['inputs']['wire_stamp'] == simulate.stamp()
    assert study['inputs']['profile_sha256'] == C.G.profile_sha()
    assert study['inputs']['working_manifest_sha256'] == json.loads(RESULTS.read_text())['inputs']['working_manifest_sha256']
    assert strength.press(-50., 11.)['sinks_mm'] < study['guard']['own_wires_kept']


def test_the_whole_opposition_travel_is_used():
    q = dict(P.POSES['neutral'])
    assert P._BY_NAME['thumb_opposition'].limits[1] == 85.
    assert allowed(q | {'thumb_opposition': 85., 'thumb_cmc': 20.})
    assert max(p['thumb_opposition'] for p in M.poses('thumb_opposition', 0)) == 85.
    assert max(p['thumb_opposition'] for p in M.poses('thumb_cmc', 0)) == 85.
    assert all(allowed(p) for p in P.POSES.values())


def test_cut_window_reports_a_case_that_breaks_a_rule():
    good = {'all long': dict(over=1.2, radius=5.75), 'plus end': dict(over=1.1, radius=6.),
            'exit -': dict(over=1.2, radius=4.46), 'all short': dict(over=1., radius=3.9)}
    r = C.bench_rule(good)
    assert r['reach_ok'] and r['under_bend_floor'] == []        # drawn length and short cuts are outside the window
    assert r['outside_the_window'] == {'exit -': 4.46, 'all short': 3.9}
    r = C.bench_rule(good | {'plus end': dict(over=1.46, radius=5.1)})
    assert not r['reach_ok'] and r['under_bend_floor'] == ['plus end']


def test_window_covers_its_edges_and_the_middle_with_errors_together(results):
    trims = {round(float(np.min(c.get('trim', 0.))), 3) for n, c in T.CASES.items() if n.startswith('window')}
    assert trims == {.05, .125, .2}
    assert not T.in_window('nominal') and not T.in_window('exit -') and T.in_window('plus half exit -')
    r = results['cmc_cut_window_study']
    assert r['window_mm'] == [.05, .20]
    assert r['bend_pass'] == r['within_12_30'] == r['converged'] == r['cases'] == 34
    assert (r['fixed_cap_fits'], r['jacket_separated'], r['pocket_failures']) == (4, 30, 9)
    assert r['cut_authorized'] is False


def test_scene_refuses_mixed_exports(hand):
    core, plate = (Path(os.environ[k]) for k in ('HAND20_CORE_EXPORT', 'HAND20_PLATE_EXPORT'))
    assert hand.count == 416
    with pytest.raises((StaleInput, KeyError)):
        Hand(plate, core)


def test_palm_contact_is_reported_as_it_is(hand, results):
    r = C.palm_contact(hand, step=1.)
    witness = results['palm_at_85_deg']
    assert r['clear_over_full_travel'] and r['at_deg'] == 85.
    assert r['smallest'] == pytest.approx(witness['production_mm'], abs=.002)
    assert witness['rejected_guide_mm'] < 0.


@pytest.mark.parametrize('which', ['whole', 'out'])
def test_a_neighbour_pushed_into_the_wires_is_seen(hand, which):
    name, q = 'thumb_cmc', M.full({'thumb_cmc': 65.})
    key = next(k for k, b in hand.bodies.items() if 'thumb_cmc_yoke' in b['names'])
    # The new nominal CMC has no exposed section. Exercise both the actual
    # free span and a deliberately displaced specimen outside the rear plane.
    table = None
    if which == 'out':
        table = (shapes._data()[name+'.angles'], shapes._data()[name+'.nodes'] - [.20, 0., 0.])
    w, out = M.lines_at(name, q, table)
    assert bool(out.any()) is (which == 'out')
    D = P.delta(q)
    target = w[out][0] if which == 'out' else w[0, w.shape[1]//2]
    before = M.margins(hand, name, [q], table)[which]['rigid part']['gap']
    b = hand.bodies[key]
    near = b['points'] @ D[key[0]][:3, :3].T + D[key[0]][:3, 3]
    move = target - near[np.linalg.norm(near - target, axis=1).argmin()]
    saved = b['model']
    pts = b['points'] + D[key[0]][:3, :3].T @ move
    b['model'] = C.bvh(pts, np.arange(len(pts)).reshape(-1, 3))
    try:
        after = M.margins(hand, name, [q], table)[which]['rigid part']
    finally:
        b['model'] = saved
    assert before > .4 and after['gap'] < 0


def test_empty_grown_envelope_preserves_both_controls():
    name = 'thumb_cmc'
    q, x = (shapes._data()[name+'.'+k] for k in ('angles', 'nodes'))
    bounds = C.swept(name, [])
    assert len(bounds) == 1 and bounds[0] == pytest.approx(0., abs=1.e-12)
    assert C.pocket_holds(name, bounds) >= 0.
    with pytest.raises(ValueError, match='missing'):
        C.pocket_holds(name, (.1,))
    # A real lift crosses the doubled-growth plane even while the 0.63 jacket
    # still clears 10.85. The existing positive-Z wall must reject that case.
    shift = (q, x - [.10, 0., 0.])
    assert C.overrun(name, shift)[0] < 0.
    assert C.pocket_holds(name, C.swept(name, [shift])) < 0.


@pytest.mark.parametrize('tails', [False, True])
def test_local_preserves_every_g1_chord(tails):
    for name in SIX:
        angle = 0.
        source = shapes._tails(shapes.crossing(name, angle))
        actual = local(name, angle, tails)
        for line, path in zip(source, actual):
            expected = C.G._moving_curve(line, tails=tails, sag=.0005)
            np.testing.assert_array_equal(path[[0, -1]], expected[[0, -1]])
            assert np.max(np.linalg.norm(np.diff(path, axis=0), axis=1)) <= .4 + 1.e-12
            assert np.max(np.linalg.norm(expected[:, None] - path, axis=2).min(1)) < 1.e-12
