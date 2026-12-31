"""Fault controls & regressions. HAND20=path/to/hand20 python -m pytest -q test_tolerances.py"""
import json
import os
from math import hypot
from pathlib import Path

import pytest

import tolerances as t

HAND = Path(os.environ.get('HAND20', t.HERE.parents[1]))
profile = t.use(HAND)
I = profile.CONFIG['interface']
D = t.read_cad_dims(HAND)


def pick(rows, start):
    return next(r for r in rows if r['stack'].startswith(start))


def test_zero_bands_give_nominal():
    b = t.Bands('held', zero=True)
    b['spread_zero_deg'] = b['bend_zero_deg'] = 0.
    rows = t.moving(I, b, 0.)
    assert pick(rows, 'root land')['worst'] == pytest.approx(.4085, abs=1e-3)
    for r in (*rows[1:5], *t.screws(I, b, D)):
        assert r['worst'] == pytest.approx(r['nominal'], abs=1e-3), r
    for g in t.neighbours(profile, 'personal', b)[0].values():
        assert g['worst'] == pytest.approx(g['nominal'], abs=1e-3)
    for g in t.curl(profile, b).values():
        assert g['worst'] == g['nominal']


def test_live_cad_dims_reconciled():
    assert D['cheek_tap'] == pytest.approx(3.20)
    assert D['finger_slide'] == pytest.approx(.20)
    assert D['thumb_slot_below'] == pytest.approx(.40)
    assert D['thumb_slot_side'] == pytest.approx(.20)
    assert D['thumb_blade_end'] == pytest.approx(19.6)
    assert D['thumb_slot_end'] == pytest.approx(20.0)
    assert D['tab_side'] == pytest.approx(.20)
    assert D['seat_hole'] == pytest.approx(2.40)
    assert D['cuff_side'] == pytest.approx(.35)


def test_old_land_is_recovered():
    rows = t.moving({**I, 'boss_diameter': 13.20}, t.Bands('held', zero=True), 0.)
    assert pick(rows, 'root land')['worst'] == pytest.approx(.3808, abs=5e-4)


def test_standard_long_ear_screw_alone_leaves_016():
    b = t.Bands('open', zero=True)
    b['ear_protrusion'], b.length = None, {'3': [3, 3], '4': [3.76, 4.24], '5': [5, 5]}
    r = pick(t.moving(I, b, 0.), 'inner step to ear screw')
    assert r['worst'] == pytest.approx(.16, abs=1e-3)


@pytest.mark.parametrize('length', [4.4, 5.])
def test_wrong_ear_screw_is_rejected(length):
    b = t.Bands('open', zero=True)
    b['ear_protrusion'], b.length = None, {'3': [3, 3], '4': [length] * 2, '5': [5, 5]}
    assert pick(t.moving(I, b, 0.), 'inner step to ear screw')['verdict'] == 'closes'


def test_ear_protrusion_cap_and_thread_bite():
    held = t.Bands('held')
    r = pick(t.moving(I, held, t.float_radius(I, held)), 'inner step to ear screw')
    assert r['tip_past_ear'] == pytest.approx(.05)
    assert r['thread_least'] >= 1.25
    assert r['worst'] == pytest.approx(.25, abs=1e-3)
    assert r['verdict'] == 'holds'


def test_four_mm_rotor_screw_is_rejected():
    b = t.Bands('held')
    b.length = {**b.length, '3': [4., 4.]}
    assert pick(t.screws(I, b, D), 'rotor')['verdict'] == 'closes'


def test_thumb_cbsst2_5_long_screw_rejected_and_soft_button_distinguished():
    held = t.Bands('held')
    rows = t.screws(I, held, D)
    hard = pick(rows, 'thumb tip screw to slot floor')
    soft = pick(rows, 'thumb tip screw to pad button')
    assert hard['nominal'] == pytest.approx(.40)
    assert hard['worst'] == pytest.approx(.10)
    assert hard['verdict'] == 'holds'
    assert hard['engaged_in_blade'][0] >= 2.80
    assert soft['contact_class'] == 'soft'
    assert soft['nominal'] == pytest.approx(.25)
    assert soft['worst'] == pytest.approx(-.05)
    # Unscreened ISO 4759-1 js15 max (5.24) closes the hard plastic slot floor at +-0.20 print.
    unscreened = t.Bands('held')
    unscreened.length = {**unscreened.length, '5': [4.76, 5.24]}
    assert pick(t.screws(I, unscreened, D), 'thumb tip screw to slot floor')['verdict'] == 'closes'


def test_loose_print_legacy_and_live_cad():
    held, coarse = t.Bands('held'), t.Bands('held', print=.5)
    # Negative control: pre-fix v1.0 dimensions fail under held +-0.20 printing.
    assert pick(t.fits(I, held, t.LEGACY_DIMS), 'palm slot')['verdict'] == 'closes'
    assert pick(t.fits(I, held, t.LEGACY_DIMS), 'seat M2 holes')['verdict'] == 'closes'
    assert pick(t.screws(I, held, t.LEGACY_DIMS), 'cheek screw')['verdict'] == 'thin'
    assert pick(t.screws(I, held, t.LEGACY_DIMS), 'thumb tip screw to slot floor')['verdict'] == 'closes'
    # Live v1.1/v1.2/v1.3 CAD holds all hard screw and fit stacks under held limits.
    hard_rows = [r for r in t.fits(I, held, D) + t.screws(I, held, D) if r.get('contact_class') != 'soft']
    assert all(r['verdict'] == 'holds' for r in hard_rows), [r for r in hard_rows if r['verdict'] != 'holds']
    # Coarse +-0.50 desktop printing still closes even the updated slots and cuff.
    assert pick(t.fits(I, coarse, D), 'palm slot')['verdict'] == 'closes'
    assert pick(t.fits(I, coarse, D), 'cuff tongue')['verdict'] == 'closes'
    assert pick(t.fits(I, coarse, D), 'thumb core slot on 3.2 blade')['verdict'] == 'closes'
    # Uncontrolled insert position (0.30) closes Ø2.40 seat holes and lifts guard countersink proud.
    loose_ins = t.Bands('held', insert_position=.30)
    assert pick(t.fits(I, loose_ins, D), 'seat M2 holes')['verdict'] == 'closes'
    assert pick(t.fits(I, loose_ins, D), 'guard M2 countersink')['verdict'] == 'closes'


def test_errors_only_ever_close_gaps():
    b = t.Bands('held')
    a = t.neighbours(profile, 'personal', b)[0]
    c = t.neighbours(profile, 'personal', b, tilt=.1)[0]
    for k in a:
        assert c[k]['worst'] < a[k]['worst'] < a[k]['nominal']


def test_zero_calibration_matters():
    assert t.curl(profile, t.Bands('open'))['little']['worst'] < 0 < t.curl(profile, t.Bands('held'))['little']['worst']


def test_pinch_play_and_personal_sensitivity():
    held, open_b = t.Bands('held'), t.Bands('open')
    p_held = t.pinch_play(profile, held)
    p_open = t.pinch_play(profile, open_b)
    assert set(p_held) == {'pinch_index', 'pinch_middle', 'pinch_ring', 'pinch_little'}
    for k in p_held:
        assert 0. < p_held[k]['combined_wander_mm'] < p_open[k]['combined_wander_mm']
        assert p_held[k]['combined_mm_per_deg'] > 5.0


def test_sources_and_solids_agree_with_the_stacks():
    data = json.loads((t.HERE / 'results.json').read_text())
    changed = [s for s, h in data['sha256'].items() if t.hashlib.sha256((HAND / s).read_bytes()).hexdigest() != h]
    assert not changed, f'Rerun tolerances.py --cad, changed: {changed}'
    assert len(data['cad']) == 20
    b = t.Bands('held')
    for name, r in data['cad'].items():
        assert r['bezel']['gap'] == pytest.approx(.4085, abs=2e-3), name
        assert r['bezel']['displaced'] == pytest.approx(hypot(.38 - t.float_radius(I, b), .11), abs=5e-3), name
        # Eight directions may miss the exact worst one. The bound must stay below the solids.
        assert -1e-3 <= r['barrel']['displaced'] - (.5 - t.float_radius(I, b)) < .01, name
        assert r['ears']['displaced'] >= .30 - 2e-3, name
        assert r['screw 4.00']['displaced'] >= .25 - 2e-3, name
        assert r['screw 4.24']['gap'] >= .16 - 2e-3, name
    assert sum(r['screw 4.24']['gap'] < .17 for r in data['cad'].values()) == 16
    tf = data['cad_features']['thumb_tip']
    assert tf['blade_to_slot_floor_mm'] == pytest.approx(.40, abs=2e-3)
    assert tf['blade_to_slot_end_mm'] == pytest.approx(.40, abs=2e-3)
    # Button counterbore opens directly under the screw tip, so real plastic clearance exceeds flat-floor 0.40/0.30.
    assert tf['screw_500_to_plastic_below_mm'] >= .40 - 2e-3
    assert tf['screw_510_to_plastic_below_mm'] >= .30 - 2e-3
    assert tf['screw_500_to_pad_button_mm'] == pytest.approx(.25, abs=2e-3)
    assert tf['screw_510_to_pad_button_mm'] == pytest.approx(.15, abs=2e-3)
    pf = data['cad_features']['palm']
    assert pf['frame_to_motors_mm'] >= 1.5
    assert pf['guard_to_motors_mm'] >= 5.0
