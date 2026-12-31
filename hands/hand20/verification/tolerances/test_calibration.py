"""Calibration, robust pose subset, and real BRep FK controls.

    HAND20=path/to/hand20 python -m pytest -q test_calibration.py
"""
import hashlib
import json
import os
from pathlib import Path

import pytest

import calibration as c
import tolerances as t

HAND = Path(os.environ.get('HAND20', t.HERE.parents[1]))
profile, overlay = c.load_profile(HAND)


def test_robust_candidates_have_no_warnings_and_preserve_reach():
    cands = c.robust_candidates(profile)
    for name, q in cands.items():
        assert profile.motion_warnings(q) == (), f'{name}: {profile.motion_warnings(q)}'
    # Default personal straight reach and thumb pose are preserved verbatim in personal_fanned.
    pers = profile.pose('personal')
    pf = cands['personal_fanned']
    for j in profile.JOINTS:
        if not j.endswith('_spread'):
            assert pf[j] == pytest.approx(pers[j]), j
    # Active pinching finger and thumb kinematics are preserved verbatim in pinch_*_parked.
    for finger in ('index', 'middle', 'ring', 'little'):
        pname = f'pinch_{finger}'
        if pname not in profile.CONFIG['poses']:
            continue
        base, parked = profile.pose(pname), cands[f'{pname}_parked']
        for j in profile.JOINTS:
            if j.startswith(f'{finger}_') or j.startswith('thumb_'):
                assert parked[j] == pytest.approx(base[j]), (pname, j)


def test_error_regimes_monotone_and_robust_candidates_hold():
    data = c.study(profile, HAND, overlay)
    for group in (data['nominal_poses'], data['robust_candidates']):
        for name, r in group.items():
            assert r['uncalibrated_held_min_mm'] < r['calibrated_static_min_mm'] < r['nominal_min_mm'], name
            rock = r['press_and_rock_min_mm']
            assert rock['0.15_deg'] < rock['0.10_deg'] < rock['0.05_deg'] < rock['0.00_deg'], name
    # Straight/rest fanned and middle/ring parked pinches hold even under correlated uncalibrated HELD.
    for name in ('personal_fanned', 'rest_fanned', 'pinch_middle_parked', 'pinch_ring_parked'):
        r = data['robust_candidates'][name]
        assert r['verdict']['uncalibrated_held'] == 'holds', name
        assert r['coupled_bounds']['max_rock_deg_before_contact'] >= 0.35, name
    # On poses62, pinch_index (+1.21) & pinch_little (-0.53) hit adjacent spread limits under uncal HELD,
    # but hold cleanly post-calibration with >= 0.20 deg rock margin (>= 4x default 0.04-0.05 deg).
    for name in ('pinch_index_parked', 'pinch_little_parked'):
        r = data['robust_candidates'][name]
        assert r['verdict']['calibrated_plus_010_rock'] == 'holds', name
        assert r['coupled_bounds']['max_rock_deg_before_contact'] >= 0.20, name
    # Curled fist_fanned and hero hold cleanly post-calibration with >= 0.30 deg rock margin.
    assert data['robust_candidates']['fist_fanned']['verdict']['calibrated_plus_010_rock'] == 'holds'
    assert data['robust_candidates']['fist_fanned']['coupled_bounds']['max_rock_deg_before_contact'] >= 0.30
    if 'hero' in data['nominal_poses']:
        assert data['nominal_poses']['hero']['verdict']['calibrated_plus_010_rock'] == 'holds'


def test_pinch_coupled_angle_bounds():
    data = c.study(profile, HAND, overlay)
    for name, r in data['pinch_coupled_bounds'].items():
        assert 7.0 <= r['combined_mm_per_deg'] <= 9.0, name
        # Keeping tip-to-tip landing inside one 2.0 mm soft tip requires ~0.23-0.28 deg/joint.
        assert 0.20 <= r['max_deg_per_joint_for_2mm_soft_tip'] <= 0.30, name


def test_calibration_json_hashes_and_brep_fk_controls():
    data = json.loads((c.HERE / 'calibration.json').read_text())
    changed = [s for s in t.SOURCES if hashlib.sha256((HAND / s).read_bytes()).hexdigest() != data['sha256'][s]]
    assert not changed, f'Rerun calibration.py --cad, changed: {changed}'
    brep = data['brep_fk']
    # Real 3D BRep solids always clear by at least the conservative 2D _outline() strip bound.
    for name in ('personal', 'rest', 'fist', 'pinch_index', 'pinch_middle', 'pinch_ring', 'pinch_little',
                 'personal_fanned', 'fist_fanned', 'pinch_index_parked', 'pinch_ring_parked', 'pinch_little_parked'):
        for pair, v in brep[name].items():
            assert v['brep_mm'] >= v['outline_mm'] + 1.5, (name, pair, v)
    # Negative control: uncalibrated 3.80 deg hole-float clocking crashes real 3D BRep solids to 0.000 mm.
    fault = brep['personal_inward_3.80deg_uncal_fault']
    assert fault['index-middle']['brep_mm'] == pytest.approx(0.0, abs=1e-3)
    assert fault['ring-little']['brep_mm'] == pytest.approx(0.0, abs=1e-3)
    # Robust personal_fanned stays well clear on both real BRep and _outline() even under 0.50 deg inward error.
    fanned_p = brep['personal_fanned_inward_0.50deg']
    assert min(v['brep_mm'] for v in fanned_p.values()) >= 4.4
    assert min(v['outline_mm'] for v in fanned_p.values()) >= 2.7
