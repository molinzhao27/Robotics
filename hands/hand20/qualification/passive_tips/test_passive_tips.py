"""Five full-length Option C tips on the active R120 L8 fit hand."""
from __future__ import annotations

import hashlib
import importlib
import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
HAND20 = HERE.parents[1]
if str(HAND20) not in sys.path:
    sys.path.insert(0, str(HAND20))

from qualification.passive_tips import cad as PC
from slim import profile as P

RESULTS = json.loads((HERE / 'data' / 'results.json').read_text())


def test_no_circular_import_with_slim_mockup():
    """slim/mockup/cad.py imports _apply_tongue from qualification/passive_tips/cad.py without cycle."""
    mod_pt = importlib.import_module('qualification.passive_tips.cad')
    assert hasattr(mod_pt, '_apply_tongue')
    # Ensure qualification.passive_tips.cad does not eagerly import slim.mockup
    src = (HERE / 'cad.py').read_text(encoding='utf-8')
    assert 'import slim.mockup' not in src and 'from slim.mockup' not in src


def test_hashes_match_live_option_c_profile():
    profile_sha = hashlib.sha256((HAND20 / 'slim' / 'architecture' / 'profile.json').read_bytes()).hexdigest()
    skeleton_sha = hashlib.sha256(json.dumps(P.CONFIG, sort_keys=True).encode()).hexdigest()
    opt_c_sha = hashlib.sha256((HAND20 / 'verification' / 'fingertips' / 'data' / 'option_c_reference.json').read_bytes()).hexdigest()
    from tools.passive_kit import build, target
    assert RESULTS['schema'] == 'hand20.passive_tips.verify.v2'
    assert RESULTS['profile_mode'] == 'option_c'
    assert RESULTS['target']['geometry_sha256'] == target.GEOMETRY_SHA256
    assert set(RESULTS['assembled']) == {*build.MOCKUP_BODY_PARTS, *build.TRUE_CUFF_WRIST_PARTS, *PC.PART_NAMES.values()}
    assert len(RESULTS['assembled']) == 23
    assert RESULTS['print_layers_mm'] == {'first': .20, 'body': .16}
    assert RESULTS['source_sha256'] == PC.source_hash()
    assert RESULTS['profile_sha256'] == profile_sha
    assert RESULTS['skeleton_sha256'] == skeleton_sha
    assert RESULTS['option_c_reference_sha256'] == opt_c_sha


def test_all_primary_verification_gates_pass():
    s = RESULTS['summary']
    assert s['black_curve_ok']
    assert s['mockup_parity_ok']
    assert s['reach_ok']
    assert s['hinges_ok']
    assert s['screws_ok']
    assert s['near_fist_nominal_ok']
    route = RESULTS['near_fist']
    assert route['endpoint'] == 'fist' and route['order'] == 'thumb first'
    assert route['thumb'][0]['least_gap_mm'] > 0
    assert route['curl'] == {'together': 'clear', 'samples': 101}
    assert route['sloppy']['trials'] == 100
    assert 'index_2_proximal x passive_thumb_tip' in route['archive_near_fist_contact_mm3']
    assert RESULTS['poses']['fist']['routes']['thumb first'] == 'clear'
    assert RESULTS['poses']['fist']['routes']['fingers first'] != 'clear'
    assert s['print_ok']


def test_option_c_silhouette_and_mockup_parity_full_and_short():
    bc = RESULTS['black_curve']
    assert bc['mode'] == 'option_c'
    c = bc['swept_tip']
    assert c['palmar_rms_mm'] < 0.10
    assert c['palmar_max_abs_mm'] < 0.20
    assert c['dorsal_max_abs_mm'] < 0.25

    adp = bc['all_digits_parity']
    for d in ('index', 'middle', 'ring', 'little'):
        assert adp[d]['exact_mockup_parity'] is True
        assert abs(adp[d]['mockup_full_end_y_diff_mm']) < 0.02
        assert abs(adp[d]['short_delta_mm']) < 0.02
    assert abs(adp['thumb']['short_delta_mm']) < 0.02


def test_reach_matches_slim_L3_without_sacrifice():
    for d in PC.DIGITS:
        r = RESULTS['reach'][d]
        assert abs(r['delta_mm']) < 1e-3
        assert r['local_end_y_mm'] == P.lengths(d)[2]


def test_hinges_stops_and_m3_screws():
    for j, h in RESULTS['hinges'].items():
        assert not h['hits']
        assert h['stop_overlap_3deg_past_mm3']['low'] >= 0.5
        assert h['stop_overlap_3deg_past_mm3']['high'] >= 0.5
    for j, s in RESULTS['screws'].items():
        assert s['length_mm'] == 18.0 and s['head_washer_mm'] == .50
        assert s['clash_mm3'] <= 1e-3


def test_poses_distinguish_first_contact_from_rigid_collisions():
    s = RESULTS['summary']
    assert set(s['poses_clear']) == set(P.POSES) and len(P.POSES) == 12
    assert not s['poses_with_hits']
    for name in ('pinch_index', 'pinch_middle', 'pinch_ring', 'pinch_little', 'pinch'):
        assert not s['non_tip_pinch_hits'][name]
        assert 0 < RESULTS['poses'][name]['pinch_tip_gap_mm'] < 1.
    assert RESULTS['poses']['pinch_index'] == RESULTS['poses']['pinch']


def test_support_free_upright_printability():
    for name, pr in RESULTS['printability'].items():
        assert not pr['islands'], f'{name} has air-start islands {pr["islands"]}'
        assert pr['longest_reach_mm'] <= 1.2
        assert pr['bed_area_mm2'] >= 45.0
