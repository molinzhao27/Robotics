"""Guards for the integrated 22-piece passive dressing mockup (qualification/passive_dressing)."""
from __future__ import annotations

import hashlib
import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
HAND20 = HERE.parents[1]
if str(HAND20) not in sys.path:
    sys.path.insert(0, str(HAND20))

from qualification.passive_dressing import cuff as DC
from slim import profile as P

RESULTS = json.loads((HERE / 'data' / 'results.json').read_text())


def test_hashes_match_live_integrated_p58():
    profile_sha = hashlib.sha256((HAND20 / 'slim' / 'architecture' / 'profile.json').read_bytes()).hexdigest()
    skeleton_sha = hashlib.sha256(json.dumps(P.CONFIG, sort_keys=True).encode()).hexdigest()
    assert RESULTS['cuff_source_sha256'] == DC.source_hash()
    assert RESULTS['profile_sha256'] == profile_sha == '3fdec0ce035cdc95303b262168bad637825900c30dd35bb3f21c62804488e161'
    assert RESULTS['skeleton_sha256'] == skeleton_sha == '7961ee5f7b875663d47a39857923bca81b5372099cf9186e1db341f5da328f18'


def test_all_seven_gates_pass():
    assert all(RESULTS['summary'].values()), f"Failed gates: {RESULTS['summary']}"


def test_cuff_dryfit_and_zero_rework_screws():
    hw = RESULTS['hardware']
    assert hw['cuff_vs_wrist_mm3'] == 0.0
    assert hw['cuff_vs_palm_mm3'] == 0.0
    df = hw['cuff_tongue_dryfit']
    assert df['clash_vs_shoe_mm3'] == 0.0
    assert df['clash_vs_wrist_mm3'] == 0.0
    assert df['min_gap_mm'] > 0.0
    for mode, rows in hw['cuff_screws'].items():
        assert len(rows) == 4
        for r in rows:
            assert r['clash_mm3'] == 0.0
            assert r['thread_past_nut_mm'] >= 1.0
            assert r['bore_end_margin_mm'] >= 1.0
    for k, v in hw['wrist_key_passthrough_clash_mm3'].items():
        assert v == 0.0


def test_all_22_hand_screws_clear_with_swept_tips():
    hs = RESULTS['hardware']['hand_screws']
    assert len(hs) == 22
    for name, r in hs.items():
        assert not r['clashes'], f'{name} clashed: {r["clashes"]}'
        assert r['thread_past_nut_mm'] >= 0.0


def test_integrated_motion_neutral_hero_near_fist_clear():
    m = RESULTS['motion']
    assert set(m) == {'neutral', 'hero', 'near_fist_step1', 'near_fist_step2', 'near_fist_step3'}
    for name, r in m.items():
        assert not r['hits'], f'{name} hits: {r["hits"]}'
        assert r['min_cuff_to_moving_digits_mm'] > 20.0


def test_cuff_shoe_support_free_printability():
    pr = RESULTS['cuff_printability']
    assert not pr['islands']
    assert pr['longest_reach_mm'] <= 2.0
    assert pr['bed_area_mm2'] >= 1200.0
    assert pr['thin_layers'] == 0
