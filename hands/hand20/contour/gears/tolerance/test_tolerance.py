"""Pytest-clean & standalone CLI regression tests for hands/hand20/contour/gears/tolerance/.

Includes live 3D onset verification on nominal geometry, evidence integrity checks,
privacy hygiene, and negative controls proving past-onset errors are caught.
"""
from __future__ import annotations
import json
from pathlib import Path

TOL_DIR = Path(__file__).resolve().parent
EVIDENCE = TOL_DIR / 'tolerance_evidence.json'


def test_clean_source():
    for needle in ('/' + 'home' + '/', '/' + 'Users' + '/', '/' + 'mnt' + '/rw/'):
        bad = [p.name for p in TOL_DIR.glob('*') if p.is_file() and needle in p.read_text(errors='ignore')]
        assert not bad, f'Private path ({needle}) found in tolerance/: {bad}'


def test_recorded_evidence_integrity():
    assert EVIDENCE.is_file(), f'Missing {EVIDENCE}; run analyze.py first'
    d = json.loads(EVIDENCE.read_text())
    assert d['schema'] == 'contour.gears.tolerance.v1'

    # Toe/heel taper geometry explains ~0.010 mm B-rep gap
    th = d['toe_heel_gap_geometry']
    assert abs(th['normal_backlash_heel_mm'] - 0.030) < 1e-4
    assert 0.0095 <= th['centred_flank_gap_toe_mm'] <= 0.0102

    # All 8 joints clear across active flexion limits
    sw = d['eight_joint_active_limit_sweep']
    assert len(sw) == 8
    for jid, r in sw.items():
        assert r['clear_all_limits'] is True and r['max_overlap_mm3'] == 0.0, f'{jid} failed: {r}'

    # Representative mirrored (index_mcp) and native (little_mcp, little_pip) onset & B-rep checks
    on = d['representative_jam_onset_and_brep']
    assert set(on.keys()) == {'index_mcp', 'little_mcp', 'little_pip'}
    for jid, r in on.items():
        j = r['jam_onset_mm_or_deg']
        assert 0.018 <= j['both_toward_apex_each_mm'] <= 0.026
        assert 0.008 <= j['axis_offset_dz_mm'] <= 0.015
        bs = r['brep_spot_checks']
        assert abs(bs['nominal']['brep_min_dist_mm'] - 0.01003) < 5e-4
        near_key = [k for k in bs if 'near_onset' in k][0]
        jam_key = [k for k in bs if 'neg_ctrl' in k][0]
        assert 0.0005 < bs[near_key]['brep_min_dist_mm'] < 0.005
        assert bs[jam_key]['brep_min_dist_mm'] == 0.0 and bs[jam_key]['brep_overlap_mm3'] > 0.0002

    # Deterministic budget & FEA directional ambiguity check (bounded: lower MC3 bound < 0.030, upper > 0.030)
    bud = d['deterministic_budget_and_metrology']
    mc3 = bud['contributors']['mr106_mc3_unpreloaded_axial_endplay']
    assert mc3['exceeds_0p030_heel_at_lower_bound_0p05mm'] is False
    assert mc3['exceeds_0p030_heel_at_upper_bound_0p10mm'] is True
    assert bud['summary_deterministic_no_rss']['remaining_margin_vs_0p030_heel_mm'] > 0.005
    assert 'dimensional_definitions' in bud
    fea = d['fea_mcp_cap_deflection_assessment']
    assert 'UNMEASURED' in fea['record_limitation_explicit_ambiguity']


def test_live_brep_negative_control():
    """Live OCCT B-Rep check on mirrored index_mcp: nominal is ~0.010 mm clear, +0.030 mm each MUST clash."""
    import sys
    if str(TOL_DIR) not in sys.path:
        sys.path.insert(0, str(TOL_DIR))
    import analyze as A
    _, _, mirror, p_sh, g_sh = A.trimmed_pair_mf('index_mcp')
    nom = A.brep_spot_check(p_sh, g_sh, 'index_mcp', 45.0, mirror)
    jam = A.brep_spot_check(p_sh, g_sh, 'index_mcp', 45.0, mirror, ds_p=0.030, ds_g=0.030)
    assert abs(nom['brep_min_dist_mm'] - 0.01003) < 5e-4 and nom['brep_overlap_mm3'] == 0.0
    assert jam['brep_min_dist_mm'] == 0.0 and jam['brep_overlap_mm3'] > 0.0002


if __name__ == '__main__':
    test_clean_source()
    test_recorded_evidence_integrity()
    test_live_brep_negative_control()
    print('ALL contour/gears/tolerance TESTS PASSED')
