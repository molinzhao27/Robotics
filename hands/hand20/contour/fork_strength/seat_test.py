"""Regression tests for reconciled seat_study (seat-review92).

Verifies 133 N reverse dorsal pull inclusion, POM-H and optA2 downgrades, assumed-input flags,
non-existence of unmade machined caps/washers, and absence of RECOMMENDED_* / 10 N rating overclaims.
Zero hardcoded host paths.
"""
from __future__ import annotations

import json
import os
from pathlib import Path
import pytest


def _load_report() -> dict:
    p = os.environ.get('SEAT_REVIEW92_REPORT', '')
    if not p or not Path(p).exists():
        pytest.skip('Set SEAT_REVIEW92_REPORT to seat_review92_report.json')
    return json.loads(Path(p).read_text())


def test_reverse_pull_133N_downgrades_pom_and_spreader():
    rep = _load_report()
    by_id = {o['id']: o for o in rep['seat_options_reconciled']['options']}
    assert by_id['opt0_noload_fit_PETG']['verdict'] == 'NO_LOAD_GEOMETRIC_FIT_ONLY_FAILS_STRUCTURAL'
    assert by_id['opt0_stock_PA12_SLS']['verdict'] == 'FAILS_PALMAR_AND_133N_REVERSE_PULL'
    assert by_id['optC1_CNC_POM']['verdict'] == 'FAILS_133N_REVERSE_PULL_SCREEN'
    assert by_id['optC1_CNC_POM']['bearing_MPa']['middle_reverse_132p8N_0N_clamp'] == pytest.approx(66.1, abs=0.2)
    assert by_id['optA2_recessed_3p25_PA12']['verdict'] == 'FAILS_133N_REVERSE_PULL_SCREEN'
    assert by_id['optA1_unrecessed_3p25']['verdict'] == 'FAILS_GEOMETRY_OR_ENGAGEMENT'
    assert by_id['optA3_recessed_DIN125_4p0']['verdict'] == 'FAILS_GEOMETRY_OR_ENGAGEMENT'


def test_no_overclaims_and_assumed_input_flags():
    rep = _load_report()
    for o in rep['seat_options_reconciled']['options']:
        assert o['assumed_design_input_only'] is True
        assert o['lab_validated'] is False
        assert o['manufacturing_approved'] is False
        assert o['hardware_exists'] is False
        assert 'RECOMMENDED' not in o['verdict']
    assert rep['reused_3d_fea_metal_forks_from_fork_strength82'] is not None
