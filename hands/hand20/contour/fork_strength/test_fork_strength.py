"""Unit & reconciliation regression tests for contour.fork_strength.brackets (seat-review92).

Zero hardcoded host paths.
"""
from __future__ import annotations

import pytest
from contour.fork_strength.brackets import (
    DIGITS,
    compute_all_brackets,
    screw_reaction_dorsal_pull,
    screw_reaction_palmar_press,
)


def test_middle_pad_is_39p4_not_41p5():
    r = screw_reaction_palmar_press(10.0, 22.50)
    assert r['F_screw_N'] == pytest.approx(39.36, abs=0.01)
    assert r['F_screw_N'] != pytest.approx(41.5, abs=0.5)
    assert r['eq_M_err_Nmm'] < 1e-10


def test_middle_reverse_dorsal_pull_133N_included():
    r = screw_reaction_dorsal_pull(10.0, 24.170)
    pre = r['split_face_16p20_pre_contact']
    assert pre['F_screw_N'] == pytest.approx(132.83, abs=0.02)
    assert pre['eq_M_err_Nmm'] < 1e-10


def test_all_4_digits_equilibrium_and_no_10N_rating():
    b = compute_all_brackets(10.0)
    assert set(b['digits'].keys()) == set(DIGITS)
    assert '41.5' in b['reconciled_lever_summary']['corrected_finding']  # explicitly called out as NOT 41.5
    assert 'NOT 41.5' in b['reconciled_lever_summary']['corrected_finding']
    assert 'NO 10 N RATING' in b['rating_disclaimer']
    for d in DIGITS:
        dig = b['digits'][d]
        assert dig['palmar_press_sensitivity_end']['eq_M_err_Nmm'] < 1e-10
        assert 'seat_and_thread_reverse_dorsal_pull_end_pre_contact' in dig
    for mat, info in b['materials_assumed_inputs_only'].items():
        assert info['assumed_design_input_only'] is True, mat
        assert info['lab_validated'] is False, mat
        assert info['manufacturing_approved'] is False, mat
