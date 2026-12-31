"""Tests & negative controls for the single-finger spread-zero setup fixture.

    HAND20=path/to/hand20 python -m pytest -q test_setup.py
"""
import hashlib
import json
import os
from pathlib import Path

import pytest

import fixture as fx

HAND = Path(os.environ.get('HAND20', fx.DEFAULT_HAND))
profile = fx.use_hand(HAND)


def test_metrology_budget_meets_010_deg_on_all_four_fingers():
    m = fx.metrology_budget(profile)
    assert m['datum_registration']['seat_overhang_past_carrier_mm'] == pytest.approx(0.60)
    assert m['datum_registration']['nominal_step_seat_to_links_mm'] == pytest.approx(2.30)
    assert m['datum_registration']['machined_step_seat_to_tab_mm'] == pytest.approx(1.65)
    for f in profile.FINGERS:
        r = m['fingers'][f]
        assert r['meets_010_deg_budget'] is True, f
        assert r['dti_total_worst_deg'] <= 0.08, f
        # 0.10 deg target produces >= 0.13 mm dial signal (>= 13 divisions on a 0.01 mm DTI).
        assert r['dip_signal_at_010_deg_mm'] >= 0.13, f
        # 3.80 deg uncalibrated clocking fault produces > 5.0 mm signal.
        assert r['dip_signal_at_380_deg_fault_mm'] >= 5.0, f


def test_negative_controls_print_not_datum():
    m = fx.metrology_budget(profile)
    nc = m['not_achievable_controls']
    # Printed PETG gauge (+-0.20 mm) fails the 0.10 deg budget over both 24 mm yoke and 77 mm chord.
    assert nc['printed_gauge_over_24mm_yoke_deg'] > 0.45
    assert nc['printed_gauge_over_77mm_chord_deg'] > 0.14


def test_setup_results_hashes_cad_clearances_and_fault_control():
    data = json.loads((fx.HERE / 'setup_results.json').read_text())
    changed = [s for s, h in data['sha256'].items()
               if hashlib.sha256((HAND / s).read_bytes()).hexdigest() != h]
    assert not changed, f'Rerun fixture.py --cad, changed: {changed}'

    cad = data['cad']
    assert cad['printability']['support_required'] is False
    assert cad['printability']['min_insert_wall_mm'] >= 1.30
    assert cad['printability']['beads_at_042mm'] >= 3.0

    # Tool & metrology access clearances.
    ta = cad['tool_access_mm']
    assert ta['t4_5x_rotor_screws_to_carrier'] >= 10.0
    assert ta['wera_2x_seat_screws_to_carrier'] >= 2.0
    assert ta['dti_corridor_to_carrier'] >= 0.50
    assert ta['external_parallel_to_carrier'] == pytest.approx(0.60, abs=1e-2)

    # All 4 real finger modules: flush seat, zero penetration, generous clearances to metal/print/motor/ears.
    for f in profile.FINGERS:
        v = cad['per_finger_cad'][f]
        assert v['seat_contact_mm'] == pytest.approx(0.0, abs=1e-3), f
        assert v['seat_overlap_mm3'] == pytest.approx(0.0, abs=1e-5), f
        assert v['ear_screws_clearance_mm'] >= 2.0, f
        assert v['spread_stator_clearance_mm'] >= 2.0, f
        assert v['tail_keepout_clearance_mm'] >= 1.2, f
        assert v['moving_metal_clearance_mm'] >= 3.0, f
        assert v['moving_print_clearance_mm'] >= 10.0, f
        assert v['parallel_to_seat_contact_mm'] == pytest.approx(0.0, abs=1e-3), f
        assert v['parallel_to_carrier_gap_mm'] == pytest.approx(0.60, abs=1e-2), f

    # Negative fault control: omitting ear-screw clearance causes hard collision (> 5 mm^3).
    assert cad['negative_controls']['fault_detected'] is True
    assert cad['negative_controls']['omit_ear_clearance_overlap_mm3'] > 5.0
