"""Independent tests & negative controls for `donning180` (v3 separated hem/above-cut + wire digests)."""
from __future__ import annotations

import json
import os
from pathlib import Path

import pytest

from bare_donning import LOOPS_MM, evaluate_separated_two_cuts, v_gap


def _synthetic_profile() -> dict[int, float]:
    return {y: 173.1 + (261.0 - 173.1) * ((y + 20) / 60.0) for y in range(-20, 50)}


def test_negative_control_rejects_height_mixing_coupling() -> None:
    """Negative control: hem V-gap must NEVER be added to C(y_stop) (the donning159 bug)."""
    prof = _synthetic_profile()
    res = evaluate_separated_two_cuts(prof, y_hem=-20, y_stop=40, guard_mm=2.5, loops_mm=LOOPS_MM)

    hem_60 = res['hem_unstretched_loop_by_v_mm']['60']
    buggy_mixed_60 = prof[40] + 2.0 * v_gap(40 - 2.5 - (-20), 60.0)
    assert hem_60 < buggy_mixed_60 - 50.0, 'Hem loop must use C(y_hem), never C(y_stop)!'
    assert abs(hem_60 - (prof[-20] + 2.0 * v_gap(57.5, 60.0))) < 0.05


def test_negative_control_wider_v_never_beats_intact_above_cuts() -> None:
    """Negative control: opening V wider (even to 180 deg) must NEVER reduce stretch below intact C(y_stop)."""
    prof = _synthetic_profile()
    res = evaluate_separated_two_cuts(prof, y_hem=-20, y_stop=40, guard_mm=2.5, loops_mm={'target': 300.0, 'straight': 350.0})
    for lname in ('target', 'straight'):
        row = res['loops'][lname]
        above = row['stretch_above_intact_pct']
        assert above > 0.0
        for ang, cell in row['by_v_deg'].items():
            assert cell['stretch_pct'] >= above, f'V={ang} beat intact skin above cuts!'


def test_negative_control_invalid_cut_heights_rejected() -> None:
    prof = _synthetic_profile()
    with pytest.raises(ValueError):
        evaluate_separated_two_cuts(prof, y_hem=-20, y_stop=-19, guard_mm=2.5, loops_mm={'t': 300.0})
    with pytest.raises(ValueError):
        evaluate_separated_two_cuts(prof, y_hem=-20, y_stop=99, guard_mm=2.5, loops_mm={'t': 300.0})


def test_donning180_report_provenance_wires_and_hygiene() -> None:
    rep_env = os.environ.get('DONNING180_REPORT')
    if not rep_env:
        pytest.skip('DONNING180_REPORT not set')
    p = Path(rep_env)
    raw = p.read_text(encoding='utf-8')
    for bad in ('/home/', '/Users/', '/mnt/rw/', '/tmp/'):
        assert bad not in raw, f'Host path leak {bad!r} in report!'

    rep = json.loads(raw)
    assert rep['schema'] == 'hand20.bare_donning.v3'
    prov = rep['provenance']
    # Negative control against old 423/duplicate-count bug
    assert prov['bare_mechanism_entries'] == 412
    assert prov['bare_mechanism_entries'] != 423
    assert prov['duplicate_names'] == 0

    # Exact wire digests must be present and non-empty
    wd = rep['wire_digests']
    assert wd['loom_part_count'] == 26
    assert wd['tap_part_count'] >= 15
    assert len(wd['wire_and_tap_bundle_sha256']) == 64

    # Both exact-plane and vertex-slab sweeps must be present and consistent
    rest = rep['bare_412_untruncated_sweeps']['rest']
    exact_r = rest['whole_bare_412_y_normal_exact_plane']['peak_girth_mm']
    slab_r = rest['whole_bare_412_y_normal_slab']['peak_girth_mm']
    assert 275.0 <= exact_r <= 286.0
    assert slab_r >= exact_r

    # 350 mm straight thumb must still require substantial stretch above Y40 intact tube
    if rep['seam_separated_two_cuts']:
        y40 = rep['seam_separated_two_cuts']['Y40']
        assert y40['loops']['secondary_check']['stretch_above_intact_pct'] > 25.0
        assert y40['loops']['target_string_test']['by_v_deg']['90']['stretch_pct'] >= y40['loops']['target_string_test']['stretch_above_intact_pct']
