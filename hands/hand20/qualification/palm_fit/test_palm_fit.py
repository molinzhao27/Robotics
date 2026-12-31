"""Tests, negative controls, and portability checks for qualification/palm_fit/.

    HAND20=. python -m pytest -v qualification/palm_fit/test_palm_fit.py
"""
import hashlib
import json
import os
import re
from pathlib import Path

import pytest

from qualification.palm_fit import coupon as c

HAND = Path(os.environ.get('HAND20', c.DEFAULT_HAND))


def test_archive_is_preserved_and_rejected_as_current_evidence():
    from qualification.production_tip.envelope import check_identity

    raw = (c.HERE / 'report.json').read_bytes()
    assert hashlib.sha256(raw).hexdigest() == '6fa76564305812ecdc40e8ff07dda303bc32b1fe75f53b2ba174b75bc204e622'
    old = json.loads(raw)
    with pytest.raises(ValueError, match='profile.json'):
        check_identity(old['sha256']['slim/architecture/profile.json'], old['skeleton_sha256'])


def test_report_hashes_and_mass_bounds():
    data = json.loads(c.CURRENT_REPORT.read_text())
    changed = [s for s, h in data['sha256'].items()
               if hashlib.sha256((HAND / s).read_bytes()).hexdigest() != h]
    assert not changed, f'Rerun qualification.palm_fit.coupon, changed: {changed}'

    c._use_hand(HAND)
    from qualification.production_tip.lineage import source_identity
    assert data['source'] == source_identity(HAND)
    from slim import palm, profile
    live_skel = hashlib.sha256(json.dumps(profile.CONFIG, sort_keys=True).encode()).hexdigest()
    assert data['skeleton_sha256'] == live_skel
    assert data['palm_datums']['slot_y_mm'] == pytest.approx(float(palm.SLOT_Y), abs=1e-3)
    assert data['palm_datums']['guard_xy_mm'] == [[round(float(x), 3), round(float(y), 3)] for x, y in palm.GUARD_XY]
    assert data['assumed_actuators']['physically_measured'] is False

    assert data['physical_test'] is False
    # Target mass ~7-10 g PETG total.
    assert 6.0 <= data['kit_totals']['est_mass_petg_g'] <= 10.5
    assert set(data['parts']) == {'palm_frame_radial_crop', 'palm_guard_radial_crop', 'tab_gauge_14p50'}
    for name, p in data['parts'].items():
        assert p['solids'] == 1, name
        assert p['valid'] is True, name
        assert p['bed_contact_mm2'] >= 100.0, name


def test_positive_fits_and_negative_fault_controls():
    data = json.loads(c.CURRENT_REPORT.read_text())
    pos = data['positive_checks']
    assert pos['index_real_seat_overlap_mm3'] == pytest.approx(0.0, abs=1e-5)
    assert pos['thumb_real_seat_overlap_mm3'] == pytest.approx(0.0, abs=1e-5)
    assert pos['guard_to_frame_contact_mm'] == pytest.approx(0.0, abs=1e-3)
    assert pos['guard_to_frame_overlap_mm3'] == pytest.approx(0.0, abs=1e-5)
    assert pos['guard_1_screw_overlap_mm3'] == pytest.approx(0.0, abs=1e-5)
    assert pos['guard_3_screw_overlap_mm3'] == pytest.approx(0.0, abs=1e-5)
    assert pos['tab_14p50_index_overlap_mm3'] == pytest.approx(0.0, abs=1e-5)
    assert pos['tab_14p50_thumb_overlap_mm3'] == pytest.approx(0.0, abs=1e-5)

    neg = data['negative_controls']
    assert neg['all_faults_caught'] is True
    # 14.95 mm oversized tab collides with both 14.90 mm slots (index & 20 deg tilted thumb).
    assert neg['tab_nogo_14p95_index_overlap_mm3'] > 0.1
    assert neg['tab_nogo_14p95_thumb_overlap_mm3'] > 0.1
    # 0.30 mm lateral insert drift collides with guard_1 90 deg countersink cone.
    assert neg['guard_1_csk_drift_0p30_overlap_mm3'] > 0.5


def test_orientations_match_slim_recipes():
    data = json.loads(c.CURRENT_REPORT.read_text())
    assert data['parts']['palm_frame_radial_crop']['print_transform']['down_local'] == '-z'
    assert data['parts']['palm_frame_radial_crop']['recipe_hint']['support'] == 'part'
    assert data['parts']['palm_guard_radial_crop']['print_transform']['down_local'] == '+z'
    assert data['parts']['palm_guard_radial_crop']['recipe_hint']['support'] == 'none'
    assert data['parts']['tab_gauge_14p50']['recipe_hint']['support'] == 'none'


def test_no_workstation_paths_or_trial_stamps():
    """Negative portability control: no OS-specific paths, usernames, cache dirs, or trial stamps."""
    forbidden = re.compile(
        r'(/Users/|/home/|C:\\|\.cache/|one_thread\.py|runtime\d+|palm16\d|X/)',
        re.IGNORECASE,
    )
    for path in sorted(c.HERE.iterdir()):
        if path.is_file() and path.name != Path(__file__).name:
            text = path.read_text(errors='ignore')
            hits = forbidden.findall(text)
            assert not hits, f'Non-portable path/stamp in {path.name}: {hits}'
