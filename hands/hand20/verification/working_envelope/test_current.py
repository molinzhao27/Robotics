"""Portable controls for the working 416 receipts and the blocked display leg."""
import os
import shutil
from pathlib import Path

import pytest

from tools.working_program.common import read, write
from tools.thumbaudit.audit_ok_tips import fixtures
from . import binding as B
from . import current as C


@pytest.fixture(scope='module')
def program():
    return B.load()


def test_motion_inputs_and_terminal_scopes(program):
    data, negative, witness = program
    report = read(C.HERE / 'results.json')
    assert all(report['inputs'][k] == v for k, v in B.provenance(data).items())
    assert report['physical_release'] is report['motor_approval'] is report['room_ok'] is False
    assert report['program'] == data['summary']
    assert report['program_rear_reach']['directed_timing_cases'] == 336
    assert set(data['refused_legs']) == {B.FAILED} and B.FAILED not in data['edges']
    assert data['positions']['round_ok'] != negative
    assert all(negative[j] == data['positions']['round_ok'][j] for j in B.P.JOINTS[:16])
    assert set(report['round_ok']['legs']) == set(B.display.BATCH)
    assert witness['thumb']['pitch_deg'] > 80.
    for name, f in [('round_ok', 'round_ok_pose.json'), ('pinch_index', 'fit_index.json')]:
        C.verify_report(read(C.FIXTURES / f), fixtures(data, witness)[name])


@pytest.mark.parametrize('name', ['release.json', 'native.synchronized.json', 'active.display.json',
                                  'active.viewer.json', 'program256.json', 'round_ok.json'])
def test_stale_proof_fails_before_consumption(tmp_path, name):
    copy = tmp_path / 'working416'
    shutil.copytree(B.PROOF, copy)
    path = copy / name
    path.write_bytes(path.read_bytes() + b' ')
    with pytest.raises(ValueError, match='release|wrong or stale'):
        B.load(copy)


@pytest.mark.parametrize('edit', ['dropped', 'playable', 'collision', 'knot'])
def test_cannot_lose_or_admit_old_thumb_late_failure(edit):
    data = read(B.PROOF / 'program256.json')
    old = read(B.PROOF / 'active.viewer.json')['checks'][B.FAILED]
    if edit == 'dropped':
        data['refused_legs'][B.FAILED]['timing_holds'].clear()
    elif edit == 'playable':
        data['edges'][B.FAILED] = data['edges'][B.display.TERMINAL]
    elif edit == 'collision':
        old['signed']['-1']['stages'][1]['contact']['gap_mm'] = .001
    else:
        old['signed']['-1']['q'][2][16] += .00001
    with pytest.raises(ValueError, match='thumb-late'):
        B.check_control(data, old)


def test_technical_holds_are_distinct_from_motion_clearance(tmp_path):
    r = C.wire_record()
    cad = r['rear']
    assert len(cad['cad_tap_intersections']) == 10 and len(cad['cad_jacket_gaps_mm']) == 5
    assert len(r['intra_bundle_negative_gaps']) == 5
    assert cad['palm_at_85_deg']['production_mm'] > 0. > cad['palm_at_85_deg']['rejected_guide_mm']
    assert r['nominal_doubled_growth_pocket_margin_mm']['thumb_cmc'] == 0.
    assert r['cmc_lift_020']['physical_overrun_mm'] < 0. < r['cmc_lift_020']['enlarged_overrun_mm']
    assert r['cmc_cut_window_study']['cut_authorized'] is False
    r['strict_10_85']['thumb_opposition']['passed'] = True
    bad = tmp_path / 'wrong.json'
    write(bad, r)
    with pytest.raises(ValueError, match='changed wire evidence'):
        C.wire_record(bad)


@pytest.mark.parametrize('var', ['HAND20_CORE_EXPORT', 'HAND20_PLATE_EXPORT'])
def test_reject_other_manifest(var):
    if not os.getenv(var):
        pytest.skip('set ' + var + ' to exercise actual export refusal')
    with pytest.raises(ValueError, match='manifest.json'):
        B.verify_export(Path(os.environ[var]))


def test_altered_or_historical_report_refused():
    report = read(C.HERE / 'results.json')
    for edit in (dict(schema='hand20.working_envelope.v2'), dict(physical_release=True),
                 dict(strict_10_85_passed=True), dict(guard=dict(ok=True))):
        with pytest.raises(ValueError, match='altered working envelope'):
            C.verify_report(report | edit, report)
