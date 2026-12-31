"""Portable verification tests for passfit107 hardware-length tradeoff & 8-pose assembly-sweep audit."""
from __future__ import annotations

import copy
import json
from pathlib import Path

import pytest

from ._evidence_loader import load_and_check_report, resolve_report

EXPECTED_SCHEMA = 'hand20.passfit107_hardware_tradeoff.v1'
FILENAME = 'passfit107_report.json'
ENV_VAR = 'PASSFIT107_REPORT'
REPRODUCE_CMD = 'PASSBUILD_DIR=<passbuild102> BASE100_DIR=<hand20> ./reproduce_passfit107.sh'


def validate_passfit107(rep: dict) -> None:
    sc = rep['summary_counts']
    assert sc['total_joints'] == 22
    assert len(sc['poses_evaluated']) == 8
    assert 'fist' in sc['poses_evaluated'] and 'spread' in sc['poses_evaluated'] and 'personal' in sc['poses_evaluated']
    assert sc['tail_collisions_lt_0_05mm_at_0mm'] == 0
    assert sc['tail_collisions_lt_0_05mm_at_plus2mm'] == 0
    assert len(rep['pocket_and_margin_audit']) == 22
    assert len(rep['posed_tail_clearance_worst_case']) == 22

    # Monotonicity: extending tail (+2 mm) cannot increase minimum clearance over +0 mm
    for row in rep['posed_tail_clearance_worst_case']:
        assert row['min_clear_plus2mm_mm'] <= row['min_clear_0mm_mm'] + 0.05

    # Palmar-axis digit insertion & independent wrist sweeps clear
    sweeps = rep['assembly_sweeps']
    assert all(s['palmar_axis_clear'] is True for s in sweeps['digit_to_palm_slide_sweeps'])
    assert all(s['clear'] is True for s in sweeps['wrist_slide_sweeps'])


def test_passfit107_report_integrity():
    rep = resolve_report(ENV_VAR, FILENAME, expected_schema=EXPECTED_SCHEMA, reproduce_cmd=REPRODUCE_CMD)
    validate_passfit107(rep)


def test_passfit107_negative_controls(tmp_path: Path, monkeypatch: pytest.MonkeyPatch):
    monkeypatch.setenv(ENV_VAR, str(tmp_path / 'missing_107.json'))
    with pytest.raises(FileNotFoundError):
        resolve_report(ENV_VAR, FILENAME, expected_schema=EXPECTED_SCHEMA, reproduce_cmd=REPRODUCE_CMD)

    bad_json = tmp_path / 'bad.json'
    bad_json.write_text('[1, 2, 3', encoding='utf-8')
    with pytest.raises(AssertionError, match='Malformed JSON'):
        load_and_check_report(bad_json, expected_schema=EXPECTED_SCHEMA)

    swapped = tmp_path / 'swapped.json'
    swapped.write_text(json.dumps({'schema': 'hand20.passfit104_first_assembly.v2'}), encoding='utf-8')
    with pytest.raises(AssertionError, match='Swapped or wrong report schema'):
        load_and_check_report(swapped, expected_schema=EXPECTED_SCHEMA)

    monkeypatch.delenv(ENV_VAR, raising=False)
    good = resolve_report(ENV_VAR, FILENAME, expected_schema=EXPECTED_SCHEMA, reproduce_cmd=REPRODUCE_CMD)
    bad_mono = copy.deepcopy(good)
    bad_mono['posed_tail_clearance_worst_case'][0]['min_clear_plus2mm_mm'] = (
        bad_mono['posed_tail_clearance_worst_case'][0]['min_clear_0mm_mm'] + 1.0
    )
    with pytest.raises(AssertionError):
        validate_passfit107(bad_mono)
