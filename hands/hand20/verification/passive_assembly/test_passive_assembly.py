"""Portable verification tests for passfit104 legacy 67-body bare 16/12 passive first-assembly control."""
from __future__ import annotations

import copy
import json
from pathlib import Path

import pytest

from ._evidence_loader import load_and_check_report, resolve_report

EXPECTED_SCHEMA = 'hand20.passfit104_first_assembly.v2'
FILENAME = 'passfit104_report.json'
ENV_VAR = 'PASSFIT104_REPORT'
REPRODUCE_CMD = 'PASSBUILD_DIR=<passbuild102> ./reproduce_passfit104.sh'


def validate_passfit104(rep: dict) -> None:
    pp = rep['parse_and_parity']
    assert pp['leaves_67_count'] == 67
    assert pp['petg_count'] == 23 and pp['fastener_count'] == 44
    assert pp['leaves_23_count'] == 23
    assert pp['all_67_brep_valid'] is True
    assert pp['max_vol_diff_vs_23_mm3'] < 1e-3
    assert pp['max_centroid_diff_vs_23_mm'] < 1e-3
    assert pp['max_bbox_diff_vs_23_mm'] < 1e-3

    ex = rep['exact_brep_intersections']
    assert ex['coaxial_threaded_mates_verified'] == 22
    assert ex['petg_vs_petg_collisions_count'] == 0
    assert ex['fastener_vs_petg_fouling_count'] == 0
    assert ex['fastener_vs_other_fastener_count'] == 0
    assert rep['joint_summary']['total_joints'] == 22
    assert rep['joint_summary']['unseated_head_count'] == 0
    assert rep['joint_summary']['unseated_nut_count'] == 0


def test_passfit104_report_integrity():
    rep = resolve_report(ENV_VAR, FILENAME, expected_schema=EXPECTED_SCHEMA, reproduce_cmd=REPRODUCE_CMD)
    validate_passfit104(rep)


def test_passfit104_negative_controls(tmp_path: Path, monkeypatch: pytest.MonkeyPatch):
    # 1. Explicit missing path MUST fail (never skip)
    monkeypatch.setenv(ENV_VAR, str(tmp_path / 'does_not_exist.json'))
    with pytest.raises(FileNotFoundError):
        resolve_report(ENV_VAR, FILENAME, expected_schema=EXPECTED_SCHEMA, reproduce_cmd=REPRODUCE_CMD)

    # 2. Malformed JSON MUST fail
    bad_json = tmp_path / 'bad.json'
    bad_json.write_text('{not valid json', encoding='utf-8')
    with pytest.raises(AssertionError, match='Malformed JSON'):
        load_and_check_report(bad_json, expected_schema=EXPECTED_SCHEMA)

    # 3. Swapped report schema MUST fail
    swapped = tmp_path / 'swapped.json'
    swapped.write_text(json.dumps({'schema': 'hand20.passrisk117_washer_fit.v1'}), encoding='utf-8')
    with pytest.raises(AssertionError, match='Swapped or wrong report schema'):
        load_and_check_report(swapped, expected_schema=EXPECTED_SCHEMA)

    # 4. Host path leak MUST fail
    leaked = tmp_path / 'leaked.json'
    leaked.write_text(json.dumps({'schema': EXPECTED_SCHEMA, 'leak': '/home/user/secret'}), encoding='utf-8')
    with pytest.raises(AssertionError, match='Forbidden host path'):
        load_and_check_report(leaked, expected_schema=EXPECTED_SCHEMA)

    # 5. Out-of-limit quantitative data MUST fail
    monkeypatch.delenv(ENV_VAR, raising=False)
    good = resolve_report(ENV_VAR, FILENAME, expected_schema=EXPECTED_SCHEMA, reproduce_cmd=REPRODUCE_CMD)
    bad_data = copy.deepcopy(good)
    bad_data['exact_brep_intersections']['petg_vs_petg_collisions_count'] = 1
    with pytest.raises(AssertionError):
        validate_passfit104(bad_data)
