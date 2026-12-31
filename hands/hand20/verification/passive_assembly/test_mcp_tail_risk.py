"""Portable verification tests for passrisk110 continuous 44-route unwashed MCP tail-risk control."""
from __future__ import annotations

import copy
import json
from pathlib import Path

import pytest

from ._evidence_loader import load_and_check_report, resolve_report

EXPECTED_SCHEMA = 'hand20.passrisk110_mcp_tail_risk.v1'
FILENAME = 'passrisk110_report.json'
ENV_VAR = 'PASSRISK110_REPORT'
REPRODUCE_CMD = 'PASSBUILD_DIR=<passbuild102> BASE110_DIR=<hand20> ./reproduce_passrisk110.sh'


def validate_passrisk110(rep: dict) -> None:
    rc = rep['route_coverage']
    assert rc['routes_screened'] == 44
    assert rc['total_waypoints'] >= 900
    assert 'rest>fist' in rep['key_routes_worst_brep']
    assert 'contact_index>fist' in rep['key_routes_worst_brep']

    gw = rep['global_worst_across_44_routes_brep']
    assert gw['18_14_nom']['brep_tail_gap_mm'] > 0.50
    assert gw['18_14_adverse']['brep_tail_gap_mm'] <= gw['18_14_plus035']['brep_tail_gap_mm'] + 0.02
    assert gw['18_14_plus035']['brep_tail_gap_mm'] <= gw['18_14_nom']['brep_tail_gap_mm'] + 0.02
    assert gw['18_14_nom']['brep_tail_gap_mm'] <= gw['16_12_nom']['brep_tail_gap_mm'] + 0.02


def test_passrisk110_report_integrity():
    rep = resolve_report(ENV_VAR, FILENAME, expected_schema=EXPECTED_SCHEMA, reproduce_cmd=REPRODUCE_CMD)
    validate_passrisk110(rep)


def test_passrisk110_negative_controls(tmp_path: Path, monkeypatch: pytest.MonkeyPatch):
    monkeypatch.setenv(ENV_VAR, str(tmp_path / 'missing_110.json'))
    with pytest.raises(FileNotFoundError):
        resolve_report(ENV_VAR, FILENAME, expected_schema=EXPECTED_SCHEMA, reproduce_cmd=REPRODUCE_CMD)

    bad_json = tmp_path / 'bad.json'
    bad_json.write_text('{"schema": ', encoding='utf-8')
    with pytest.raises(AssertionError, match='Malformed JSON'):
        load_and_check_report(bad_json, expected_schema=EXPECTED_SCHEMA)

    swapped = tmp_path / 'swapped.json'
    swapped.write_text(json.dumps({'schema': 'hand20.passfit107_hardware_tradeoff.v1'}), encoding='utf-8')
    with pytest.raises(AssertionError, match='Swapped or wrong report schema'):
        load_and_check_report(swapped, expected_schema=EXPECTED_SCHEMA)

    monkeypatch.delenv(ENV_VAR, raising=False)
    good = resolve_report(ENV_VAR, FILENAME, expected_schema=EXPECTED_SCHEMA, reproduce_cmd=REPRODUCE_CMD)
    bad_routes = copy.deepcopy(good)
    bad_routes['route_coverage']['routes_screened'] = 10
    with pytest.raises(AssertionError):
        validate_passrisk110(bad_routes)
