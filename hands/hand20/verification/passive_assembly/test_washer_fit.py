"""Portable verification tests for passrisk117 CURRENT DEFAULT 82-solid washed passive hardware CAD audit."""
from __future__ import annotations

import copy
import json
from pathlib import Path

import pytest

from . import _evidence_loader as loader
from ._evidence_loader import load_and_check_report, resolve_report

EXPECTED_SCHEMA = 'hand20.passrisk117_washer_fit.v1'
FILENAME = 'passrisk117_report.json'
ENV_VAR = 'PASSRISK117_REPORT'
REPRODUCE_CMD = 'PASSBUILD_DIR=<passbuild102> BASE110_DIR=<hand20> ./reproduce_passrisk117.sh'


def validate_passrisk117(rep: dict) -> None:
    bom = rep['bom_solid_count_check']
    assert bom['total_assembly_solids'] == 82
    assert bom['petg_prints'] == 23 and bom['total_hardware'] == 59
    assert bom['screws_m3x18'] == 17 and bom['screws_m3x14'] == 5
    assert bom['nuts_din985_m3'] == 22
    assert bom['washers_din433_m3_flexion_head_only'] == 15
    assert bom['legacy_bare_control_solids'] == 67

    rc = rep['route_coverage']
    assert rc['routes_screened'] == 44 and rc['total_waypoints'] >= 900

    fc = rep['flexion_counterbore_and_washer_summary']
    assert fc['cbore_diameter_min_max_mm'] == [6.2, 6.2]
    assert fc['din125_od_7_0_radial_interference_mm'] < -0.3   # Regular DIN 125 OD 7.0 cannot fit
    assert fc['din433_od_6_0_radial_clear_mm'] >= 0.10         # DIN 433 OD 6.0 nominal clearance
    assert fc['head_recess_washed_050_mm'][0] >= 1.05          # Nominal ~1.10 mm recessed
    assert fc['tail_vs_petg_wall_nom_mm'][1] <= -0.25          # Nominal -0.30 mm recessed
    assert fc['eng_worst_short_mm'][0] >= 5.00                 # Robust nylon engagement even in short stack

    # Monotonicity & positive clearance across all 44 routes (including washed adverse stack)
    gt = rep['global_worst_tail_across_44_routes_brep']
    assert gt['washed_18_14_nom']['brep_gap_mm'] > 1.00
    assert gt['washed_18_14_sleeve_00']['brep_gap_mm'] > 0.70
    assert gt['washed_18_14_bare_025']['brep_gap_mm'] > 0.50
    assert gt['washed_18_14_adverse']['brep_gap_mm'] > 0.20
    assert gt['washed_18_14_adverse']['brep_gap_mm'] <= gt['washed_18_14_bare_025']['brep_gap_mm'] + 0.02
    assert gt['washed_18_14_bare_025']['brep_gap_mm'] <= gt['washed_18_14_sleeve_00']['brep_gap_mm'] + 0.02
    assert gt['washed_18_14_sleeve_00']['brep_gap_mm'] <= gt['washed_18_14_nom']['brep_gap_mm'] + 0.02

    gh = rep['global_worst_head_across_44_routes_brep']
    assert gh['head_washed_055']['brep_gap_mm'] > 1.50


def test_passrisk117_report_integrity():
    rep = resolve_report(ENV_VAR, FILENAME, expected_schema=EXPECTED_SCHEMA, reproduce_cmd=REPRODUCE_CMD)
    validate_passrisk117(rep)


def test_passrisk117_negative_controls(tmp_path: Path, monkeypatch: pytest.MonkeyPatch):
    monkeypatch.setenv(ENV_VAR, str(tmp_path / 'missing_117.json'))
    with pytest.raises(FileNotFoundError):
        resolve_report(ENV_VAR, FILENAME, expected_schema=EXPECTED_SCHEMA, reproduce_cmd=REPRODUCE_CMD)

    bad_json = tmp_path / 'bad.json'
    bad_json.write_text('not-json', encoding='utf-8')
    with pytest.raises(AssertionError, match='Malformed JSON'):
        load_and_check_report(bad_json, expected_schema=EXPECTED_SCHEMA)

    swapped = tmp_path / 'swapped.json'
    swapped.write_text(json.dumps({'schema': 'hand20.passrisk110_mcp_tail_risk.v1'}), encoding='utf-8')
    with pytest.raises(AssertionError, match='Swapped or wrong report schema'):
        load_and_check_report(swapped, expected_schema=EXPECTED_SCHEMA)

    leaked = tmp_path / 'leaked.json'
    leaked.write_text(json.dumps({'schema': EXPECTED_SCHEMA, 'path': '/Users/alice/hand20'}), encoding='utf-8')
    with pytest.raises(AssertionError, match='Forbidden host path'):
        load_and_check_report(leaked, expected_schema=EXPECTED_SCHEMA)

    monkeypatch.delenv(ENV_VAR, raising=False)
    good = resolve_report(ENV_VAR, FILENAME, expected_schema=EXPECTED_SCHEMA, reproduce_cmd=REPRODUCE_CMD)
    bad_din125 = copy.deepcopy(good)
    bad_din125['flexion_counterbore_and_washer_summary']['din125_od_7_0_radial_interference_mm'] = 0.05
    with pytest.raises(AssertionError):
        validate_passrisk117(bad_din125)

    bad_adverse = copy.deepcopy(good)
    bad_adverse['global_worst_tail_across_44_routes_brep']['washed_18_14_adverse']['brep_gap_mm'] = 0.0
    with pytest.raises(AssertionError):
        validate_passrisk117(bad_adverse)

    # Optional bundled evidence absent + no env var -> clean skip with reproduction hint (never FileNotFoundError)
    monkeypatch.setattr(loader, 'EVIDENCE_DIR', tmp_path / 'no_evidence_dir')
    with pytest.raises(pytest.skip.Exception, match='reproduce_passrisk117.sh'):
        resolve_report(ENV_VAR, FILENAME, expected_schema=EXPECTED_SCHEMA, reproduce_cmd=REPRODUCE_CMD)
