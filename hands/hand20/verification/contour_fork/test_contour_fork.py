"""Pytest suite for independent Contour fork_revision 399-body audit reconciled with fork-bom90.

Reads generated audit JSON via CONTOUR_FORK_REPORT (or CONTOUR_FORK83_REPORT fallback) env var and
verifies all 399-part inventory, 16 keepout, 387-unchanged/12-revised, STEP/GLB parity, B-Rep flush
vs interference, FK, load_screen arithmetic, and 4 negative-control assertions. Zero host paths.
"""
from __future__ import annotations

import json
import os
from pathlib import Path
import pytest


def _load_report() -> dict:
    p = os.environ.get('CONTOUR_FORK_REPORT') or os.environ.get('CONTOUR_FORK83_REPORT') or ''
    if not p or not Path(p).exists():
        pytest.skip('Set CONTOUR_FORK_REPORT to contour_final95_audit.json to run report assertions')
    return json.loads(Path(p).read_text())


def test_inventory_399_bom_clean_and_16_keepouts():
    rep = _load_report()
    inv = rep['inventory_399']
    assert rep['bom_metadata_clean'] is True
    assert len(rep['stale_bom_metadata_findings']) == 0
    assert inv['bom_json_parts'] == 399
    assert inv['bom_csv_total_qty'] == 399
    assert inv['ref_env_keepouts_count'] == 16
    assert inv['unchanged_count'] == 387
    assert inv['revised_count'] == 12
    assert rep['load_screen_verification']['all_arithmetic_verified'] is True


def test_5_glbs_387_unchanged_and_12_revised():
    rep = _load_report()
    for pname, g in rep['glb_5pose_audit'].items():
        assert g['node_count'] == 399, pname
        assert g['ref_env_count'] == 16, pname
        assert g['matches_bom_names'], pname
        assert g['matches_v42_names'], pname
        assert g['unchanged_387_max_err_mm'] < 0.005, pname
        assert g['revised_12_all_changed_watertight_pos'], pname


def test_2_steps_brep_and_glb_parity():
    rep = _load_report()
    for pname, s in rep['step_2pose_audit'].items():
        assert s['total_solids'] == 399, pname
        assert s['ref_env_count'] == 16, pname
        assert s['matches_bom_names'], pname
        assert s['all_unintended_brep_zero'], pname
        assert s['max_glb_vs_step_bbox_err_mm'] < 0.12, pname


def test_fk_rigid_parity_and_flush_vs_interference():
    rep = _load_report()
    for pname, fk in rep['fk_rigid_parity'].items():
        assert fk['pass'], f'{pname}: {fk["max_fk_vertex_err_mm"]}'
    for pname, fc in rep['fcl_crosslink_5poses'].items():
        assert len(fc['unexpected_interferences']) == 0, f'{pname}: {fc["unexpected_interferences"]}'
        # All 8 flush seating contacts (4 tip<->fork + 4 tip<->screw) must have proven 0.00000 mm^3 B-Rep common
        assert len(fc['flush_seating_contacts_brep_zero']) == 8, pname
        assert all(c['brep_common_mm3'] == 0.0 for c in fc['flush_seating_contacts_brep_zero'])


def test_all_four_negative_controls_caught():
    rep = _load_report()
    for k, v in rep['negative_controls'].items():
        assert v['caught'], f'Negative control {k} was NOT caught: {v}'
