"""Fast unit, negative-control, and optional-artifact checks for verification.opp176."""
from __future__ import annotations

import json
import os
import re
from pathlib import Path

import numpy as np
import pytest

from slim.wiring import routes, shapes
from verification.opp176 import (
    DENSE_GRID_2P5,
    NAME,
    detect_bifurcation,
    physical_vs_term_motor_gaps,
    rear_stack_metrics,
    solver_identity,
    strip_budget,
)


def test_solver_identity_and_dense_2p5_grid():
    ident = solver_identity()
    assert ident["status"] == "investigation_only_not_production"
    assert ident["include_outer_x"] is False
    assert ident["include_brace_box"] is False
    assert DENSE_GRID_2P5[0] == -20.0 and DENSE_GRID_2P5[-1] == 85.0
    assert np.allclose(np.diff(DENSE_GRID_2P5), 2.5)


def test_strip_budget_and_physical_motor_vs_inflated_term_distinction():
    r_live = routes.route(NAME)
    sb = strip_budget(r_live)
    assert sb["out_foil_margin_mm"] > 0.20 and sb["in_foil_margin_mm"] > 0.20
    assert sb["parent_coloc_gap_to_thumb_feed_mm"] > 0.30
    assert sb["child_coloc_gap_to_cmc_out_mm"] > 0.30

    # On stored route172 thumb_opposition at 80 deg, physical motor shell (-9.55) clears
    # by >= +0.29 mm while inflated TERM (-10.05) sits near 0.000 mm.
    x80 = shapes.crossing(NAME, 80.0)
    gaps = physical_vs_term_motor_gaps(x80, 80.0)
    assert min(gaps["physical_motor_parent_mm"], gaps["physical_motor_child_mm"]) >= 0.25
    assert min(gaps["inflated_term_can_parent_mm"], gaps["inflated_term_can_child_mm"]) < 0.05
    rsm = rear_stack_metrics(x80, 80.0)
    assert rsm["parent"]["stands_out_above_REAR_9p55_mm"] > rsm["parent"]["stands_out_above_TOP_10p05_mm"] + 0.45


def test_bifurcation_detector_positive_and_negative_controls():
    x0 = shapes.crossing(NAME, 80.0)
    clean = detect_bifurcation({80.0: x0}, {80.0: x0.copy()})
    assert clean["bifurcated"] is False and clean["max_bifurcation_mm"] == 0.0

    # Negative control: 0.40 mm branch jump on closing vs opening is caught
    shifted = x0.copy()
    shifted[:, 20, 0] -= 0.40
    caught = detect_bifurcation({80.0: x0}, {80.0: shifted})
    assert caught["bifurcated"] is True and caught["max_bifurcation_mm"] >= 0.39


def test_optional_opp176_snapshot_artifacts_when_provided():
    out_dir = os.environ.get("OPP176_OUT_DIR")
    if not out_dir:
        pytest.skip("Set OPP176_OUT_DIR to validate generated X/snapshots/opp176/out artifacts")
    p = Path(out_dir)
    results_json, report_md, patch_file = p / "opp176_results.json", p / "OPP176_REPORT.md", p / "route172_back0p50_param.patch"
    data = json.loads(results_json.read_text(encoding="utf-8"))
    r = data["results"]

    assert r["R172_N44_OD0.63"]["max_bifurcation_mm"] >= 0.35
    assert r["R172_N87_OD0.63"]["max_bifurcation_mm"] >= 0.35
    assert r["Ref_back0.50_sl4.00_N44"]["max_bifurcation_mm"] <= 0.005
    assert r["Ref_back0.50_sl4.00_N87"]["max_bifurcation_mm"] <= 0.005

    pat = re.compile(r"/home/|/mnt/|/Users/|molinpc|mac-mini|\bmolin\b")
    for fp in (results_json, report_md, patch_file):
        assert fp.is_file(), f"Missing {fp.name}"
        assert not pat.search(fp.read_text(encoding="utf-8")), f"Host/private token in {fp.name}"
