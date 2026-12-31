"""Focused offline unit tests for `tools.working_grip.oblique_ball` (fail-closed on stale pins/fixture)."""
from __future__ import annotations

from dataclasses import replace
import json
from pathlib import Path

import numpy as np
import pytest

from slim.simulation.search.ball_oblique.search import spec_fingerprint
from tools.working_grip import locked, oblique_ball
from tools.working_grip.manifest import Working416ManifestError


def test_locked_oblique_recipe_and_grip224_preserved():
    cases = oblique_ball.verify_oblique_ball_integrity()
    assert len(cases) == 32
    spec = oblique_ball.build_locked_oblique_ball_spec()
    assert spec_fingerprint(spec) == oblique_ball.LOCKED_OBLIQUE_FINGERPRINT_SHA256
    assert spec.name == "eq_du0.0_dd0.0_sqA"
    assert spec.tilt_x_deg == 18.0 and spec.th_lead == 0.0

    # Locked grip224 baseline must remain completely untouched
    locked.verify_locked_integrity()
    base = locked.build_locked_ball_spec()
    assert spec.trial.pre == base.trial.pre
    assert spec.trial.center_mm == base.trial.center_mm
    dg = np.ravel(spec.trial.grip) - np.ravel(base.trial.grip)
    assert dg[2] == pytest.approx(1.5, abs=1e-6)
    assert dg[3] == pytest.approx(1.0, abs=1e-6)
    assert dg[18] == pytest.approx(1.0, abs=1e-6)
    assert dg[19] == pytest.approx(1.0, abs=1e-6)

    case_names = {c for c, _ in cases}
    assert oblique_ball.REPRESENTATIVE_RECOVERED_CASE in case_names
    assert oblique_ball.REPRESENTATIVE_STILL_DROPPING_CASE in case_names
    assert set(oblique_ball.REMAINING_H32_DROPS).issubset(case_names)


def test_disclaimer_honest_not_full_solution():
    d = oblique_ball.DISCLAIMER
    assert d["analysis_only_simulation"] is True
    assert d["not_a_full_solution"] is True
    assert d["no_certification"] is True
    assert d["no_bench_or_hardware_claim"] is True
    assert d["no_deformable_wire_claim"] is True
    ref = oblique_ball.PRIOR_BALL232_REFERENCE
    assert ref["holdout32_new"] == "30/32"
    assert ref["holdout32_baseline_grip224"] == "28/32"
    assert ref["prior_blind32_new"] == "32/32"
    assert ref["prior_blind32_baseline_grip224"] == "30/32"


def test_fail_closed_on_tampered_fixture_or_holdout32(tmp_path: Path):
    spec = oblique_ball.build_locked_oblique_ball_spec()
    with pytest.raises(ValueError, match="fixture mismatch"):
        oblique_ball._validate_fixture_invariants(replace(spec, trial=replace(spec.trial, stand_mm=0)))
    with pytest.raises(ValueError, match="Stale geometry_id"):
        oblique_ball._validate_fixture_invariants(replace(spec, trial=replace(spec.trial, geometry_id="0" * 64)))
    with pytest.raises(ValueError, match="pose/lead mismatch"):
        oblique_ball._validate_fixture_invariants(replace(spec, tilt_x_deg=0.0))

    bad_lock = tmp_path / "bad_h32.json"
    bad_lock.write_text(
        json.dumps(
            dict(
                holdout32_sha256="0" * 64,
                holdout32_cases=[dict(case=c, **kw) for c, kw in oblique_ball.HOLDOUT32_BALL231],
            )
        ),
        encoding="utf-8",
    )
    with pytest.raises(ValueError, match="Tampered or mismatched"):
        oblique_ball.verify_oblique_ball_integrity(bad_lock)


def test_cli_parser_and_manifest_gate(tmp_path: Path):
    ap = oblique_ball.build_arg_parser()
    ns = ap.parse_args(
        [
            "--manifest",
            str(tmp_path / "manifest.json"),
            "--expected-manifest-sha256",
            "0" * 64,
            "--mode",
            "equivalence",
            "--out-dir",
            str(tmp_path / "out"),
        ]
    )
    assert ns.mode == "equivalence"
    with pytest.raises(Working416ManifestError):
        oblique_ball.run_oblique_ball_replay(
            tmp_path / "missing_manifest.json",
            expected_manifest_sha256="0" * 64,
            out_dir=tmp_path / "out",
        )
