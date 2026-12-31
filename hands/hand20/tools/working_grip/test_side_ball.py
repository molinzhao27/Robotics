"""Focused offline unit tests for `tools.working_grip.side_ball` (fail-closed on stale pins/fixture)."""
from __future__ import annotations

from dataclasses import replace
import json
from pathlib import Path

import numpy as np
import pytest

from slim.simulation import grasp, inertia, rig as rigs
from tools.working_grip import side_ball
from tools.working_grip.manifest import Working416ManifestError


def test_locked_recipes_and_holdout24_integrity():
    cases = side_ball.verify_side_ball_integrity()
    assert len(cases) == 24
    assert side_ball.compute_holdout24_sha256(cases) == side_ball.HOLDOUT24_LOCK_SHA256
    assert side_ball.compute_recipe_fingerprint(side_ball.M4_RECIPE, side_ball.M4_THUMB_DELAY_S) == side_ball.M4_FINGERPRINT_SHA256

    m3 = side_ball.build_m3_trial()
    m4 = side_ball.build_m4_trial()
    assert m3.pre == m4.pre
    assert m3.grip == m4.grip
    assert np.allclose(np.array(m4.center_mm) - np.array(m3.center_mm), [0.0, -0.5, 0.0], atol=1e-9)
    assert m4.stand_mm == 95 and m4.across is True and m4.mass_g == 32 and m4.size_mm == (18,)
    assert set(side_ball.M3_UNSEEN_DIFFICULT_CASES).issubset({c["case"] for c in cases})


def test_disclaimer_simulation_only_no_bench_or_wire_claims():
    d = side_ball.DISCLAIMER
    assert d["analysis_only_simulation"] is True
    assert d["research_only"] is True
    assert d["eligible_or_publishable"] is False
    assert d["no_certification"] is True
    assert d["no_bench_or_hardware_claim"] is True
    assert d["no_deformable_wire_claim"] is True


def test_fail_closed_on_tampered_holdout24_lock(tmp_path: Path):
    good = dict(
        schema=side_ball.HOLDOUT24_SCHEMA,
        seed=side_ball.HOLDOUT24_SEED,
        sha256=side_ball.HOLDOUT24_LOCK_SHA256,
        cases=list(side_ball.HOLDOUT24_SIDE231),
    )
    good_p = tmp_path / "good.json"
    good_p.write_text(json.dumps(good), encoding="utf-8")
    assert len(side_ball.verify_side_ball_integrity(good_p)) == 24

    bad = json.loads(good_p.read_text(encoding="utf-8"))
    bad["cases"][0]["up"] = 0.658
    bad_p = tmp_path / "bad.json"
    bad_p.write_text(json.dumps(bad), encoding="utf-8")
    with pytest.raises(ValueError, match="Tampered or stale holdout24 lock"):
        side_ball.verify_side_ball_integrity(bad_p)


def test_fail_closed_on_stale_fixture_or_geometry_pin():
    m4 = side_ball.build_m4_trial()
    with pytest.raises(ValueError, match="fixture mismatch"):
        side_ball._validate_fixture_invariants(replace(m4, stand_mm=0))
    with pytest.raises(ValueError, match="fixture mismatch"):
        side_ball._validate_fixture_invariants(replace(m4, across=False))
    with pytest.raises(ValueError, match="Stale geometry_id"):
        side_ball._validate_fixture_invariants(replace(m4, geometry_id="0" * 64))
    with pytest.raises(ValueError, match="mass mismatch"):
        side_ball._validate_fixture_invariants(replace(m4, mass_g=50))


def test_cli_parser_and_manifest_gate(tmp_path: Path):
    ap = side_ball.build_arg_parser()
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
        side_ball.run_side_ball_replay(
            tmp_path / "missing_manifest.json",
            expected_manifest_sha256="0" * 64,
            out_dir=tmp_path / "out",
        )


def test_effective_friction_distinguishes_model_param_and_pair_contact():
    rig = rigs.load("slim")
    inert = inertia.resolve(rig, None)
    m4 = side_ball.build_m4_trial()

    # Default mu=None, soft_mu=None -> actual hand-object pair friction is 0.25 (NOT 0.35 and NOT 0.55)
    m_def = grasp.compiled(rig, inert, m4, mu=None)
    info_def = side_ball.inspect_effective_friction(m_def, mu_arg=None)
    assert info_def["model_default_sliding_friction"] == pytest.approx(0.25)
    assert info_def["model_assumptions_elastomer_friction"] == pytest.approx(0.55)
    assert info_def["model_mu_arg"] is None
    assert info_def["object_geom_mu"] == pytest.approx(0.25)
    assert info_def["soft_pad_geom_mu"] == pytest.approx(0.25)
    assert info_def["effective_pair_soft_object_mu"] == pytest.approx(0.25)
    assert info_def["effective_pair_hard_object_mu"] == pytest.approx(0.25)
    assert info_def["effective_pair_support_object_mu"] == pytest.approx(0.65)
    side_ball.verify_expected_pair_friction(info_def, expected_hand_object_mu=0.25)

    # Fail closed if someone asserts 0.35 on the default 0.25 scene
    with pytest.raises(ValueError, match="Effective hand-object pair friction mismatch"):
        side_ball.verify_expected_pair_friction(info_def, expected_hand_object_mu=0.35)

    # Explicit overrides (0.08 low-friction control, 0.35 explicit) are faithfully reflected and distinct
    info_low = side_ball.inspect_effective_friction(grasp.compiled(rig, inert, m4, mu=0.08), mu_arg=0.08)
    assert info_low["effective_pair_soft_object_mu"] == pytest.approx(0.08)
    assert info_low["effective_pair_support_object_mu"] == pytest.approx(0.65)

    info_035 = side_ball.inspect_effective_friction(grasp.compiled(rig, inert, m4, mu=0.35), mu_arg=0.35)
    assert info_035["effective_pair_soft_object_mu"] == pytest.approx(0.35)
    with pytest.raises(ValueError, match="Effective hand-object pair friction mismatch"):
        side_ball.verify_expected_pair_friction(info_035, expected_hand_object_mu=0.25)

    # Corrected provenance metadata matches actual 0.25
    corr = side_ball.PRIOR_SIDE231_REFERENCE["effective_friction_correction"]
    assert corr["actual_hand_object_pair_mu"] == pytest.approx(0.25)
    assert corr["actual_support_object_pair_mu"] == pytest.approx(0.65)

