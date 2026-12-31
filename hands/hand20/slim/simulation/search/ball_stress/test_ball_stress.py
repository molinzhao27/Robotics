"""Unit tests for slim.simulation.search.ball_stress (non-release research runner)."""
from dataclasses import replace
from pathlib import Path

import numpy as np
import pytest

from slim.simulation import inertia, rig as rigs
from slim.simulation.search.ball_cmc60.search import (
    CMC_RESERVE_MAX_DEG,
    candidate_fingerprint_with_lead,
    SEALED_HELD_OUT_BALL180,
    SEALED_HELD_OUT_BALL183,
)
from slim.simulation.search.ball_oblique.search import SEALED_HELD_OUT_12_BALL191
from slim.simulation.search.ball_stress.run_stress import (
    CUBE32_PLACEMENTS,
    CUBE32_SEED,
    CUBE32_SHA256,
    OCTANT8_PLACEMENTS,
    PHYSICAL_CMC_LIMIT_DEG,
    TILT18_EP100_SHA256,
    archived_v2_spec,
    archived_winner_spec,
    audit_cmc_power_loss,
    build_cube32_placements,
    default_v2_spec,
    default_winner_spec,
    summarize_paired_cube32,
    validate_candidate_provenance,
)
from slim.simulation.search.whole_cycle.search import TRAIN_AXIAL_2MM


def _key(d: dict[str, float]) -> tuple[float, float, float]:
    return (float(d.get("up", 0.0)), float(d.get("along", 0.0)), float(d.get("depth", 0.0)))


def test_cube32_is_deterministic_balanced_and_disjoint():
    assert build_cube32_placements(CUBE32_SEED) == CUBE32_PLACEMENTS
    assert len(CUBE32_PLACEMENTS) == 32
    pts = [_key(kw) for _, kw in CUBE32_PLACEMENTS]
    assert len(set(pts)) == 32
    arr = np.asarray(pts)
    assert np.all(np.abs(arr) <= 2.0)
    signs8 = {(np.sign(u), np.sign(a), np.sign(d)) for u, a, d in [_key(kw) for _, kw in OCTANT8_PLACEMENTS]}
    assert len(signs8) == 8
    for prior in (TRAIN_AXIAL_2MM, SEALED_HELD_OUT_BALL180, SEALED_HELD_OUT_BALL183, SEALED_HELD_OUT_12_BALL191):
        assert set(pts).isdisjoint({_key(kw) for _, kw in prior})
    assert CUBE32_SHA256 == "982bc4d2b6fd92e477a9a1c4db808a37726464acb1bc9244a03734a56fe6c978"


def test_portable_specs_and_stale_geometry_or_changed_tuple_guards():
    rig = rigs.load("slim")
    w_spec, w_fp = default_winner_spec()
    v2_spec, v2_fp = default_v2_spec()
    archived, archive_fp = archived_winner_spec()
    assert archive_fp == TILT18_EP100_SHA256
    for old in (archived, archived_v2_spec()[0]):
        with pytest.raises(ValueError, match="stale geometry_id"):
            validate_candidate_provenance(rig, old, archive_fp, expected_is_oblique_fp=False)
    assert len(v2_fp) == 64 and w_fp != v2_fp
    assert v2_spec.trial == w_spec.trial and v2_spec.tilt_x_deg == 0
    assert validate_candidate_provenance(rig, v2_spec, v2_fp)["geometry_matches_live"]

    horizontal_fp = candidate_fingerprint_with_lead(v2_spec.trial, v2_spec.th_lead)
    validate_candidate_provenance(rig, v2_spec, horizontal_fp, expected_is_oblique_fp=False)
    with pytest.raises(ValueError, match="changed tuple"):
        validate_candidate_provenance(rig, replace(v2_spec, th_lead=-.180001), horizontal_fp,
                                      expected_is_oblique_fp=False)

    # Matching provenance passes
    prov = validate_candidate_provenance(
        rig, w_spec, w_fp,
        manifest_sha256="a" * 64, source_manifest_sha256="a" * 64,
    )
    assert prov["geometry_matches_live"] is True and prov["manifest_matches_candidate_source"] is True

    # Changed tuple (e.g. altered tilt_x_deg) MUST fail
    changed = replace(w_spec, tilt_x_deg=14.0)
    with pytest.raises(ValueError, match="changed tuple"):
        validate_candidate_provenance(rig, changed, w_fp)

    # Stale geometry_id (e.g. C/skeleton change) MUST fail and force retest
    stale = replace(w_spec, trial=replace(w_spec.trial, geometry_id="0" * 64))
    with pytest.raises(ValueError, match="stale geometry_id"):
        validate_candidate_provenance(rig, stale, w_fp, expected_is_oblique_fp=False)

    # Cross-manifest mismatch MUST fail unless allow_cross_manifest=True
    with pytest.raises(ValueError, match="Plate manifest changed"):
        validate_candidate_provenance(
            rig, w_spec, w_fp, manifest_sha256="b" * 64, source_manifest_sha256="a" * 64,
        )
    cross = validate_candidate_provenance(
        rig, w_spec, w_fp, manifest_sha256="b" * 64, source_manifest_sha256="a" * 64, allow_cross_manifest=True,
    )
    assert cross["manifest_matches_candidate_source"] is False


def test_paired_cube32_summary_prevents_cherry_picking_and_mismatches():
    def _row(case, clean, lift=True, cmc=58.7):
        return dict(
            case=case, clean_whole_pickup_full_soft=clean, mere_lift_40mm=lift,
            fixture_hits=0, max_actual_thumb_cmc_deg=cmc,
        )

    w_rows = [_row(c, i < 28, lift=(i < 30)) for i, (c, _) in enumerate(CUBE32_PLACEMENTS)]
    v_rows = [_row(c, i < 12, lift=(i < 19)) for i, (c, _) in enumerate(CUBE32_PLACEMENTS)]
    cmp = summarize_paired_cube32(w_rows, v_rows)
    assert cmp["winner_soft_clean"] == 28 and cmp["v2_soft_clean"] == 12
    assert cmp["paired_new_clean_old_fail_count"] == 16 and cmp["paired_old_clean_new_fail_count"] == 0
    assert cmp["winner_threshold_fail"] == 2 and cmp["winner_dropped_fail"] == 2

    # Dropping a failure (cherry-picking) or reordering cases MUST raise ValueError
    with pytest.raises(ValueError, match="cherry-picking/dropping forbidden"):
        summarize_paired_cube32(w_rows[:-1], v_rows[:-1])
    with pytest.raises(ValueError, match="cherry-picking/dropping forbidden"):
        summarize_paired_cube32(list(reversed(w_rows)), v_rows)


def test_proxy_power_loss_and_unpowered_audit():
    rig = rigs.load("slim")
    inert = inertia.resolve(rig, None)
    w_spec, _ = default_winner_spec()

    a_free = audit_cmc_power_loss(rig, inert, w_spec, cad=None, mode="actuators_free_t0", t_power_loss=None)
    assert a_free["planning_guard_deg"] == CMC_RESERVE_MAX_DEG == 60.0
    assert a_free["physical_model_limit_deg"] == PHYSICAL_CMC_LIMIT_DEG == 65.0
    assert a_free["exceeds_60deg_planning_guard"] is True
    assert a_free["ball_dropped_after_cut"] is True

    a_hold = audit_cmc_power_loss(rig, inert, w_spec, cad=None, mode="power_loss_mid_hold_3.0s", t_power_loss=3.0)
    assert a_hold["pre_loss_max_cmc_deg"] <= CMC_RESERVE_MAX_DEG
    assert a_hold["ball_dropped_after_cut"] is True


def test_non_release_and_no_hardcoded_interim_paths():
    pkg_dir = Path(__file__).resolve().parent
    for py in sorted(pkg_dir.glob("*.py")):
        if py.name == Path(__file__).name:
            continue
        txt = py.read_text()
        for banned in ("preplate179", "base189", "master58", "/Users/", "publishable=True", "publishable: True"):
            assert banned not in txt, f"Disallowed token {banned!r} found in {py.name}"
