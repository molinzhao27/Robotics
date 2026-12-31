"""Independent fit, genus-0 continuous seat, void-wall, and FCL tests for seated_tip (4 p58 fingers)."""
from __future__ import annotations

from pathlib import Path

import pytest

from build import FINGER_DIGITS, SPEC, build_all, build_digit, part_names_for_digit
from manifest import write_manifest
from slim.mechanical_digits import lengths as _live_lengths
from verify import verify_all, verify_digit

_IS_OPTION_C = float(_live_lengths("middle")[2]) > 27.0


def test_spec_invariants() -> None:
    assert SPEC["kit_id"] == "hand20_slim_s02_seated_mold_110"
    assert SPEC["era"] == "historical_pre_c_p58_26p187mm"
    assert SPEC["superseded_for_option_c_by"] == "qualification/production_tip/"
    assert SPEC["status"] == "unvalidated_passive_process_demo"
    assert SPEC["nozzle_mm"] == 0.40
    assert SPEC["seat_floor_min_mm"] >= 0.40
    assert SPEC["required_min_floor_mm"] >= 0.50
    assert SPEC["plate_gap_mm"] >= 8.0
    assert tuple(SPEC["supported_digits"]) == FINGER_DIGITS
    assert "thumb" not in FINGER_DIGITS


def test_historical_pre_c_fails_closed_on_option_c(tmp_path: Path) -> None:
    if not _IS_OPTION_C:
        pytest.skip("Only applies when live slim.mechanical_digits is Option C")
    with pytest.raises(RuntimeError, match="qualification/production_tip/"):
        build_digit("middle", tmp_path)


def test_part_names_for_digit() -> None:
    mid = part_names_for_digit("middle")
    assert mid["mandrel"] == "tip44_crescent_mandrel"
    assert mid["nail"] == "nail_middle_on_edge"
    lit = part_names_for_digit("little")
    assert lit["mandrel"] == "little_crescent_mandrel"
    assert lit["nail"] == "nail_little_on_edge"
    with pytest.raises(ValueError):
        part_names_for_digit("thumb")


@pytest.mark.skipif(_IS_OPTION_C, reason="Historical pre-C 26.187 mm specimen tooling; live Option-C E2E is in qualification/production_tip/")
def test_build_and_verify_seated_mold(tmp_path: Path) -> None:
    """Preserved middle-finger end-to-end build + verify regression."""
    summary = build_all(tmp_path)
    for name in (
        "tip44_crescent_mandrel",
        "seated_mold_half_pos",
        "seated_mold_half_neg",
        "nail_middle_on_edge",
        "plate",
        "seated_sleeve_nominal_ref",
    ):
        assert summary["parts"][name]["brep_valid"] is True
        assert (tmp_path / f"{name}.step").is_file()
        assert (tmp_path / f"{name}.stl").is_file()

    report = verify_all(tmp_path, run_5digit_sweep=False)
    failed = {k: v for k, v in report["checks"].items() if not v["passed"]}
    assert report["all_passed"], f"Verification failed: {failed}"
    assert report["cast_wall_3d"]["cast_sleeve_genus"] == 0
    assert report["cast_wall_3d"]["under_nail_cast_in_place_min_mm"] >= 0.50
    assert report["cast_wall_3d"]["proximal_cuticle_bridge_mm"] >= 1.00
    assert report["elastomer_volume_estimate"]["seated_sleeve_net_ml"] > 0.5


@pytest.mark.skipif(_IS_OPTION_C, reason="Historical pre-C 26.187 mm specimen tooling; live Option-C E2E is in qualification/production_tip/")
def test_build_and_verify_little_digit_parameterization(tmp_path: Path) -> None:
    """Verify live parameterization on little (little42 collar + z_skirt=4.20 + lean=-0.45)."""
    summary = build_digit("little", tmp_path)
    names = part_names_for_digit("little")
    for nm in names.values():
        assert summary["parts"][nm]["brep_valid"] is True
        assert (tmp_path / f"{nm}.step").is_file()
        assert (tmp_path / f"{nm}.stl").is_file()

    report = verify_digit("little", tmp_path, run_5digit_sweep=False)
    failed = {k: v for k, v in report["checks"].items() if not v["passed"]}
    assert report["all_passed"], f"Little verification failed: {failed}"
    assert report["cast_wall_3d"]["cast_sleeve_genus"] == 0
    assert report["cast_wall_3d"]["under_nail_cast_in_place_min_mm"] >= 0.50
    assert report["cast_wall_3d"]["side_pull_sign_review"]["mold_pos_pull_dir"] == "+X"
    m = write_manifest(tmp_path, digit="little", stage_status="pytest_fixture")
    assert m["verification_all_passed"] is True
    assert m["parts"][names["mandrel"]]["stl_sha256"] == summary["parts"][names["mandrel"]]["stl"]["sha256"]
