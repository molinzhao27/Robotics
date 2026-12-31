"""Reproducible CAD, STEP/STL readback, void-wall regression, 3D gap, and FCL tests for tip_mold."""
from __future__ import annotations

from copy import deepcopy
from pathlib import Path
import sys

HAND20 = Path(__file__).resolve().parents[2]
if str(HAND20) not in sys.path:
    sys.path.insert(0, str(HAND20))

from qualification.tip_mold.build import SPEC, build_all  # noqa: E402
from qualification.tip_mold.verify import check_void_wall_clearance, verify_all  # noqa: E402


def test_spec_invariants() -> None:
    assert SPEC["status"] == "unvalidated_passive_process_demo"
    assert SPEC["kit_id"] == "hand20_slim_s02_tip_mold_cast57"
    assert SPEC["nozzle_mm"] == 0.40
    assert SPEC["L3_mm"] == 26.187
    assert SPEC["sleeve_y_start_mm"] == 12.30
    assert SPEC["plate_gap_mm"] >= 8.0
    assert SPEC["cone_radial_clearance_mm"] >= 0.20
    assert SPEC["cone_mouth_chamfer_mm"] >= 0.30


def test_legacy_cast49_breakout_regression_fails_as_control() -> None:
    """Negative control: legacy cast49 cone/clamp coordinates MUST fail the void-wall check."""
    legacy = deepcopy(SPEC)
    legacy["mold_z_range_mm"] = [-18.0, 17.0]
    legacy["cone_radial_clearance_mm"] = 0.15
    legacy["cone_mouth_chamfer_mm"] = 0.0
    legacy["cone_positions_yz_mm"] = [
        [6.5, 13.0],
        [6.5, -13.5],
        [30.0, 13.6],
        [29.5, -3.5],
    ]
    legacy["clamp_positions_yz_mm"] = [
        [3.0, 13.8],
        [3.0, -14.5],
        [23.5, 13.8],
        [18.5, -14.8],
    ]
    res_legacy = check_void_wall_clearance(legacy)
    assert res_legacy["passed"] is False
    assert "cone[0]_vs_clamp[0]" in res_legacy["violations"]
    assert "cone[1]_vs_clamp[1]" in res_legacy["violations"]
    assert res_legacy["violations"]["cone[0]_vs_clamp[0]"] < -0.5

    # Current revised SPEC must pass with >= 1.25 mm solid PETG wall everywhere
    res_current = check_void_wall_clearance(SPEC)
    assert res_current["passed"] is True, f"Current SPEC void-wall violations: {res_current['violations']}"
    assert res_current["worst_wall_mm"] >= 1.25


def test_build_and_verify_tip_mold(tmp_path: Path) -> None:
    summary = build_all(tmp_path)
    for name in ("tip44_mandrel", "mold_half_pos", "mold_half_neg", "plate"):
        assert summary["parts"][name]["brep_valid"] is True
        assert (tmp_path / f"{name}.step").is_file()
        assert (tmp_path / f"{name}.stl").is_file()

    report = verify_all(tmp_path)
    failed = {k: v for k, v in report["checks"].items() if not v["passed"]}
    assert report["all_passed"], f"Verification failed: {failed}"
    assert report["formation_gap_3d"]["palmar_corners"]["min_mm"] >= 0.75
    assert report["elastomer_volume_estimate"]["sleeve_net_cavity_ml"] > 0.5
