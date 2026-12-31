"""Reproducible CAD, STEP readback, section, and watertight STL tests for profile_sample.

Run from hands/hand20:
    HAND20_APPROVED_CURVES=/path/to/approved_curves.json \
        pytest -q qualification/profile_sample/test_profile_sample.py
"""
from __future__ import annotations

import os
import sys
from pathlib import Path

import pytest

HAND20 = Path(__file__).resolve().parents[2]
if str(HAND20) not in sys.path:
    sys.path.insert(0, str(HAND20))

from qualification.profile_sample.build import SPEC, build_all, resolve_reference_path  # noqa: E402
from qualification.profile_sample.verify import verify_all  # noqa: E402


def _get_ref_or_skip() -> Path:
    try:
        return resolve_reference_path(os.environ.get("HAND20_APPROVED_CURVES"))
    except FileNotFoundError as exc:
        pytest.skip(str(exc))


def test_spec_invariants() -> None:
    assert SPEC["nozzle_mm"] == 0.40
    assert SPEC["layer_height_range_mm"] == [0.12, 0.16]
    assert SPEC["gauge_radial_clearance_mm"] == 0.20
    assert SPEC["calibration_tab_mm"] == [20.0, 10.0]
    assert SPEC["plate_gap_mm"] >= 8.0


def test_build_and_independent_verification(tmp_path: Path) -> None:
    ref_path = _get_ref_or_skip()
    summary = build_all(ref_path, tmp_path)
    for name in ("tip_positive", "medial_silhouette_gauge", "plan_silhouette_gauge", "plate"):
        assert summary["parts"][name]["brep_valid"] is True
        assert (tmp_path / f"{name}.step").is_file()
        assert (tmp_path / f"{name}.stl").is_file()

    report = verify_all(ref_path, tmp_path)
    failed = {k: v for k, v in report["checks"].items() if not v["passed"]}
    assert report["all_passed"], f"Verification checks failed: {failed}"
