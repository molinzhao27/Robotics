"""Independent CAD, <=0.10 mm Option C silhouette fidelity, watertight STL & 1:1 PDF template tests."""
from __future__ import annotations

import sys
from pathlib import Path

HAND20 = Path(__file__).resolve().parents[2]
if str(HAND20) not in sys.path:
    sys.path.insert(0, str(HAND20))

from qualification.profile_sample.option_c_build import SPEC, build_option_c_kit  # noqa: E402
from qualification.profile_sample.option_c_render import render_option_c_template  # noqa: E402
from qualification.profile_sample.option_c_verify import verify_option_c_kit  # noqa: E402


def test_option_c_spec_invariants() -> None:
    assert SPEC["status"] == "passive_look_sample_only"
    assert "PASSIVE LOOK SAMPLE" in SPEC["sample_label"]
    assert SPEC["nozzle_mm"] == 0.40
    assert SPEC["gauge_radial_clearance_mm"] == 0.20
    assert SPEC["plate_gap_mm"] >= 8.0


def test_option_c_1to1_pdf_and_png_scale(tmp_path: Path) -> None:
    """Verify exported PDF vector coordinates (pt->mm) and rendered 200-DPI PNG match true 1:1."""
    rep = render_option_c_template(tmp_path, template_out_dir=tmp_path, dpi=200)
    failed = {k: v for k, v in rep["checks"].items() if not v["passed"]}
    assert rep["all_passed"], f"1:1 scale verification failed: {failed}"
    assert abs(rep["checks"]["pdf_1to1_side_L3"]["delta_mm"]) <= 0.05
    assert abs(rep["checks"]["pdf_1to1_tick_10_to_20"]["delta_mm"]) <= 0.05
    assert abs(rep["checks"]["pdf_1to1_plan_width"]["delta_mm"]) <= 0.05
    assert abs(rep["checks"]["pdf_50mm_hbar"]["delta_mm"]) <= 0.05
    assert abs(rep["checks"]["pdf_50mm_vbar"]["delta_mm"]) <= 0.05


def test_option_c_build_and_verify(tmp_path: Path) -> None:
    summary = build_option_c_kit(tmp_path)
    for name in ("option_c_tip_positive", "option_c_medial_gauge", "option_c_plan_gauge", "option_c_plate"):
        assert summary["parts"][name]["brep_valid"] is True
        assert (tmp_path / f"{name}.step").is_file()
        assert (tmp_path / f"{name}.stl").is_file()

    rep = verify_option_c_kit(tmp_path)
    failed = {k: v for k, v in rep["checks"].items() if not v["passed"]}
    assert rep["all_passed"], f"Option C profile sample verification failed: {failed}"
    pf = rep["profile_fidelity_mm"]
    assert pf["L3_err_mm"] <= 0.10
    assert pf["max_width_err_mm"] <= 0.10
    assert pf["dorsal_max_err_mm"] <= 0.10
    assert pf["palmar_max_err_mm"] <= 0.10
    assert pf["plan_hw_max_err_mm"] <= 0.10
