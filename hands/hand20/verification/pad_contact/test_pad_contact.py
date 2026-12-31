"""Unit and integration tests for verification.pad_contact."""

from __future__ import annotations

import os
from pathlib import Path

import pytest

from verification.pad_contact.study import (
    analyze_digit,
    run_control_shapes,
    run_mesh_convergence,
)


def test_analytical_control_shapes():
    """Verify ray-stack, hidden-core seating gap, nail onset, and platen slice area against exact math."""
    res = run_control_shapes()
    assert res["passed"] is True, res
    assert res["hollow_sphere_wall_mm"]["err_mm"] < 0.05
    assert res["hidden_core_seating_gap_mm"]["err_mm"] < 0.05
    assert res["nail_onset_tip_mm"]["err_mm"] < 0.05
    assert res["platen_area_at_0_5mm"]["rel_err"] < 0.03


def test_master58_middle_and_thumb_geometry_and_convergence():
    export_dir = os.environ.get("HAND20_MECHANICAL_EXPORT")
    if not export_dir:
        pytest.skip("Set HAND20_MECHANICAL_EXPORT to run real STL study tests")
    exp = Path(export_dir)

    conv = run_mesh_convergence(exp, digits=("middle", "thumb"))
    for d in ("middle", "thumb"):
        assert conv[d]["converged"] is True, conv[d]

    mid = analyze_digit(exp, "middle")
    thb = analyze_digit(exp, "thumb")
    assert mid["soft_pad_watertight"] is True
    assert thb["soft_pad_watertight"] is True

    # Middle palmar pad-first must find real soft wall + rigid backing (not mistaken for open space)
    mid_palmar = mid["locations"]["palmar_pad_first"]
    assert mid_palmar["crest_stack"]["soft_wall_mm"] > 1.0
    assert mid_palmar["crest_stack"]["substrate_part"] is not None

    # Global metal vs distal pad distinction: on middle +X, proximal DIP metal root overhangs pad
    mid_pos_x = mid["locations"]["lateral_pinch_ulnar_pos_x"]
    assert mid_pos_x["rigid_onset_mm"]["metal_structure_global"]["delta_mm"] < 0.0

    # Thumb tip edge: verify shell/nail overhang is explicitly detected (negative onset)
    thb_tip = thb["locations"]["tip_edge"]
    assert thb_tip["rigid_onset_mm"]["backing_core"]["delta_mm"] < 0.0
    assert thb_tip["rigid_onset_mm"]["nail_rim"]["delta_mm"] < 0.0
