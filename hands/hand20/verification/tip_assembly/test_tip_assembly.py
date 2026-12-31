"""Fast synthetic unit tests for verification/tip_assembly rigid-body sweeps."""

from __future__ import annotations

import cadquery as cq

from verification.tip_assembly.sweep import sweep_cuticle_tilt, sweep_linear, to_solid_mesh


def test_open_pocket_allows_rigid_dorsal_drop():
    cup = to_solid_mesh(
        "cup",
        cq.Workplane("XY").box(12, 16, 6).faces(">Z").workplane().rect(8, 12).cutBlind(-2).val(),
    )
    nail = to_solid_mesh(
        "nail",
        cq.Workplane("XY").box(7.6, 11.6, 1.5).translate((0, 0, 2.0)).val(),
    )
    res = sweep_linear(nail, [cup], (0, 0, 1), 10.0, step=0.5)
    assert res["rigid_clear"] is True
    assert res["max_overlap_mm3"] == 0.0


def test_retention_bead_blocks_rigid_axial_slip_and_reports_shortfall():
    # Core block of height 6 mm (Z in [-3, +3]) with a groove at Y in [-6, -4]
    core = to_solid_mesh(
        "core",
        cq.Workplane("XY").box(10, 14, 6).cut(
            cq.Workplane("XY").box(12, 2.5, 2.0).translate((0, -5.0, 3.0))
        ).val(),
    )
    # Cup sleeve with an inward 0.5 mm bead sitting inside the groove at Y=-5, Z=+2.5..+3.5
    bead = to_solid_mesh(
        "cup_with_bead",
        cq.Workplane("XY").box(10, 1.5, 1.0).translate((0, -5.0, 3.0)).val(),
    )
    res = sweep_linear(bead, [core], (0, 1, 0), 16.0, step=0.5)
    assert res["rigid_clear"] is False
    assert res["worst_obstacle"] == "core"
    assert res["max_overlap_mm3"] > 0.5
    assert 0.4 <= res["min_opening_bound_mm"] <= 0.6


def test_cuticle_tilt_detects_overhang_and_passes_clean_recess():
    cup = to_solid_mesh(
        "cup",
        cq.Workplane("XY").box(10, 14, 4).faces(">Z").workplane().rect(6, 10).cutBlind(-1.2).val(),
    )
    nail = to_solid_mesh(
        "nail",
        cq.Workplane("XY").box(5.6, 9.6, 1.0).translate((0, 0, 1.4)).val(),
    )
    res = sweep_cuticle_tilt(nail, cup, max_angle_deg=25.0, max_lift_mm=8.0, steps=15)
    assert res["rigid_clear"] is True
