"""Unit and CAD verification tests for qualification/thumb_stencil."""
from __future__ import annotations

from pathlib import Path

import cadquery as cq
import numpy as np
import trimesh

from qualification.thumb_stencil.jig import (
    PEG_CENTERS_XY,
    SCREW_CENTERS_XY,
    build_cradle,
    build_pin_bridge,
    export_package,
    tolerance_stackup_report,
    write_mask_svg,
)
from slim.tipshape import thumb_core_form


def _to_trimesh(shape: cq.Shape) -> trimesh.Trimesh:
    v, f = shape.tessellate(0.01, 0.15)
    return trimesh.Trimesh(np.array([p.toTuple() for p in v], dtype=float), np.array(f, dtype=int))


def test_cradle_and_pin_bridge_watertight_and_support_free(tmp_path: Path) -> None:
    rep = export_package(tmp_path, pearl_export_dir=None)
    for key in ("thumb_stencil_cradle_bed", "thumb_stencil_pin_bridge_bed"):
        p = rep["parts"][key]
        si = p["surface_integrity"]
        assert si["watertight"] is True
        assert si["winding_consistent"] is True
        assert si["islands"] == 1
        assert si["exact_crossings"] == 0
        assert si["folds"] == 0
        assert p["bed_metrics"]["bed_contact_mm2"] > 20.0
    assert rep["parts"]["thumb_stencil_pin_bridge_bed"]["bed_metrics"]["overhang_gt50deg_mm2"] < 1.0
    assert (tmp_path / "thumb_stencil_cradle.step").exists()
    assert (tmp_path / "thumb_stencil_pin_bridge.step").exists()
    assert (tmp_path / "thumb_stencil_mask_1to1.svg").exists()
    assert (tmp_path / "thumb_stencil_mask_1to1.dxf").exists()
    assert (tmp_path / "thumb_stencil_mask_1to1.pdf").exists()


def test_cradle_clears_thumb_pad_and_has_open_window() -> None:
    m_cradle = _to_trimesh(build_cradle())
    # Skirt must stay strictly above thumb_ip_pad Z_max = 3.20 mm
    assert float(m_cradle.bounds[0, 2]) >= 3.39
    # Index pegs must sit at Z > 7.0 mm
    assert float(m_cradle.bounds[1, 2]) >= 7.15
    # Verify both M2x5 screw centers are completely unobstructed through the top window
    for sx, sy in SCREW_CENTERS_XY:
        inter = trimesh.ray.ray_triangle.RayMeshIntersector(m_cradle)
        locs, _, _ = inter.intersects_location(
            np.array([[sx, sy, 0.0]]), np.array([[0.0, 0.0, 1.0]]), multiple_hits=True
        )
        assert len(locs) == 0, f"Cradle obstructed screw center ({sx}, {sy})"


def test_pin_bridge_engages_counterbores_and_clears_pegs() -> None:
    m_bridge = _to_trimesh(build_pin_bridge())
    # Pins extend down to Z = 2.75 mm (< roof Z = 4.02 mm, > counterbore floor Z = 2.60 mm)
    assert 2.70 <= float(m_bridge.bounds[0, 2]) <= 2.80
    # Peg index bores at PEG_CENTERS_XY must be open through the bridge bar
    for px, py in PEG_CENTERS_XY:
        inter = trimesh.ray.ray_triangle.RayMeshIntersector(m_bridge)
        locs, _, _ = inter.intersects_location(
            np.array([[px, py, 0.0]]), np.array([[0.0, 0.0, 1.0]]), multiple_hits=True
        )
        assert len(locs) == 0, f"Pin bridge peg bore blocked at ({px}, {py})"


def test_honest_tolerance_stackup_does_not_falsely_claim_pass() -> None:
    ts = tolerance_stackup_report()
    assert ts["uncalibrated_fdm_cradle_plus_mask"]["meets_2d_criterion_uncalibrated"] is False
    assert "HOLD" in ts["status"]
    assert ts["reconciled_peg_to_distal_distances_mm"]["peg_to_flat_inner_window_wall_y21p75_mm"] == 4.75
    assert ts["reconciled_peg_to_distal_distances_mm"]["peg_to_flat_outer_distal_wall_y25p40_mm"] == 8.40


def test_mask_svg_contains_calibration_and_strips(tmp_path: Path) -> None:
    import qualification.thumb_stencil.jig as jig_mod

    doc = jig_mod.__doc__ or ""
    assert "8.60 x 0.85" in doc and "5.20 x 0.55" in doc
    assert "8.60 x 1.05" not in doc and "6.00 x 0.75" not in doc

    svg_p = tmp_path / "mask.svg"
    write_mask_svg(svg_p)
    txt = svg_p.read_text()
    assert "100% SCALE" in txt
    assert "100.00 mm X Fiducial" in txt
    assert "50.00 mm Y Fiducial" in txt
    assert "8.60x0.85" in txt
    assert "5.20x0.55" in txt
    assert "8.60x1.05" not in txt
    assert "6.00x0.75" not in txt
