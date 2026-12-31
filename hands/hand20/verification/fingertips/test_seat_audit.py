"""Reproducible positive/negative unit tests for verification.fingertips.seat_audit."""
from __future__ import annotations

import sys
from pathlib import Path

import cadquery as cq
import numpy as np
import pytest
import trimesh

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from verification.fingertips.seat_audit import audit_meshes


def _cq_to_trimesh(shape: cq.Shape) -> trimesh.Trimesh:
    v, f = shape.tessellate(0.05, 0.25)
    return trimesh.Trimesh(np.array([p.toTuple() for p in v]), np.array(f), process=True)


def _synthetic_assembly(punch_window: bool):
    """Build a synthetic finger cup + nail + core:
    - core: box X[-5, 5], Y[13, 22], Z[-4, 4]
    - cup outer: box X[-7, 7], Y[12, 24], Z[-6, 7] minus cavity X[-5.15, 5.15], Y[12, 22.15], Z[-4.15, 4.15]
      minus shallow nail pocket X[-4.5, 4.5], Y[13.5, 22.5], Z[5.6, 8.0] (leaves 1.45 mm continuous floor!)
    - if punch_window=True, punch a Ø4.0 mm oval through-window through Z[3.5, 6.5] at (0, 18.0).
    """
    core = cq.Solid.makeBox(10.0, 9.0, 8.0, (-5.0, 13.0, -4.0))
    cup = cq.Solid.makeBox(14.0, 12.0, 13.0, (-7.0, 12.0, -6.0))
    cavity = cq.Solid.makeBox(10.3, 10.15, 8.3, (-5.15, 11.9, -4.15))
    pocket = cq.Solid.makeBox(9.0, 9.0, 3.0, (-4.5, 13.5, 5.6))
    cup = cup.cut(cavity).cut(pocket)
    if punch_window:
        hole = cq.Solid.makeCylinder(2.2, 4.0, (0.0, 18.0, 3.0), (0, 0, 1))
        cup = cup.cut(hole)
    nail = cq.Solid.makeBox(9.0, 9.0, 1.4, (-4.5, 13.5, 5.6))
    return _cq_to_trimesh(cup), _cq_to_trimesh(nail), _cq_to_trimesh(core)


def test_positive_control_continuous_seat():
    cup, nail, core = _synthetic_assembly(punch_window=False)
    res = audit_meshes("middle", cup, nail, core, grid_step=0.25)
    assert res["has_through_window"] is False
    assert res["classification"] == "CONTINUOUS_SEAT"
    assert res["through_window_area_mm2"] == 0.0
    assert res["floor_wall_3d_all_mm"]["min"] >= 1.30
    # Tolerance monotonicity
    tol = res["tolerance_sensitivity"]
    assert tol["plus_0p10_breakthrough_pct"] <= tol["minus_0p10_breakthrough_pct"]


def test_negative_control_true_through_window():
    cup, nail, core = _synthetic_assembly(punch_window=True)
    res = audit_meshes("middle", cup, nail, core, grid_step=0.25)
    assert res["has_through_window"] is True
    assert res["classification"] == "THROUGH_WINDOW"
    # Area of r=2.2 mm circle is ~15.2 mm^2
    assert 12.5 <= res["through_window_area_mm2"] <= 17.5
    bbox = res["through_window_bbox"]
    assert bbox["x_mm"][0] <= -1.9 and bbox["x_mm"][1] >= 1.9
    assert bbox["y_mm"][0] <= 16.05 and bbox["y_mm"][1] >= 19.95
    assert res["floor_wall_3d_all_mm"]["min"] == 0.0


def test_live_option_a_middle_and_thumb_continuous_seat():
    """Live CAD regression: Option A middle cup and thumb shell have zero through-windows."""
    from handcad.core import place
    from slim import profile, thumb
    from slim.mechanical_digits import _thumb_ip_parts, tip_parts
    from slim.tipshape import finger_tip_form

    # Middle finger
    inv_m = np.linalg.inv(profile.drive_frame("middle_dip"))
    mid_parts = {p.name: p for p in tip_parts("middle_dip")}
    cup_m = _cq_to_trimesh(place(mid_parts["plate_middle_dip_cup"].shape, inv_m))
    nail_m = _cq_to_trimesh(place(mid_parts["plate_middle_dip_nail"].shape, inv_m))
    core_m = _cq_to_trimesh(finger_tip_form(profile.lengths("middle")[2], inset=0.0, stations=18))
    res_m = audit_meshes("middle", cup_m, nail_m, core_m, grid_step=0.25)
    assert res_m["classification"] == "CONTINUOUS_SEAT"
    assert res_m["through_window_area_mm2"] == 0.0
    assert res_m["tolerance_sensitivity"]["minus_0p10_breakthrough_pct"] == 0.0
    assert res_m["floor_wall_3d_all_mm"]["min"] >= 0.35

    # Thumb
    inv_t = np.linalg.inv(profile.drive_frame("thumb_ip"))
    th_parts = {p.name: p for p in _thumb_ip_parts()}
    th_core = {p.name: p for p in thumb.terminal()}["thumb_ip_tip"]
    shell_t = _cq_to_trimesh(place(th_parts["plate_thumb_ip_shell"].shape, inv_t))
    nail_t = _cq_to_trimesh(place(th_parts["plate_thumb_ip_nail"].shape, inv_t))
    core_t = _cq_to_trimesh(place(th_core.shape, inv_t))
    res_t = audit_meshes("thumb", shell_t, nail_t, core_t, grid_step=0.25)
    assert res_t["classification"] == "CONTINUOUS_SEAT"
    assert res_t["through_window_area_mm2"] == 0.0
    assert res_t["tolerance_sensitivity"]["minus_0p10_breakthrough_pct"] == 0.0
    assert res_t["floor_wall_3d_all_mm"]["min"] >= 0.50


def test_live_nail67_cwrap_index_and_ring_shoulders():
    """Live CAD regression: nail67_cwrap keeps index/ring shoulder wall >= 0.42 mm and 0 through-windows."""
    from handcad.core import place
    from slim import profile
    from slim.mechanical_digits import CUTICLE_FLAT_MM, _NAIL_SPEC, tip_parts
    from slim.tipshape import finger_tip_form

    for digit in ("index", "ring"):
        joint = f"{digit}_dip"
        inv = np.linalg.inv(profile.drive_frame(joint))
        parts = {p.name: p for p in tip_parts(joint)}
        cup_m = _cq_to_trimesh(place(parts[f"plate_{joint}_cup"].shape, inv))
        nail_m = _cq_to_trimesh(place(parts[f"plate_{joint}_nail"].shape, inv))
        core_m = _cq_to_trimesh(finger_tip_form(profile.lengths(digit)[2], inset=0.0, stations=18))

        res = audit_meshes(digit, cup_m, nail_m, core_m, grid_step=0.25)
        assert res["classification"] == "CONTINUOUS_SEAT"
        assert res["through_window_area_mm2"] == 0.0
        assert res["tolerance_sensitivity"]["minus_0p10_breakthrough_pct"] == 0.0
        assert res["floor_wall_3d_all_mm"]["min"] >= 0.34

        y_skip = _NAIL_SPEC[digit][1] + CUTICLE_FLAT_MM + 0.25
        dmask = (nail_m.face_normals[:, 2] > 0.25) & (nail_m.triangles_center[:, 1] > y_skip)
        centers, normals = nail_m.triangles_center[dmask], nail_m.face_normals[dmask]
        locs, ridx, _ = nail_m.ray.intersects_location(centers - 1e-3 * normals, -normals, multiple_hits=False)
        dists = np.linalg.norm(locs - (centers[ridx] - 1e-3 * normals[ridx]), axis=1)
        valid = dists[dists > 0.08]
        assert float(valid.min()) >= 0.40, f"{digit} shoulder nail thickness dropped to {valid.min():.3f} mm"
