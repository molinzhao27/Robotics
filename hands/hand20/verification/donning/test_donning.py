"""Unit and rejection-case tests for hand20/verification/donning/audit.py."""
from __future__ import annotations

import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

import audit as DA


def test_rounded_rect_perimeter_exact():
    # 55 x 24 R7 bead inner opening
    got = DA.rounded_rect_perimeter(55.0, 24.0, 7.0)
    expected = 2 * (55.0 - 14.0) + 2 * (24.0 - 14.0) + 2 * math.pi * 7.0
    assert abs(got - expected) < 1e-9
    assert abs(got - 145.98229715) < 1e-4


def test_powered_vs_passive_diff_flagged():
    specs = DA.cuff_and_interface_specs()
    assert specs["powered_vs_passive_diff"]["differs"] is True
    assert specs["sections"]["cuff_tongue_bead_inner"]["w_mm"] == 55.0
    assert specs["sections"]["powered_palm_arm_face_y_neg25"]["perimeter_mm"] > specs["sections"]["cuff_tongue_bead_inner"]["perimeter_mm"]


def test_closed_stiff_ring_over_palm_is_rejected():
    specs = DA.cuff_and_interface_specs()
    # Representative realistic palm peaks (93 mm no-thumb, 118 mm with thumb)
    palm_no_thumb = {"peak_perimeter": {"y_mm": 64.0, "width_x_mm": 93.0, "depth_z_mm": 24.0, "perimeter_mm": 225.0}}
    palm_full = {"peak_perimeter": {"y_mm": 64.0, "width_x_mm": 118.0, "depth_z_mm": 35.0, "perimeter_mm": 270.0}}
    arch = DA.evaluate_architectures(specs["sections"], palm_full, palm_no_thumb)
    assert arch["REJECT_closed_stiff_cuff_over_palm_plus_y"]["verdict"] == "REJECT"
    assert arch["REJECT_closed_stiff_cuff_over_palm_plus_y"]["rigid_width_deficit_no_thumb_mm"] > 35.0
    assert arch["REJECT_closed_stiff_cuff_over_palm_plus_y"]["implied_hoop_stretch_no_thumb_pct"] > 50.0
    assert arch["REJECT_closed_cuff_slip_from_wrist_minus_y"]["verdict"] == "REJECT"
    assert arch["RECOMMENDED_split_or_openable_cuff_at_existing_palm_groove"]["verdict"] == "FEASIBLE_NONINVASIVE"
    assert arch["RECOMMENDED_split_or_openable_cuff_at_existing_palm_groove"]["requires_wrist_disconnect"] is False
