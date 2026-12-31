"""Unit tests for open-sided floating PTFE bridge vs 5.5 mm flattened tube study."""
from __future__ import annotations

import math
import unittest

import numpy as np

from verification.wire_guide.bridge.bridge_study import (
    evaluate_sweep,
    flattened_tube_aperture,
    round_id_for_actual_w_out,
)


class TestBridgeStudy(unittest.TestCase):
    def test_flattened_tube_aperture_exact_math(self):
        # 5.50 mm mathematical lay-flat (D_i = 5.50 * 2 / pi = 3.501 mm) at H_o = 0.77 mm (H_i = 0.67 mm)
        d_i = 5.50 / (math.pi / 2.0)
        ap = flattened_tube_aperture(d_i, wall_mm=0.05, target_outer_thick_mm=0.77)
        expected_loss = (math.pi / 2.0 - 1.0) * 0.67
        self.assertAlmostEqual(ap["width_loss_vs_layflat_mm"], expected_loss, places=3)
        self.assertAlmostEqual(ap["actual_w_in_mm"], 5.50 - expected_loss, places=3)
        self.assertLess(ap["usable_w_full_height_mm"], ap["actual_w_in_mm"])
        self.assertLess(ap["actual_w_in_mm"], ap["math_layflat_in_mm"])

        # Inverse formula round-trip for actual 5.50 mm outer width (5.40 mm inner)
        d_req = round_id_for_actual_w_out(5.50, wall_mm=0.05, target_outer_thick_mm=0.77)
        ap_req = flattened_tube_aperture(d_req, wall_mm=0.05, target_outer_thick_mm=0.77)
        self.assertAlmostEqual(ap_req["actual_w_out_mm"], 5.50, places=3)
        self.assertGreater(ap_req["math_layflat_in_mm"], 5.75)

    def test_side_escape_negative_control(self):
        # Narrow 4.50 mm open bridge MUST detect side escape on 0 deg ribbon fan-out
        _, res = evaluate_sweep(
            "middle_mcp", (0.0,), np.zeros(4),
            guide_mode="open_bridge", w_bridge_mm=4.50, w_end_mm=4.50,
            d_slack_mm=0.4, anchor_dx_mm=-0.08, tilt_x_deg=-3.0,
        )
        self.assertTrue(res["0"]["side_escape_detected"])
        self.assertLess(res["0"]["min_side_margin_mm"], 0.0)
        self.assertFalse(res["0"]["passes_all"])

    def test_open_bridge_beats_baseline_550_tube_on_drag_and_bend(self):
        trim = 0.10 * np.array([1.0, -1.0, 1.0, -1.0])
        _, base = evaluate_sweep(
            "middle_mcp", (0.0, 95.0), trim,
            guide_mode="closed_tube", w_in_mm=5.40,
            d_slack_mm=0.0, anchor_dx_mm=0.0, tilt_x_deg=0.0,
        )
        _, bridge = evaluate_sweep(
            "middle_mcp", (0.0, 95.0), trim,
            guide_mode="open_bridge", w_bridge_mm=7.60, w_end_mm=5.20,
            d_slack_mm=0.8, anchor_dx_mm=-0.08, tilt_x_deg=-3.0,
        )
        # Bridge must not escape or cross over, must beat baseline on 0 deg drag and min_R, and 95 deg cheek gap
        self.assertFalse(bridge["0"]["side_escape_detected"])
        self.assertFalse(bridge["95"]["side_escape_detected"])
        self.assertFalse(bridge["0"]["crossover_detected"])
        self.assertFalse(bridge["95"]["crossover_detected"])
        self.assertLess(
            bridge["0"]["friction_bounds"]["mu_0.15"]["drag_over_bend_scale"],
            base["0"]["friction_bounds"]["mu_0.15"]["drag_over_bend_scale"],
        )
        self.assertGreater(bridge["0"]["min_R_mm"], base["0"]["min_R_mm"])
        self.assertGreater(bridge["95"]["eff_cheek_gap_mm"], base["95"]["eff_cheek_gap_mm"])


if __name__ == "__main__":
    unittest.main()
