"""Unit tests for lateral-lumen confinement & friction-bound study (lumen133).

Run from HAND20 root under ops/cap/one_thread.py:
    python -m unittest -v verification.wire_guide.lumen.test_lumen
"""
from __future__ import annotations

import unittest

import numpy as np

from . import lumen_study as ls


class LumenConfinementTest(unittest.TestCase):
    def test_impossible_thin_negative_control_jams_and_overlaps(self):
        _, res = ls.evaluate_lumen_case("middle_mcp", 80.0, np.zeros(4), w_in_mm=2.20, wall_mm=0.05, kick_amp=0.20)
        self.assertFalse(res["passes_geometry_and_no_jam"])
        self.assertLess(res["min_wire_wire_gap_mm"], -0.10)
        self.assertGreater(res["sum_f_lat_EI_mm2"], 100.0)
        self.assertLess(res["min_R_mm"], 2.0)

    def test_no_sleeve_control_fails_cheek_gap_at_95(self):
        _, res = ls.evaluate_lumen_case("middle_mcp", 95.0, np.zeros(4), w_in_mm=None, wall_mm=0.0, kick_amp=0.20)
        self.assertFalse(res["passes_geometry_and_no_jam"])
        self.assertLess(res["eff_cheek_gap_mm"], 0.20)

    def test_narrow_3p5mm_tube_pinches_and_fails_at_95(self):
        _, res = ls.evaluate_lumen_case("middle_mcp", 95.0, np.zeros(4), w_in_mm=3.40, wall_mm=0.05, kick_amp=0.20)
        self.assertFalse(res["passes_geometry_and_no_jam"])
        self.assertGreater(res["sum_f_lat_EI_mm2"], 0.05)

    def test_wider_5p5mm_tube_passes_95_nominal_with_zero_lateral_pinch(self):
        _, res = ls.evaluate_lumen_case("middle_mcp", 95.0, np.zeros(4), w_in_mm=5.40, wall_mm=0.05, kick_amp=0.20)
        self.assertTrue(res["passes_geometry_and_no_jam"])
        self.assertGreaterEqual(res["eff_cheek_gap_mm"], 0.40)
        self.assertEqual(res["sum_f_lat_EI_mm2"], 0.0)


if __name__ == "__main__":
    unittest.main()
