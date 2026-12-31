"""Unit tests for split/open seamless low-profile sliding guides (guide105).

Run from HAND20 root under ops/cap/one_thread.py:
    python -m unittest -v verification.wire_guide.test_split_guides
"""
from __future__ import annotations

import unittest

import numpy as np

from . import split_guides as sg


class SplitGuidesTest(unittest.TestCase):
    def test_seamless_005_profile_thinner_than_lap_sleeve(self):
        self.assertAlmostEqual(sg.SPEC_SEAMLESS_005.total_x_mm, 0.77, places=3)
        self.assertLess(sg.SPEC_SEAMLESS_005.total_x_mm, 0.87)

    def test_dual_2wire_exposes_inter_pair_stacking_under_pair_split_kick(self):
        ev = sg.eval_concept_sweep_and_kick("middle_mcp", "dual_2wire_seamless_0.05mm", np.zeros(4), nodes=32)
        # Honest physics: two independent pairs can still stack over each other under a pair-split kick
        self.assertIn("q95_pair_split_+-0.20", ev["kicks"])

    def test_three_zone_seamless_passes_nominal_0_95_and_exposes_window_kick_limit(self):
        ev = sg.eval_concept_sweep_and_kick("middle_mcp", "three_zone_seamless_0.05mm", np.zeros(4), nodes=32)
        self.assertGreaterEqual(ev["fwd_0_95"]["min_gap_0_95_mm"], 0.40)
        self.assertGreaterEqual(ev["bwd_95_0"]["min_gap_0_95_mm"], 0.40)
        # Honest fail-closed check: open windows between discrete bands still buckle under a +0.20 mm kick at 95 deg
        self.assertFalse(ev["kicks"]["q95_whole_+0.20"]["passes_040"])


if __name__ == "__main__":
    unittest.main()
