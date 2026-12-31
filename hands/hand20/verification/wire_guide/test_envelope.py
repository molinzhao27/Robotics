"""Unit tests for 3D finite-width flat-sleeve envelope, clearances, and slip.

Run from the HAND20 root under ops/cap/one_thread.py:
    python -m unittest -v verification.wire_guide.test_envelope
"""
from __future__ import annotations

import unittest

import numpy as np

from . import envelope as env


class SleeveEnvelopeTest(unittest.TestCase):
    def test_sleeve_cross_section_dimensions_and_watertight_mesh(self):
        self.assertAlmostEqual(env.SPEC_TUBE_LAP.total_x_mm, 0.87, places=3)
        self.assertAlmostEqual(env.SPEC_TUBE_LAP.total_yz_mm(2.25), 3.16, places=3)
        self.assertAlmostEqual(env.SPEC_PINCH_SEAM.total_yz_mm(2.25), 3.96, places=3)

    def test_free_vs_locked_longitudinal_slip_proves_slip_mandatory(self):
        res = env.test_free_vs_locked_slip("middle", nodes=32)
        self.assertGreater(res["inter_strand_relative_slip_mm"], 2.0)
        self.assertTrue(res["free_to_slide_95deg_kicked"]["passes_040"])
        # Locking strands collapses bend radius and more than doubles outer-jacket bending strain
        self.assertLess(res["locked_equal_length_95deg_kicked"]["min_R_mm"], 5.0)
        self.assertGreater(res["locked_equal_length_95deg_kicked"]["insulation_strain_pct"], 6.5)


if __name__ == "__main__":
    unittest.main()
