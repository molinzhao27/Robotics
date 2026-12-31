"""Unit tests for wire_qc.py (mismatch failure, non-monotonicity, warm-start, negative controls).

Run from the HAND20 root under ops/cap/one_thread.py:
    python -m unittest -v verification.wire_margin.test_wire_qc
"""
from __future__ import annotations

import unittest

import numpy as np

from slim.wiring import routes
from . import wire_qc


class WireQCTest(unittest.TestCase):
    def test_span_definitions_and_progressive_skew(self):
        s = wire_qc.span_definitions("middle_mcp")
        self.assertEqual(len(s["free_span_mm"]), 4)
        self.assertTrue(all(d > 0.8 for d in s["progressive_strand_step_mm"]))
        for f, t in zip(s["free_span_mm"], s["total_cut_wire_mm"]):
            self.assertAlmostEqual(t - f, 2.0 * (routes.CLAMP + routes.LAND), places=3)

    def test_alt_0p10_fails_running_gap_under_physical_cheek(self):
        orig = routes.BONE_X
        routes.BONE_X = wire_qc.CHEEK_X
        try:
            trim = 0.10 * np.array([1.0, -1.0, 1.0, -1.0])
            res = routes.solve("middle_mcp", nodes=32, step=10.0, trim=trim)
            s80 = wire_qc.summarize(res, wire_qc.Q_BENCH_CAP)
            self.assertFalse(s80["passes_040"])
            self.assertLess(s80["min_gap_mm"], 0.25)
        finally:
            routes.BONE_X = orig

    def test_warm_start_forward_curl_exposes_bistable_buckling_at_nominal(self):
        fwd = wire_qc.solve_directed("middle_mcp", np.zeros(4), np.linspace(-5.0, 80.0, 18), nodes=32)
        s80 = wire_qc.summarize(fwd, wire_qc.Q_BENCH_CAP)
        self.assertFalse(s80["passes_040"])
        self.assertLess(s80["min_gap_mm"], 0.10)

    def test_negative_controls_fail_as_expected(self):
        orig = routes.BONE_X
        routes.BONE_X = wire_qc.CHEEK_X
        try:
            # Control 1: large alternating mismatch +-0.50 mm in 0..80
            r1 = routes.solve("middle_mcp", nodes=32, step=10.0, trim=0.50 * np.array([1.0, -1.0, 1.0, -1.0]))
            self.assertFalse(wire_qc.summarize(r1, wire_qc.Q_BENCH_CAP)["passes_040"])
            # Control 2: nominal at 95 deg
            r2 = routes.solve("middle_mcp", nodes=32, step=10.0, trim=0.0)
            self.assertFalse(wire_qc.summarize(r2, 95.0)["passes_040"])
        finally:
            routes.BONE_X = orig


if __name__ == "__main__":
    unittest.main()
