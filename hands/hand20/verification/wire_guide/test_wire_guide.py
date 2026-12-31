"""Fail-closed unit tests for floating single-layer guides in the 1.35 mm Slim MCP chase.

Run from the HAND20 root under ops/cap/one_thread.py:
    python -m unittest -v verification.wire_guide.test_wire_guide
"""
from __future__ import annotations

import unittest

import numpy as np

from . import guide_study as gs


class WireGuideTest(unittest.TestCase):
    def test_unrestrained_control_fails_kick_at_80_and_95(self):
        r80 = gs.evaluate_kick("middle_mcp", 80.0, np.zeros(4), (), 0.0, "whole_ribbon_+X", 0.20)
        r95 = gs.evaluate_kick("middle_mcp", 95.0, np.zeros(4), (), 0.0, "whole_ribbon_+X", 0.20)
        self.assertFalse(r80["passes_040"])
        self.assertFalse(r95["passes_040"])

    def test_single_keeper_fails_whole_ribbon_kick_at_80(self):
        r80 = gs.evaluate_kick("middle_mcp", 80.0, np.zeros(4), (0.50,), 0.10, "whole_ribbon_+X", 0.20)
        self.assertFalse(r80["passes_040"])

    def test_continuous_flat_sleeve_restores_nominal_and_alt_0p10_through_95(self):
        for q in (80.0, 95.0):
            for trim in (np.zeros(4), 0.10 * np.array([1.0, -1.0, 1.0, -1.0])):
                rw = gs.evaluate_kick("middle_mcp", q, trim, gs.SLEEVE_FRACS, 0.06, "whole_ribbon_+X", 0.20)
                ra = gs.evaluate_kick("middle_mcp", q, trim, gs.SLEEVE_FRACS, 0.06, "alt_wire_+-X", 0.20)
                self.assertTrue(rw["passes_040"], f"Failed whole kick at q={q}: {rw}")
                self.assertTrue(ra["passes_040"], f"Failed alt kick at q={q}: {ra}")

    def test_continuous_flat_sleeve_fails_closed_at_alt_0p20_kick(self):
        rw = gs.evaluate_kick("middle_mcp", 80.0, 0.20 * np.array([1.0, -1.0, 1.0, -1.0]),
                              gs.SLEEVE_FRACS, 0.06, "whole_ribbon_+X", 0.20)
        self.assertFalse(rw["passes_040"])


if __name__ == "__main__":
    unittest.main()
