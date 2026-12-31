"""Regression tests verifying virtual-wall rejection and 0-80 deg bench MCP envelope.

Run from the HAND20 root under one_thread.py:
    python -m unittest -v verification.wire_margin.test_wire_margin
"""
from __future__ import annotations

import unittest

from slim import profile as sp
from slim.wiring import routes, shapes, simulate
from . import audit


class WireMarginReleaseTest(unittest.TestCase):
    def test_virtual_wall_neg9p95_has_nonzero_reaction_and_snaps_back(self):
        orig = routes.BONE_X
        routes.BONE_X = -9.95
        try:
            res = routes.solve("middle_mcp", nodes=32, step=12.0)
            x95 = res["shapes"][95.0][0]
            stats = audit.wall_reaction_and_release("middle_mcp", 95.0, x95, res["lengths"])
            # Virtual wall is actively loaded and not physically enforced
            self.assertGreater(stats["active_wall_nodes"], 0)
            self.assertGreater(stats["wall_reaction_EI_mm2"], 0.01)
            self.assertGreater(stats["residual_no_bone_wall"], 1e-3)
            self.assertLess(stats["released_to_real_cheek_gap_mm"], audit.RUNNING_GAP_MM)
        finally:
            routes.BONE_X = orig

    def test_named_poses_and_80deg_bench_limit_stay_above_running_gap(self):
        for d in audit.FINGERS:
            jname = f"{d}_mcp"
            qmax = max(float(sp.POSES[p][jname]) for p in sp.POSES)
            self.assertLessEqual(qmax, audit.BENCH_MCP_LIMIT_DEG)
            for qv in (qmax, audit.BENCH_MCP_LIMIT_DEG):
                x = shapes.crossing(jname, qv)
                gap = audit.CHEEK_X - float(x[:, 2:-2, 0].max() + routes.OD / 2)
                self.assertGreaterEqual(gap, audit.RUNNING_GAP_MM)

    def test_baseline_free_equilibrium_has_zero_bone_wall_reaction(self):
        res = routes.solve("middle_mcp", nodes=simulate.NODES, step=simulate.STEP)
        x95 = res["shapes"][95.0][0]
        stats = audit.wall_reaction_and_release("middle_mcp", 95.0, x95, res["lengths"])
        self.assertEqual(stats["active_wall_nodes"], 0)
        self.assertEqual(stats["wall_reaction_EI_mm2"], 0.0)


if __name__ == "__main__":
    unittest.main()
