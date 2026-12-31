"""Lightweight regression & portability tests for verification.mcp_fit."""
from __future__ import annotations

import json
import os
from pathlib import Path
import unittest

import numpy as np

from slim.wiring import rod, routes
from verification.mcp_fit import solve_mcps as sm


class TestMcpFit(unittest.TestCase):
    def test_split_obstacles_drops_only_two_phantom_outer_x_walls(self):
        for name in sm.MCP_CROSSINGS:
            all_w, real_w, outer_x, bone_x = sm.split_obstacles(name, 0.0)
            self.assertEqual(len(outer_x), 2)
            self.assertEqual(len(all_w) - len(real_w), 2)
            self.assertIsNotNone(bone_x)
            # Both modes: default routes.obstacles() is physical-free nominal (no fake OUTER_X walls),
            # while include_outer_x=True explicitly activates the two historical reference planes.
            default_w = list(routes.obstacles(name, 0.0))
            self.assertEqual(len(default_w), len(real_w))
            self.assertEqual(sum(isinstance(w, rod.Wall) for w in default_w), 1)
            hist_w = list(routes.obstacles(name, 0.0, include_outer_x=True))
            self.assertEqual(len(hist_w), len(all_w))
            self.assertEqual(sum(isinstance(w, rod.Wall) for w in hist_w), 3)

    def test_q_ranges_all_five_mcps_stay_below_80_deg_in_named_and_staged(self):
        qr = sm.collect_q_ranges()
        self.assertEqual(tuple(qr.keys()), sm.MCP_CROSSINGS)
        for name in ("index_mcp", "middle_mcp", "ring_mcp", "little_mcp"):
            self.assertLessEqual(qr[name]["named_poses_max_deg"], 76.01)
            self.assertLessEqual(qr[name]["staged_44_max_deg"], 76.01)
        self.assertLessEqual(qr["thumb_mcp"]["named_poses_max_deg"], 58.70)
        self.assertLessEqual(qr["thumb_mcp"]["staged_44_max_deg"], 58.70)

    def test_outputs_portable_and_converged_when_present(self):
        out_dir = os.environ.get("MCPFIT158_OUT_DIR")
        if not out_dir:
            self.skipTest("Set MCPFIT158_OUT_DIR to validate generated out/ artifacts")
        p = Path(out_dir)
        s_json = json.loads((p / "mcp_solver_summary.json").read_text())
        c_json = json.loads((p / "mcp_3d_clearance_report.json").read_text())
        # Verify all nominal & kicked branches converged cleanly (res <= 1e-5)
        for c in s_json["crossings"]:
            for row in c["per_angle"]:
                for bname, bm in row["branches"].items():
                    self.assertLessEqual(bm["residual"], 1e-5, f"{c['crossing']} q={row['q_deg']} {bname}")
        # Verify BRep cross-checks agree within 0.05 mm
        self.assertGreaterEqual(len(c_json["brep_crosschecks"]), 2)
        for chk in c_json["brep_crosschecks"]:
            self.assertLessEqual(abs(chk["mesh_minus_brep_mm"]), 0.05)
        # Verify zero host paths in out/
        for fn in ("mcp_solver_summary.json", "mcp_3d_clearance_report.json", "MCP_FIT158_REPORT.md"):
            fp = p / fn
            if fp.exists():
                txt = fp.read_text()
                for forbidden in ("/" + "mnt/rw/", "/" + "home/", "molin" + "pc"):
                    self.assertNotIn(forbidden, txt, f"Host path token {forbidden!r} leaked into {fn}")


if __name__ == "__main__":
    unittest.main()
