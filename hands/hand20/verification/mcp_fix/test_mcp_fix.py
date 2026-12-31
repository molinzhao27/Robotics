"""Unit & portability tests for verification.mcp_fix."""
from __future__ import annotations

from dataclasses import replace
import json
import os
from pathlib import Path
import unittest

from slim.wiring import routes
from verification.mcp_fix import validate_fix as vf


# Archived pre-dress170 / pre-route172 baseline routes (mcpfix165 study snapshot).
HIST_PRE_DRESS170_SPREAD = routes.Route(46.6, 2.91, 0.06, -4.5, -5.78, 32.84, 1.76, 0.3)
HIST_PRE_DRESS170_MCP = routes.Route(-20.42, 4.4, -1.01, -4.26, -6.0, -23.37, 2.23, 1.26)
HIST_PRE_DRESS170_PIP = routes.Route(-23.58, 4.4, -0.59, -1.32, -6.0, -69.04, 4.27, 1.81)


class TestMcpFix(unittest.TestCase):
    def test_historical_pre_dress170_exit_minus14_preserves_radius_and_strip_clearances(self):
        """Historical replay against archived pre-dress170 routes with unchanged >= 2.0 / >= 3.0 thresholds."""
        base = HIST_PRE_DRESS170_MCP
        cand = replace(base, exit=-14.0)
        sb = vf.strip_geometry_check(base, spread_route=HIST_PRE_DRESS170_SPREAD, pip_route=HIST_PRE_DRESS170_PIP)
        sc = vf.strip_geometry_check(cand, spread_route=HIST_PRE_DRESS170_SPREAD, pip_route=HIST_PRE_DRESS170_PIP)
        self.assertEqual(sc["out_strip_max_r_mm"], sb["out_strip_max_r_mm"])
        self.assertEqual(sc["in_strip_max_r_mm"], sb["in_strip_max_r_mm"])
        self.assertGreaterEqual(sc["gap_to_spread_in_mm"], 2.0)
        self.assertGreaterEqual(sc["gap_to_pip_out_mm"], 3.0)

    def test_live_layout_meets_current_strip_requirements(self):
        """Live production routes.LAYOUT['mcp'] must satisfy TAP_R <= 7.80 mm and strip-to-strip > 0.30 mm."""
        live = routes.LAYOUT["mcp"]
        self.assertAlmostEqual(live.exit, -14.0, places=3)
        s = vf.strip_geometry_check(live)
        self.assertLessEqual(s["out_strip_max_r_mm"], 7.80)
        self.assertLessEqual(s["in_strip_max_r_mm"], 7.80)
        self.assertGreater(s["gap_to_spread_in_mm"], 0.30)
        self.assertGreater(s["gap_to_pip_out_mm"], 0.30)

    def test_outputs_portable_and_rollout_eliminated_when_present(self):
        out_dir = os.environ.get("MCPFIX165_OUT_DIR")
        if not out_dir:
            self.skipTest("Set MCPFIX165_OUT_DIR to validate generated out/ artifacts")
        p = Path(out_dir)
        data = json.loads((p / "mcp_fix_validation.json").read_text())
        self.assertEqual(len(data["crossings"]), 5)
        for c in data["crossings"]:
            self.assertEqual(c["max_zero_stress_protr_mm"], 0.0, c["crossing"])
            self.assertEqual(c["staged_max_protr_mm"], 0.0, c["crossing"])
            for z in c["zero_stress"]:
                self.assertLessEqual(z["residual"], 1e-5)
            for a in c["per_angle"]:
                self.assertLessEqual(a["res_fwd"], 1e-5)
                self.assertLessEqual(a["res_rev"], 1e-5)
                c3 = a.get("clearance_3d")
                if c3:
                    for key in ("own_metal", "neighbor_metal", "plate", "other_wire"):
                        if c3[key] is not None:
                            self.assertGreater(c3[key]["gap_mm"], 0.35, f"{c['crossing']} q={a['q_deg']} {key}")
        for fn in ("mcp_fix_validation.json", "MCP_FIX165_REPORT.md"):
            fp = p / fn
            if fp.exists():
                txt = fp.read_text()
                for forbidden in ("/" + "mnt/rw/", "/" + "home/", "molin" + "pc"):
                    self.assertNotIn(forbidden, txt, f"Host path {forbidden!r} in {fn}")

    def test_diagnose_rollout_real_obstacles_preserves_bone_x_wall(self):
        import numpy as np
        from slim.wiring import rod, routes
        from verification.mcp_fix.diagnose_rollout import real_obstacles

        for name in ("index_mcp", "middle_mcp", "ring_mcp", "little_mcp", "thumb_mcp"):
            got = real_obstacles(name, 0.0)
            want = list(routes.obstacles(name, 0.0, include_outer_x=False))
            self.assertEqual(len(got), len(want), name)
            self.assertTrue(
                any(isinstance(w, rod.Wall) and np.allclose(w.normal, (-1.0, 0.0, 0.0)) for w in got),
                f"{name} missing BONE_X cheek wall",
            )


if __name__ == "__main__":
    unittest.main()
