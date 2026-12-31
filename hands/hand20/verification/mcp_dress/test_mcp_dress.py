"""Unit & portability tests for verification.mcp_dress."""
from __future__ import annotations

from dataclasses import replace
import json
import os
from pathlib import Path
import unittest

from slim.wiring import routes
from verification.mcp_dress import audit_dress as ad


class TestMcpDress(unittest.TestCase):
    def test_supported_candidate_keeps_all_4_lanes_inside_tap_foil(self):
        base = routes.LAYOUT["mcp"]
        r_supp = replace(base, exit=-14.0, back=4.2, y=-4.0, z=-4.9)
        ta = ad.termination_zone_audit("supported", r_supp)
        self.assertLessEqual(ta["out_max_r_mm"], ad.TAP_R)
        self.assertLessEqual(ta["in_max_r_mm"], ad.TAP_R)
        self.assertTrue(all(x["inside_tap_foil_7p80"] for x in ta["out_lanes"]))
        self.assertTrue(all(x["inside_tap_foil_7p80"] for x in ta["in_lanes"]))
        self.assertGreaterEqual(ta["gap_to_spread_in_mm"], 2.0)
        self.assertGreaterEqual(ta["gap_to_pip_out_mm"], 2.0)

    def test_outputs_portable_and_tolerances_verified_when_present(self):
        out_dir = os.environ.get("MCPDRESS168_OUT_DIR")
        if not out_dir:
            self.skipTest("Set MCPDRESS168_OUT_DIR to validate generated out/ artifacts")
        p = Path(out_dir)
        data = json.loads((p / "mcp_dress_audit.json").read_text())
        for name in ("middle_mcp", "little_mcp"):
            by_case = {r["case"]: r for r in data["tolerance_sweeps"][name]}
            for ok_case in ("nom_e-14", "d_exit_-4 (e-18)", "d_exit_-2 (e-16)", "d_exit_+2 (e-12)", "d_back_-0.20", "d_y_+0.10_z_+0.10"):
                self.assertEqual(by_case[ok_case]["angles"]["0.0"]["protr_mm"], 0.0, f"{name} {ok_case}")
        for fn in ("mcp_dress_audit.json", "MCP_DRESS168_REPORT.md"):
            fp = p / fn
            if fp.exists():
                txt = fp.read_text()
                for forbidden in ("/" + "mnt/rw/", "/" + "home/", "molin" + "pc"):
                    self.assertNotIn(forbidden, txt, f"Host path {forbidden!r} in {fn}")


if __name__ == "__main__":
    unittest.main()
