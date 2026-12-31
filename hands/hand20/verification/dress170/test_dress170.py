"""Unit & portability tests for verification.dress170."""
from __future__ import annotations

import json
import os
from pathlib import Path
import unittest


class TestDress170(unittest.TestCase):
    def test_outputs_portable_and_all_routes_meet_foil_margin_when_present(self):
        out_dir = os.environ.get("DRESS170_OUT_DIR")
        if not out_dir:
            self.skipTest("Set DRESS170_OUT_DIR to validate generated out/ artifacts")
        p = Path(out_dir)
        data = json.loads((p / "dress170_audit.json").read_text())

        # Verify all 6 proposed route templates meet >= +0.19 mm foil margin and 0.0% BRep clip
        for rname, ra in data["after_proposed"]["routes"].items():
            for end in ("out_strip", "in_strip"):
                self.assertGreaterEqual(ra[end]["margin_to_foil_mm"], 0.19, f"{rname}.{end}")
                self.assertEqual(ra[end]["brep_clip"]["clipped_by_pass_7p95_pct"], 0.0, f"{rname}.{end}")

        # Verify all 20 motor backs have 0.0% clip and positive co-located strip gap
        for m in data["after_proposed"]["motors"]:
            if m["colocated_strip_gap_mm"] is not None:
                self.assertGreaterEqual(m["colocated_strip_gap_mm"], 0.50, m["motor"])
            for s in m["strips"]:
                self.assertEqual(s["clipped_by_pass_7p95_pct"], 0.0, f"{m['motor']}:{s['role']}")

        # Verify all 4 finger MCPs have 0.000 mm 0-deg kick roll-out both nominally and at worst corner error
        for mname in ("middle_mcp", "index_mcp", "ring_mcp", "little_mcp"):
            mc = data["motion_and_3d_verification"][mname]
            self.assertEqual(mc["kick0_nom"]["protr_mm"], 0.0, mname)
            self.assertEqual(mc["corner_err_kick0"]["protr_mm"], 0.0, mname)
            self.assertLessEqual(mc["corner_err_out_max_r_mm"], 7.80, mname)
            self.assertLessEqual(mc["corner_err_in_max_r_mm"], 7.80, mname)

        # Verify zero host paths in out/
        for fn in ("dress170_audit.json", "DRESS170_REPORT.md"):
            fp = p / fn
            if fp.exists():
                txt = fp.read_text()
                for forbidden in ("/" + "mnt/rw/", "/" + "home/", "molin" + "pc"):
                    self.assertNotIn(forbidden, txt, f"Host path {forbidden!r} in {fn}")


if __name__ == "__main__":
    unittest.main()
