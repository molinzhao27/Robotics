"""Lightweight standalone tests for contour/tip_fasteners (zero lookups outside repo)."""
from __future__ import annotations
import json
import unittest
from pathlib import Path

from hands.hand20.contour.tip_fasteners.audit import evaluate_joint, run_audit

ROOT = Path(__file__).resolve().parent


class TestTipFasteners(unittest.TestCase):
    def test_evaluate_joint_opus_final_nominal(self) -> None:
        res = evaluate_joint(
            cbore_dia=3.30,
            head_od=3.14,
            dw_min=2.72,
            da_max=2.00,
            floor_t=1.10,
            clear_hole_dia=1.80,
            clear_top_chamfer=0.20,
            screw_len=3.00,
            blind_pilot_depth=2.55,
            thread_zone_depth=None,
            tap_lead_dead_zone=0.30,
            driver_shaft_dia=3.00,
        )
        self.assertTrue(res["overall_pass"])
        self.assertAlmostEqual(res["cbore_radial_clear_mm"], 0.080, places=3)
        self.assertAlmostEqual(res["mouth_dia_mm"], 2.200, places=3)
        self.assertAlmostEqual(res["fillet_diametral_clear_mm"], 0.200, places=3)
        self.assertAlmostEqual(res["bearing_area_dw_min_mm2"], 2.009, places=3)
        self.assertAlmostEqual(res["raw_pilot_bottom_margin_mm"], 0.650, places=3)
        self.assertAlmostEqual(res["lead_thread_margin_mm"], 0.350, places=3)

    def test_known_bad_head_and_depth_cases(self) -> None:
        # Known-bad head OD in undersized counterbore
        bad_head = evaluate_joint(cbore_dia=3.10, head_od=3.14, thread_zone_depth=None)
        self.assertFalse(bad_head["checks"]["cbore_pass"])
        self.assertFalse(bad_head["overall_pass"])

        # Known-bad unchamfered clearance hole binding ISO 4762 da_max=2.00 mm
        bad_fillet = evaluate_joint(clear_hole_dia=1.80, clear_top_chamfer=0.00, da_max=2.00, thread_zone_depth=None)
        self.assertFalse(bad_fillet["checks"]["fillet_pass"])
        self.assertFalse(bad_fillet["overall_pass"])

        # Known-bad blind depth: l_max=3.20, f_min=1.05 against 2.20 mm thread step with 0.30 mm dead zone
        bad_depth = evaluate_joint(
            screw_len=3.20, floor_t=1.05, blind_pilot_depth=2.55, thread_zone_depth=2.20, tap_lead_dead_zone=0.30
        )
        self.assertFalse(bad_depth["checks"]["blind_bottom_pass"])
        self.assertFalse(bad_depth["overall_pass"])

        # Known-bad Form C tap (2.5P = 0.875 mm dead zone) at nominal l=3.00 in 2.55 mm hole
        bad_form_c = evaluate_joint(
            screw_len=3.00, floor_t=1.10, blind_pilot_depth=2.55, thread_zone_depth=None, tap_lead_dead_zone=0.875
        )
        self.assertFalse(bad_form_c["checks"]["blind_bottom_pass"])
        self.assertFalse(bad_form_c["overall_pass"])

        # Known-bad oversized driver shaft in 3.30 mm counterbore
        bad_driver = evaluate_joint(cbore_dia=3.30, driver_shaft_dia=3.40, thread_zone_depth=None)
        self.assertFalse(bad_driver["checks"]["driver_access_pass"])
        self.assertFalse(bad_driver["overall_pass"])

    def test_emitted_audit_and_candidates_portable(self) -> None:
        live = run_audit()
        emitted = json.loads((ROOT / "audit_results.json").read_text())
        self.assertEqual(live, emitted)
        self.assertTrue(emitted["all_negative_controls_caught"])
        self.assertEqual(len(emitted["negative_controls"]), 7)
        for nc in emitted["negative_controls"].values():
            self.assertTrue(nc["caught_as_expected"])

        cands = json.loads((ROOT / "candidates.json").read_text())
        self.assertEqual(cands["schema"], "contour.tip_fasteners.candidates.v3")
        self.assertIn("HOLD", cands["torque_and_retention_hold"])
        # Portability guard: no host-specific home paths inside module
        for p in ROOT.iterdir():
            if p.suffix in {".py", ".json", ".md"} and p.name != "test_tip_fasteners.py":
                txt = p.read_text()
                self.assertNotIn("/Users/", txt)
                self.assertNotIn("/home/", txt)


if __name__ == "__main__":
    unittest.main()
