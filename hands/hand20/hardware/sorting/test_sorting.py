#!/usr/bin/env python3
"""Positive and negative-control tests for hardware/sorting (decision tool + vendor CAD checks)."""
from __future__ import annotations

import csv
import sys
import tempfile
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
HAND20 = HERE.parents[1]
sys.path[:0] = [str(HERE), str(HAND20)]

import decide  # noqa: E402
import fixture  # noqa: E402


class TestSortingDecide(unittest.TestCase):
    # --- Positive controls ---

    def test_nominal_lengths_pass_all_three_lots(self):
        self.assertEqual(decide.judge_length("S1r", 2.95, 0.0, 0.015)["verdict"], "pass")
        self.assertEqual(decide.judge_length("S2e", 3.92, 0.0, 0.015)["verdict"], "pass")
        self.assertEqual(decide.judge_length("S3c", 4.07, 0.0, 0.015)["verdict"], "pass")
        self.assertEqual(decide.judge_length("S4t", 3.92, 0.0, 0.015)["verdict"], "pass")
        self.assertEqual(decide.judge_length("S5th", 4.95, 0.0, 0.015)["verdict"], "pass")

    def test_nonzero_authentic_zero_offset_cancels_correctly(self):
        # e.g. 10.000 mm gauge block / carrier datum zero + 3.920 mm screw = 13.920 mm reading
        res = decide.judge_length("S2e", 13.920, 10.000, 0.015)
        self.assertEqual(res["verdict"], "pass")
        self.assertAlmostEqual(res["length_mm"], 3.920, places=4)

    def test_ear_protrusion_and_engagement_pass(self):
        res = decide.judge_ear_protrusion(
            0.020, 0.000, 0.010, screw_length_mm=3.920, seat_mm=2.500, ear_mm=1.500
        )
        self.assertEqual(res["verdict"], "pass")
        self.assertAlmostEqual(res["engagement_mm"], 1.420, places=4)

    def test_rotor_protrusion_pass(self):
        res = decide.judge_rotor_protrusion(0.0, 0.0, 0.015, screw_length_mm=2.950, root_floor_mm=1.100)
        self.assertEqual(res["verdict"], "pass")
        self.assertAlmostEqual(res["protrusion_mm"], 1.850, places=4)

    def test_head_screen_pass_and_fail(self):
        self.assertEqual(decide.judge_head("M1.6", 2.40, 0.50, 0.0, 0.01)["verdict"], "pass")
        self.assertEqual(decide.judge_head("M2", 3.80, 1.30, 0.0, 0.01)["verdict"], "pass")
        # Oversize ISO 4762 M1.6 head (3.0 x 1.6) must FAIL
        self.assertEqual(decide.judge_head("M1.6", 2.98, 1.55, 0.0, 0.01)["verdict"], "fail")

    # --- Negative controls (fail-closed) ---

    def test_s2e_rejects_legacy_3p78_below_narrowest_3p80_min(self):
        # 3.78 mm would have passed legacy 3.76..4.05, MUST FAIL narrowest 3.80..4.05
        res = decide.judge_length("S2e", 3.780, 0.0, 0.010)
        self.assertEqual(res["verdict"], "fail")

    def test_s2e_and_s4t_reject_4p07_that_only_fits_cheek(self):
        # 4.07 mm passes S3c cheek (3.80..4.10), MUST FAIL S2e ear and S4t finger tip (3.80..4.05, little DIP pulled-down 0.20 stack)
        self.assertEqual(decide.judge_length("S2e", 4.070, 0.0, 0.010)["verdict"], "fail")
        self.assertEqual(decide.judge_length("S4t", 4.070, 0.0, 0.010)["verdict"], "fail")
        self.assertEqual(decide.judge_length("S4t", 3.780, 0.0, 0.010)["verdict"], "fail")
        self.assertEqual(decide.judge_length("S3c", 4.070, 0.0, 0.010)["verdict"], "pass")

    def test_ear_protrusion_straddling_0p05_is_unresolved_fail_closed(self):
        # 0.04 +/- 0.02 -> [0.02, 0.06] straddles 0.05 -> UNRESOLVED (exit 2), NEVER pass
        res = decide.judge_ear_protrusion(0.040, 0.000, 0.020)
        self.assertEqual(res["verdict"], "unresolved")
        self.assertEqual(decide.CODES[res["verdict"]], 2)

    def test_fdm_0p20_uncertainty_cannot_pass_0p05_ear_protrusion(self):
        # Proves a +/-0.20 mm printed gauge can NEVER pass a 0.05 mm ear-protrusion check
        res = decide.judge_ear_protrusion(0.000, 0.000, 0.200)
        self.assertEqual(res["verdict"], "unresolved")

    def test_ear_protrusion_proud_0p07_fails(self):
        res = decide.judge_ear_protrusion(0.070, 0.000, 0.010)
        self.assertEqual(res["verdict"], "fail")

    def test_ear_shallow_engagement_fails_even_when_flush(self):
        # Screw length 3.70 - seat 2.50 = 1.20 < 1.25 min engagement -> FAIL
        res = decide.judge_ear_protrusion(
            0.000, 0.000, 0.010, screw_length_mm=3.700, seat_mm=2.500, ear_mm=1.500
        )
        self.assertEqual(res["verdict"], "fail")

    def test_rotor_protrusion_exceeding_2p20_is_hard_fail(self):
        # 2.19 +/- 0.02 reaches 2.21 > 2.20 MAX -> HARD_FAIL (exit 1)
        res = decide.judge_rotor_protrusion(2.190, 0.000, 0.020)
        self.assertEqual(res["verdict"], "hard_fail")
        self.assertEqual(decide.CODES[res["verdict"]], 1)

    def test_ear_screw_in_rotor_bin_fails(self):
        self.assertEqual(decide.judge_length("S1r", 4.000, 0.0, 0.015)["verdict"], "fail")

    def test_zero_or_negative_bound_rejected(self):
        with self.assertRaises(ValueError):
            decide.judge_length("S1r", 2.95, 0.0, 0.0)
        with self.assertRaises(ValueError):
            decide.judge_ear_protrusion(0.01, 0.0, -0.01)

    def test_worksheet_pass_and_fail_closed_controls(self):
        fields = [
            "record_id", "lot", "gate", "instrument", "zero_mm", "reading_mm",
            "bound_mm", "screw_length_mm", "seat_mm", "ear_mm", "root_floor_mm", "notes",
        ]
        with tempfile.TemporaryDirectory() as tmp:
            good = Path(tmp) / "good.csv"
            with good.open("w", newline="", encoding="utf-8") as f:
                w = csv.DictWriter(f, fieldnames=fields)
                w.writeheader()
                w.writerow({"record_id": "R1", "lot": "S1r", "gate": "length",
                            "instrument": "mic", "zero_mm": "0.0", "reading_mm": "2.95", "bound_mm": "0.015"})
                w.writerow({"record_id": "R2", "lot": "S2e", "gate": "ear_protrusion",
                            "instrument": "dial", "zero_mm": "0.0", "reading_mm": "0.02", "bound_mm": "0.01",
                            "screw_length_mm": "3.92", "seat_mm": "2.50", "ear_mm": "1.50"})
            self.assertEqual(decide.main(["worksheet", str(good)]), 0)

            # Negative control: blank zero_mm / TBD must exit 2
            bad_blank = Path(tmp) / "blank.csv"
            with bad_blank.open("w", newline="", encoding="utf-8") as f:
                w = csv.DictWriter(f, fieldnames=fields)
                w.writeheader()
                w.writerow({"record_id": "R3", "lot": "S2e", "gate": "length",
                            "instrument": "mic", "zero_mm": "TBD", "reading_mm": "3.92", "bound_mm": "0.015"})
            self.assertEqual(decide.main(["worksheet", str(bad_blank)]), 2)

            # Negative control: 3.78 mm S2e row must exit 1
            bad_val = Path(tmp) / "fail.csv"
            with bad_val.open("w", newline="", encoding="utf-8") as f:
                w = csv.DictWriter(f, fieldnames=fields)
                w.writeheader()
                w.writerow({"record_id": "R4", "lot": "S2e", "gate": "length",
                            "instrument": "mic", "zero_mm": "0.0", "reading_mm": "3.78", "bound_mm": "0.010"})
            self.assertEqual(decide.main(["worksheet", str(bad_val)]), 1)


class TestSortingFixturesAndVendorCAD(unittest.TestCase):
    def test_printable_solids_valid_and_on_z0(self):
        for fn in (fixture.fastener_carrier_print, fixture.ear_protrusion_cradle_print):
            s = fn()
            self.assertTrue(s.isValid())
            self.assertGreater(s.Volume(), 1000.0)
            bb = s.BoundingBox()
            self.assertAlmostEqual(bb.zmin, 0.0, places=3)

    def test_vendor_j1506_and_datum_a_geometry_verification(self):
        report = fixture.verify_against_vendor_cad()
        # Zero overlap of workholding cradle with J1506 stator, metal seat, or ear screws
        self.assertEqual(report["cradle_stator_overlap_mm3"], 0.0)
        self.assertEqual(report["cradle_seat_overlap_mm3"], 0.0)
        self.assertEqual(report["cradle_ear_screws_overlap_mm3"], 0.0)
        self.assertGreaterEqual(report["cradle_below_ear_gap_mm"], 0.49)
        # Straightedge on metal ear front X=+2.25 clears Ø16 barrel & nominal 4.00 mm screw
        self.assertEqual(report["straightedge_stator_overlap_mm3"], 0.0)
        self.assertEqual(report["straightedge_nominal_4mm_screw_overlap_mm3"], 0.0)
        # Negative control: 4.24 mm ear screw MUST intersect the X=+2.25 straightedge
        self.assertGreater(report["straightedge_4p24mm_negative_control_overlap_mm3"], 0.1)
        # Carrier & metal Datum-A strip have zero overlap and seat all 3 screw lots cleanly
        self.assertEqual(report["carrier_shim_overlap_mm3"], 0.0)
        for lot_name, check in report["lot_datum_a_checks"].items():
            self.assertEqual(check["carrier_overlap_mm3"], 0.0, lot_name)
            self.assertEqual(check["shim_overlap_mm3"], 0.0, lot_name)
            self.assertAlmostEqual(check["tip_protrusion_below_step_mm"], 1.0, places=2)

    def test_export_creates_step_only_metal_strip_and_watertight_stls(self):
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp)
            manifest = fixture.export_all(out)
            self.assertTrue((out / "fastener_carrier.stl").exists())
            self.assertTrue((out / "ear_protrusion_cradle.stl").exists())
            self.assertTrue((out / "sorting_plate.stl").exists())
            self.assertTrue((out / "metal_datum_plate.step").exists())
            # Metal Datum-A strip MUST NOT have a printable STL
            self.assertFalse((out / "metal_datum_plate.stl").exists())
            self.assertEqual(len(manifest["parts"]), 3)


if __name__ == "__main__":
    unittest.main()
