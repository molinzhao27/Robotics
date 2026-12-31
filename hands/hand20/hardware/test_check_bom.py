#!/usr/bin/env python3
"""Positive and negative tests for HAND20 hardware/check_bom.py and crosswalk.csv.

Running with external cache / fresh passive-hand fixtures:
- Default (no env): validates tracked `slim/mockup/bom.csv` plus synthetic positive/negative suites.
- `HAND20_CACHE=<cache_root>`: enables read-only checks against cached BOMs/manifests:
  - Legacy `slim-mockup-output/bom.csv` (old 16/12 set) is explicitly REFUSED (never silently passed).
  - Fresh `passbuild117/manifest.json` (`revised-18-14-washer`, 23 PETG + 59 hw = 82 solids) is
    cross-checked against `crosswalk.csv` and `slim/mockup/bom.csv`.
- `HAND20_MOCKUP_BOM=/path/to/fresh/bom.csv`: validates any newly exported mockup BOM CSV directly.
"""
import csv
import json
import os
import tempfile
import unittest
from pathlib import Path

from check_bom import MOCKUP_STAND_QTY, check, main

HW_DIR = Path(__file__).resolve().parent
HAND20_DIR = HW_DIR.parent
CACHE_DIR = Path(os.environ["HAND20_CACHE"]) if os.environ.get("HAND20_CACHE") else (HAND20_DIR / ".work")

ACTUAL_BASELINE_BOM = CACHE_DIR / "b04-evidence/baseline/bom.csv"
ACTUAL_SLIM_BOM = CACHE_DIR / "slim-core01/runs/s02r1/out/neutral/bom.csv"
ACTUAL_SLIM_WIRED19_BOM = CACHE_DIR / "wired19-metal/neutral/bom.csv"
ACTUAL_SLIM_BOM35_BOM = CACHE_DIR / "bom35/neutral/bom.csv"
ACTUAL_SLIM_BOM49_BOM = CACHE_DIR / "bom49/neutral/bom.csv"
ACTUAL_SLIM_BOM58_BOM = CACHE_DIR / "bom58/p58/bom.csv"
LEGACY_MOCKUP_CACHE_BOM = CACHE_DIR / "slim-mockup-output/bom.csv"
PASSBUILD117_MANIFEST = CACHE_DIR / "passbuild117/manifest.json"
FRESH_MOCKUP_BOM_ENV = Path(os.environ["HAND20_MOCKUP_BOM"]) if os.environ.get("HAND20_MOCKUP_BOM") else None
REPO_MOCKUP_BOM = HAND20_DIR / "slim/mockup/bom.csv"

MOCKUP_FIELDS = ["item", "qty hand", "qty with stand", "used at", "accept"]


def _valid_mockup_rows():
    """Return canonical split rows matching slim/mockup/bom.csv (59 hand / 67 w/stand)."""
    return [
        {"item": "M3 x 18 socket cap screw (ISO 4762 / DIN 912 full thread)", "qty hand": 17, "qty with stand": 17, "used at": "15 flexion + 2 wrist", "accept": ""},
        {"item": "M3 x 14 socket cap screw (ISO 4762 / DIN 912 full thread)", "qty hand": 5, "qty with stand": 5, "used at": "5 spread/opp", "accept": ""},
        {"item": "M3 x 12 socket cap screw (ISO 4762 / DIN 912 full thread; optional stand only)", "qty hand": 0, "qty with stand": 4, "used at": "optional stand only", "accept": ""},
        {"item": "DIN 985 M3 nylon insert locknut", "qty hand": 22, "qty with stand": 26, "used at": "every screw", "accept": ""},
        {"item": "DIN 433 / ISO 7092 M3 small washer (3.2 x 6.0 x 0.50)", "qty hand": 15, "qty with stand": 15, "used at": "15 flexion heads only", "accept": ""},
        {"item": "PETG", "qty hand": "about 206 g", "qty with stand": "about 239 g", "used at": "23-part hand", "accept": ""},
        {"item": "2.5 mm hex key", "qty hand": 1, "qty with stand": 1, "used at": "every screw", "accept": ""},
    ]

BOM_FIELDS = ["name", "quantity", "sku", "process", "material", "group", "link", "stl"]


def _write_bom(path: Path, rows: list[dict], fieldnames=BOM_FIELDS):
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=fieldnames)
        writer.writeheader()
        for row in rows:
            writer.writerow(row)


def _full_slim_rows(thumb_tip_sku="CBSST2-5", rotor_sku="SNZCXS-M1.6-3"):
    """Build a realistic 355-part-equivalent Slim hard-hand fastener/motor BOM."""
    rows = []
    joints = [
        *(f"{f}_{j}" for f in ("index", "middle", "ring", "little") for j in ("spread", "mcp", "pip", "dip")),
        "thumb_opposition", "thumb_cmc", "thumb_mcp", "thumb_ip",
    ]
    for j in joints:
        rows.append({"name": f"drive_{j}_stator", "quantity": 1, "sku": "Mosrac J1506",
                     "process": "buy", "material": "SUS304", "group": "drive", "link": j, "stl": ""})
        for i in range(1, 6):
            rows.append({"name": f"{j}_rotor_screw_{i}", "quantity": 1, "sku": rotor_sku,
                         "process": "buy", "material": "SUSXM7", "group": "finger", "link": j, "stl": ""})
        for i in range(1, 5):
            rows.append({"name": f"{j}_ear_screw_{i}", "quantity": 1, "sku": "SNZCXS-M1.6-4",
                         "process": "buy", "material": "SUSXM7", "group": "finger", "link": j, "stl": ""})
    for f in ("index", "middle", "ring", "little"):
        for j in ("mcp", "pip"):
            for i in range(1, 3):
                rows.append({"name": f"{f}_{j}_cheek_screw_{i}", "quantity": 1, "sku": "SNZCXS-M1.6-4",
                             "process": "buy", "material": "SUSXM7", "group": "finger", "link": f"{f}_{j}", "stl": ""})
        for i in range(1, 3):
            rows.append({"name": f"{f}_dip_tip_screw_{i}", "quantity": 1, "sku": "SNZCXS-M1.6-4",
                         "process": "buy", "material": "SUSXM7", "group": "finger", "link": f"{f}_dip", "stl": ""})
    for i in range(1, 3):
        rows.append({"name": f"thumb_ip_tip_screw_{i}", "quantity": 1, "sku": thumb_tip_sku,
                     "process": "buy", "material": "1.4567 stainless steel, A2-50",
                     "group": "thumb", "link": "thumb_ip", "stl": ""})
    for i in range(1, 5):
        rows.append({"name": f"palm_board_{i}_screw", "quantity": 1, "sku": "SLH-M2-5",
                     "process": "buy", "material": "Steel", "group": "palm", "link": "palm", "stl": ""})
        rows.append({"name": f"palm_board_{i}_insert", "quantity": 1, "sku": "RX-M2x4",
                     "process": "buy", "material": "Brass", "group": "palm", "link": "palm", "stl": ""})
        rows.append({"name": f"palm_board_insulator_{i}", "quantity": 1, "sku": "",
                     "process": "machine", "material": "PET sheet", "group": "palm", "link": "palm", "stl": ""})
        rows.append({"name": f"palm_guard_{i}_screw", "quantity": 1, "sku": "ISO 14581 M2x6",
                     "process": "buy", "material": "Steel", "group": "palm", "link": "palm", "stl": ""})
        rows.append({"name": f"palm_guard_{i}_insert", "quantity": 1, "sku": "RX-M2x4",
                     "process": "buy", "material": "Brass", "group": "palm", "link": "palm", "stl": ""})
        rows.append({"name": f"palm_arm_{i}_insert", "quantity": 1, "sku": "RX-M3x5,7",
                     "process": "buy", "material": "Brass", "group": "palm", "link": "palm", "stl": ""})
    for base in ("index_spread", "middle_spread", "ring_spread", "little_spread", "thumb_opposition"):
        for i in range(1, 3):
            rows.append({"name": f"palm_{base}_seat_{i}_screw", "quantity": 1, "sku": "SLH-M2-6",
                         "process": "buy", "material": "Steel", "group": "palm", "link": "palm", "stl": ""})
            rows.append({"name": f"palm_{base}_seat_{i}_insert", "quantity": 1, "sku": "RX-M2x4",
                         "process": "buy", "material": "Brass", "group": "palm", "link": "palm", "stl": ""})
    for i in range(1, 3):
        rows.append({"name": f"palm_cuff_{i}_screw", "quantity": 1, "sku": "SSHS-M2-6-SD",
                     "process": "buy", "material": "Steel", "group": "palm", "link": "palm", "stl": ""})
        rows.append({"name": f"palm_cuff_{i}_insert", "quantity": 1, "sku": "RX-M2x4",
                     "process": "buy", "material": "Brass", "group": "palm", "link": "palm", "stl": ""})
    return rows


def _full_baseline_rows(beam_sku="", seat_sku="", tip_sku=""):
    """Build a realistic Baseline v1.x fastener/motor BOM."""
    rows = []
    joints = [
        *(f"{f}_{j}" for f in ("index", "middle", "ring", "little") for j in ("spread", "mcp", "pip", "dip")),
        "thumb_opposition", "thumb_cmc", "thumb_mcp", "thumb_ip",
    ]
    for j in joints:
        rows.append({"name": f"drive_{j}_stator", "quantity": 1, "sku": "Mosrac J1506",
                     "process": "buy", "material": "SUS304", "group": "drive", "link": j, "stl": ""})
        for i in range(1, 6):
            rows.append({"name": f"{j}_rotor_screw_{i}", "quantity": 1, "sku": "SNZCXS-M1.6-5",
                         "process": "buy", "material": "SUSXM7", "group": "transmission", "link": j, "stl": ""})
        for i in range(1, 5):
            rows.append({"name": f"{j}_ear_screw_{i}", "quantity": 1, "sku": "SNZCXS-M1.6-4",
                         "process": "buy", "material": "SUSXM7", "group": "finger", "link": j, "stl": ""})
    for f in ("index", "middle", "ring"):
        for i in range(1, 3):
            rows.append({"name": f"{f}_mcp_arm_screw_{i}", "quantity": 1, "sku": beam_sku,
                         "process": "buy", "material": "Steel", "group": "finger", "link": f"{f}_mcp", "stl": ""})
            rows.append({"name": f"{f}_pip_seat_screw_{i}", "quantity": 1, "sku": seat_sku,
                         "process": "buy", "material": "Steel", "group": "finger", "link": f"{f}_mcp", "stl": ""})
    for d in ("index_dip", "middle_dip", "ring_dip", "little_dip", "thumb_ip"):
        for i in range(1, 3):
            rows.append({"name": f"{d}_tip_screw_{i}", "quantity": 1, "sku": tip_sku,
                         "process": "buy", "material": "Steel", "group": "finger", "link": d, "stl": ""})
    for kind in ("board", "lid"):
        for i in range(1, 5):
            rows.append({"name": f"palm_{kind}_{i}_screw", "quantity": 1, "sku": "SLH-M2-5",
                         "process": "buy", "material": "Steel", "group": "palm", "link": "palm", "stl": ""})
            rows.append({"name": f"palm_{kind}_{i}_insert", "quantity": 1, "sku": "RX-M2x4",
                         "process": "buy", "material": "Brass", "group": "palm", "link": "palm", "stl": ""})
    for base in ("index_spread", "middle_spread", "ring_spread", "little_spread", "thumb_opposition"):
        for i in range(1, 3):
            rows.append({"name": f"palm_{base}_{i}_screw", "quantity": 1, "sku": "SLH-M2-6",
                         "process": "buy", "material": "Steel", "group": "palm", "link": "palm", "stl": ""})
            rows.append({"name": f"palm_{base}_{i}_insert", "quantity": 1, "sku": "RX-M2x4",
                         "process": "buy", "material": "Brass", "group": "palm", "link": "palm", "stl": ""})
    for i in range(1, 3):
        rows.append({"name": f"palm_cuff_{i}_screw", "quantity": 1, "sku": "SSHS-M2-6-SD",
                     "process": "buy", "material": "Steel", "group": "palm", "link": "palm", "stl": ""})
        rows.append({"name": f"palm_cuff_{i}_insert", "quantity": 1, "sku": "RX-M2x4",
                     "process": "buy", "material": "Brass", "group": "palm", "link": "palm", "stl": ""})
    for i in range(1, 5):
        rows.append({"name": f"palm_shield_{i}_insert", "quantity": 1, "sku": "RX-M2x4",
                     "process": "buy", "material": "Brass", "group": "palm", "link": "palm", "stl": ""})
        rows.append({"name": f"palm_arm_{i}_insert", "quantity": 1, "sku": "RX-M3x5,7",
                     "process": "buy", "material": "Brass", "group": "palm", "link": "palm", "stl": ""})
        rows.append({"name": f"board_{i}_insulator", "quantity": 1, "sku": "",
                     "process": "machine", "material": "PET sheet", "group": "palm", "link": "palm", "stl": ""})
    return rows


class TestHardwareCheckBom(unittest.TestCase):
    # --- Positive tests: actual BOMs ---

    def test_repo_mockup_bom_passes(self):
        lines, problems = check("mockup", REPO_MOCKUP_BOM)
        self.assertEqual(problems, [])
        text = "\n".join(lines)
        self.assertIn("22 screws (26 with stand)", text)
        self.assertIn("22 locknuts (26 with stand)", text)
        self.assertIn("15 washers", text)
        self.assertIn("59 hardware (67 with stand; 82 default hardware-inclusive STEP with 23 PETG hand parts)", text)
        self.assertIn("M1      17 (17 w/stand)", text)
        self.assertIn("M2       5 ( 5 w/stand)", text)
        self.assertIn("M2s      0 ( 4 w/stand)", text)
        self.assertIn("M3      22 (26 w/stand)", text)
        self.assertIn("M4      15 (15 w/stand)", text)

    def test_crosswalk_mockup_ids_are_distinct_and_complete(self):
        with (HW_DIR / "crosswalk.csv").open(newline="", encoding="utf-8") as stream:
            rows = list(csv.DictReader(stream))
        all_ids = [r["id"] for r in rows]
        self.assertEqual(len(all_ids), len(set(all_ids)), "duplicate hardware IDs in crosswalk.csv")
        mockup_ids = {r["id"]: int(r["qty_ref"]) for r in rows if r["design"] == "mockup"}
        self.assertEqual(mockup_ids, {"M1": 17, "M2": 5, "M2s": 0, "M3": 22, "M4": 15})
        self.assertEqual(MOCKUP_STAND_QTY, {"M1": 17, "M2": 5, "M2s": 4, "M3": 26, "M4": 15})
        self.assertEqual(sum(mockup_ids.values()), 59)
        self.assertEqual(sum(MOCKUP_STAND_QTY.values()), 67)

    @unittest.skipUnless(LEGACY_MOCKUP_CACHE_BOM.exists(), "legacy cache mockup BOM not present")
    def test_legacy_cache_mockup_bom_is_refused(self):
        """Cached X/slim-mockup-output/bom.csv holds the old 16/12 set and must be refused."""
        _, problems = check("mockup", LEGACY_MOCKUP_CACHE_BOM)
        self.assertTrue(problems, "legacy 16/12 cached mockup BOM must be refused")
        self.assertTrue(any("unmapped mockup hardware item" in p for p in problems), problems)
        self.assertEqual(main(["mockup", str(LEGACY_MOCKUP_CACHE_BOM)]), 1)

    @unittest.skipUnless(PASSBUILD117_MANIFEST.exists(), "passbuild117 manifest not present")
    def test_passbuild117_manifest_matches_crosswalk_and_repo_bom(self):
        """Cross-check fresh X/passbuild117/manifest.json against crosswalk.csv and slim/mockup/bom.csv."""
        data = json.loads(PASSBUILD117_MANIFEST.read_text(encoding="utf-8"))
        self.assertEqual(data["schema"], "hand20.passive_kit.manifest.v3")
        self.assertEqual(data["counts"]["active_hand_parts"], 23)
        self.assertEqual(data["counts"]["fastener_solids"], 59)
        self.assertEqual(data["counts"]["total_assembled_solids"], 82)
        hw = data["hardware_bom"]
        self.assertEqual(hw["hardware_set"], "revised-18-14-washer")
        self.assertEqual(hw["long_screw_mm"], 18)
        self.assertEqual(hw["long_screw_qty"], 17)
        self.assertEqual(hw["short_screw_mm"], 14)
        self.assertEqual(hw["short_screw_qty"], 5)
        self.assertEqual(hw["din985_m3_locknuts"], 22)
        self.assertEqual(hw["din433_m3_washers"], 15)
        lines, problems = check("mockup", REPO_MOCKUP_BOM)
        self.assertEqual(problems, [])
        self.assertIn("82 default hardware-inclusive STEP with 23 PETG hand parts", lines[0])

    @unittest.skipUnless(FRESH_MOCKUP_BOM_ENV is not None, "HAND20_MOCKUP_BOM not set")
    def test_fresh_mockup_bom_env_passes(self):
        lines, problems = check("mockup", FRESH_MOCKUP_BOM_ENV)
        self.assertEqual(problems, [])
        self.assertIn("59 hardware (67 with stand; 82 default hardware-inclusive STEP with 23 PETG hand parts)", lines[0])

    @unittest.skipUnless(ACTUAL_BASELINE_BOM.exists(), "cache baseline BOM not present")
    def test_actual_baseline_bom_passes(self):
        lines, problems = check("baseline", ACTUAL_BASELINE_BOM)
        self.assertEqual(problems, [])
        text = "\n".join(lines)
        self.assertIn("222 screws, 28 inserts", text)
        self.assertIn("motors 20", text)
        self.assertIn("4 board insulators", text)
        self.assertIn("wrist_interposer", text)

    @unittest.skipUnless(ACTUAL_SLIM_BOM.exists(), "cache slim s02r1 BOM not present")
    def test_actual_slim_s02r1_bom_passes_with_tbd_advisory(self):
        lines, problems = check("slim", ACTUAL_SLIM_BOM)
        self.assertEqual(problems, [])
        text = "\n".join(lines)
        self.assertIn("226 screws, 24 inserts", text)
        self.assertIn("motors 20", text)
        self.assertIn("3.80-4.05 mm", text)
        self.assertIn("CBSST2-5", text)
        self.assertIn("SLH0205", text)
        self.assertIn("4.80-5.10", text)

    @unittest.skipUnless(ACTUAL_SLIM_WIRED19_BOM.exists(), "wired19 412-part BOM not present")
    def test_actual_slim_wired19_412_bom_passes(self):
        lines, problems = check("slim", ACTUAL_SLIM_WIRED19_BOM)
        self.assertEqual(problems, [])
        text = "\n".join(lines)
        self.assertIn("226 screws, 24 inserts", text)
        self.assertIn("motors 20", text)
        self.assertIn("print=15, machine=29 (incl. 4 board insulators), cast=2, buy=271, reference=95", text)
        self.assertIn("with wiring/interposer, no covers", text)
        self.assertIn("MEASURE: 80 x S2e (Rear ear screw): measured-only, screen 3.80-4.05 mm", text)
        self.assertIn("MEASURE: 2 x S5th (Thumb tip screw): measured-only, screen 4.80-5.10 mm", text)
        self.assertNotIn("UNKNOWN: 2 x S5th", text)
        self.assertIn("wrist_interposer", text)

    # --- Positive tests: live CBSST2-5, SLH0205 alt, subset ---

    def test_slim_cbsst2_5_nominal_candidate_recognized_and_measured_only(self):
        with tempfile.TemporaryDirectory() as tmp:
            bom = Path(tmp) / "bom.csv"
            _write_bom(bom, _full_slim_rows(thumb_tip_sku="CBSST2-5"))
            lines, problems = check("slim", bom)
            self.assertEqual(problems, [])
            text = "\n".join(lines)
            self.assertNotIn("UNKNOWN: 2 x S5th", text)
            self.assertIn("MEASURE: 2 x S5th (Thumb tip screw): measured-only, screen 4.80-5.10 mm", text)
            self.assertIn("SLH0205", text)

    def test_slim_slh0205_alternative_accepted_with_advisory(self):
        with tempfile.TemporaryDirectory() as tmp:
            bom = Path(tmp) / "bom.csv"
            _write_bom(bom, _full_slim_rows(thumb_tip_sku="SLH0205"))
            lines, problems = check("slim", bom)
            self.assertEqual(problems, [])
            text = "\n".join(lines)
            self.assertIn("using listed alternative SKU SLH0205", text)

    def test_slim_subset_thumb_module_passes(self):
        thumb_only = [r for r in _full_slim_rows(thumb_tip_sku="CBSST2-5")
                      if r["name"].startswith("thumb_")]
        with tempfile.TemporaryDirectory() as tmp:
            bom = Path(tmp) / "thumb_bom.csv"
            _write_bom(bom, thumb_only)
            lines, problems = check("slim", bom, subset=True)
            self.assertEqual(problems, [])
            self.assertIn("slim [subset]: 38 screws", lines[0])

    # --- Negative tests: real failure modes ---

    def test_reject_baseline_5mm_rotor_screw_in_slim(self):
        with tempfile.TemporaryDirectory() as tmp:
            bom = Path(tmp) / "bad_rotor.csv"
            _write_bom(bom, _full_slim_rows(rotor_sku="SNZCXS-M1.6-5"))
            _, problems = check("slim", bom)
            self.assertTrue(any("2.20 mm MAX" in p for p in problems), problems)

    def test_reject_nylon_patch_alk_on_slim_rotor(self):
        with tempfile.TemporaryDirectory() as tmp:
            bom = Path(tmp) / "alk.csv"
            _write_bom(bom, _full_slim_rows(rotor_sku="SNZCXS-M1.6-3-ALK"))
            _, problems = check("slim", bom)
            self.assertTrue(any("0.05 N*m" in p for p in problems), problems)

    def test_reject_azuma_eh0206_14_16_on_baseline_counterbores(self):
        with tempfile.TemporaryDirectory() as tmp:
            bom = Path(tmp) / "eh_bad.csv"
            _write_bom(bom, _full_baseline_rows(beam_sku="EH0214", seat_sku="EH0206", tip_sku="EH0216"))
            _, problems = check("baseline", bom)
            self.assertEqual(len(problems), 22)
            self.assertTrue(all("dk=4.0 mm" in p and "CAD redesign" in p for p in problems))

    def test_reject_iso4762_m16_in_slim_ear(self):
        rows = _full_slim_rows()
        for r in rows:
            if r["name"] == "index_mcp_ear_screw_1":
                r["sku"] = "ISO 4762 M1.6x4"
        with tempfile.TemporaryDirectory() as tmp:
            bom = Path(tmp) / "iso4762_m16.csv"
            _write_bom(bom, rows)
            _, problems = check("slim", bom)
            self.assertTrue(any("2.65x0.55 recess" in p for p in problems), problems)

    def test_reject_non_stainless_steel_slh_m2_5_on_slim_thumb_tip(self):
        with tempfile.TemporaryDirectory() as tmp:
            bom = Path(tmp) / "steel_tip.csv"
            _write_bom(bom, _full_slim_rows(thumb_tip_sku="SLH-M2-5"))
            _, problems = check("slim", bom)
            self.assertTrue(any("SKU differs: thumb_ip_tip_screw_1" in p for p in problems), problems)

    def test_reject_duplicate_names_and_count_mismatch(self):
        rows = _full_slim_rows()
        rows.append(dict(rows[1]))  # duplicate screw row
        rows = [r for r in rows if r["name"] != "palm_cuff_2_screw"]
        with tempfile.TemporaryDirectory() as tmp:
            bom = Path(tmp) / "dup.csv"
            _write_bom(bom, rows)
            _, problems = check("slim", bom)
            self.assertTrue(any("duplicate name" in p for p in problems), problems)
            self.assertTrue(any("S9 count 1" in p for p in problems), problems)

    @unittest.skipUnless(ACTUAL_BASELINE_BOM.exists(), "cache baseline BOM not present")
    def test_cross_variant_mismatch_fails(self):
        _, problems = check("slim", ACTUAL_BASELINE_BOM)
        self.assertGreater(len(problems), 100)

    def test_mockup_negative_wrong_18_count_and_missing_key(self):
        rows = [r for r in _valid_mockup_rows() if r["item"] != "2.5 mm hex key"]
        rows[0]["qty hand"] = 16
        rows[0]["qty with stand"] = 16
        with tempfile.TemporaryDirectory() as tmp:
            bom = Path(tmp) / "bad_mockup_18.csv"
            _write_bom(bom, rows, fieldnames=MOCKUP_FIELDS)
            _, problems = check("mockup", bom)
            self.assertTrue(any("M1 hand count 16, reference 17" in p for p in problems), problems)
            self.assertTrue(any("M1 with-stand count 16, reference 17" in p for p in problems), problems)
            self.assertTrue(any("missing 2.5 mm hex key" in p for p in problems), problems)

    def test_mockup_negative_swap_12_and_14_or_combined_5_9(self):
        # Case 1: swap M3x14 (0/4) and M3x12 (5/5)
        swapped = _valid_mockup_rows()
        swapped[1]["qty hand"], swapped[1]["qty with stand"] = 0, 4
        swapped[2]["qty hand"], swapped[2]["qty with stand"] = 5, 5
        with tempfile.TemporaryDirectory() as tmp:
            bom = Path(tmp) / "swap_12_14.csv"
            _write_bom(bom, swapped, fieldnames=MOCKUP_FIELDS)
            _, problems = check("mockup", bom)
            self.assertTrue(any("M2 hand count 0, reference 5" in p for p in problems), problems)
            self.assertTrue(any("M2s hand count 5, reference 0" in p for p in problems), problems)

        # Case 2: old combined M3x14 5/9 row without separate M2s M3x12 stand row
        combined = [r for r in _valid_mockup_rows() if "M3 x 12" not in r["item"]]
        combined[1]["qty with stand"] = 9
        with tempfile.TemporaryDirectory() as tmp:
            bom = Path(tmp) / "combined_5_9.csv"
            _write_bom(bom, combined, fieldnames=MOCKUP_FIELDS)
            _, problems = check("mockup", bom)
            self.assertTrue(any("M2 with-stand count 9, reference 5" in p for p in problems), problems)
            self.assertTrue(any("M2s with-stand count 0, reference 4" in p for p in problems), problems)

    def test_mockup_negative_stand_only_m3x12_misuse(self):
        # Putting stand-only M3x12 into the hand count (1/4) or dropping stand count (0/3) must fail
        for bad_hand, bad_stand, expected in [
            (1, 4, "M2s hand count 1, reference 0"),
            (0, 3, "M2s with-stand count 3, reference 4"),
            (0, 0, "invalid quantities for M3 x 12"),
        ]:
            rows = _valid_mockup_rows()
            rows[2]["qty hand"] = bad_hand
            rows[2]["qty with stand"] = bad_stand
            with tempfile.TemporaryDirectory() as tmp:
                bom = Path(tmp) / f"stand_{bad_hand}_{bad_stand}.csv"
                _write_bom(bom, rows, fieldnames=MOCKUP_FIELDS)
                _, problems = check("mockup", bom)
                self.assertTrue(any(expected in p for p in problems), (bad_hand, bad_stand, problems))

    def test_mockup_negative_washer_drift_and_din125(self):
        # Case 1: wrong washer count (e.g. 17 or 22 instead of 15)
        for bad_qty in (0, 14, 17, 22):
            rows = _valid_mockup_rows()
            rows[4]["qty hand"] = bad_qty
            rows[4]["qty with stand"] = bad_qty
            with tempfile.TemporaryDirectory() as tmp:
                bom = Path(tmp) / f"washer_{bad_qty}.csv"
                _write_bom(bom, rows, fieldnames=MOCKUP_FIELDS)
                _, problems = check("mockup", bom)
                if bad_qty == 0:
                    self.assertTrue(any("invalid quantities" in p for p in problems), problems)
                else:
                    self.assertTrue(any(f"M4 hand count {bad_qty}, reference 15" in p for p in problems), problems)

        # Case 2: substituting regular DIN 125 (OD 7.0) washer must be refused
        din125_rows = _valid_mockup_rows()
        din125_rows[4]["item"] = "DIN 125 M3 flat washer (3.2 x 7.0 x 0.50)"
        with tempfile.TemporaryDirectory() as tmp:
            bom = Path(tmp) / "din125.csv"
            _write_bom(bom, din125_rows, fieldnames=MOCKUP_FIELDS)
            _, problems = check("mockup", bom)
            self.assertTrue(any("unmapped mockup hardware item: DIN 125" in p for p in problems), problems)
            self.assertTrue(any("M4 hand count 0, reference 15" in p for p in problems), problems)

    def test_mockup_rejects_legacy_screw_set(self):
        with tempfile.TemporaryDirectory() as tmp:
            bom = Path(tmp) / "legacy_mockup.csv"
            _write_bom(
                bom,
                [
                    {"item": "M3 x 16 socket cap screw", "qty hand": 17, "qty with stand": 17, "used at": "x", "accept": ""},
                    {"item": "M3 x 12 socket cap screw", "qty hand": 5, "qty with stand": 9, "used at": "x", "accept": ""},
                    {"item": "M3 nylon insert locknut", "qty hand": 22, "qty with stand": 26, "used at": "x", "accept": ""},
                    {"item": "2.5 mm hex key", "qty hand": 1, "qty with stand": 1, "used at": "x", "accept": ""},
                ],
                fieldnames=MOCKUP_FIELDS,
            )
            _, problems = check("mockup", bom)
            self.assertEqual(sum("unmapped mockup hardware item" in p for p in problems), 3, problems)

    @unittest.skipUnless(ACTUAL_SLIM_BOM35_BOM.exists(), "bom35 412-part BOM not present")
    def test_actual_slim_bom35_412_bom_passes(self):
        lines, problems = check("slim", ACTUAL_SLIM_BOM35_BOM)
        self.assertEqual(problems, [])
        text = "\n".join(lines)
        self.assertIn("226 screws, 24 inserts", text)
        self.assertIn("motors 20", text)
        self.assertIn("print=15, machine=29 (incl. 4 board insulators), cast=2, buy=271, reference=95", text)
        self.assertIn("MEASURE: 80 x S2e (Rear ear screw): measured-only, screen 3.80-4.05 mm", text)
        self.assertIn("MEASURE: 2 x S5th (Thumb tip screw): measured-only, screen 4.80-5.10 mm", text)
        self.assertNotIn("UNKNOWN: 2 x S5th", text)
        self.assertIn("wrist_interposer", text)

    @unittest.skipUnless(ACTUAL_SLIM_BOM49_BOM.exists(), "bom49 412-part BOM not present")
    def test_actual_slim_bom49_412_bom_passes(self):
        lines, problems = check("slim", ACTUAL_SLIM_BOM49_BOM)
        self.assertEqual(problems, [])
        text = "\n".join(lines)
        self.assertIn("226 screws, 24 inserts", text)
        self.assertIn("motors 20", text)
        self.assertIn("print=15, machine=29 (incl. 4 board insulators), cast=2, buy=271, reference=95", text)
        self.assertIn("MEASURE: 80 x S2e (Rear ear screw): measured-only, screen 3.80-4.05 mm", text)
        self.assertIn("MEASURE: 8 x S4t (Finger tip screw): measured-only, screen 3.80-4.05 mm", text)
        self.assertIn("MEASURE: 2 x S5th (Thumb tip screw): measured-only, screen 4.80-5.10 mm", text)
        self.assertNotIn("UNKNOWN: 2 x S5th", text)
        self.assertIn("wrist_interposer", text)

    @unittest.skipUnless(ACTUAL_SLIM_BOM58_BOM.exists(), "bom58/p58 412-part BOM not present")
    def test_actual_slim_bom58_p58_412_bom_passes(self):
        lines, problems = check("slim", ACTUAL_SLIM_BOM58_BOM)
        self.assertEqual(problems, [])
        text = "\n".join(lines)
        self.assertIn("226 screws, 24 inserts", text)
        self.assertIn("motors 20", text)
        self.assertIn("print=15, machine=29 (incl. 4 board insulators), cast=2, buy=271, reference=95", text)
        self.assertIn("MEASURE: 80 x S2e (Rear ear screw): measured-only, screen 3.80-4.05 mm", text)
        self.assertIn("MEASURE: 8 x S4t (Finger tip screw): measured-only, screen 3.80-4.05 mm", text)
        self.assertIn("MEASURE: 2 x S5th (Thumb tip screw): measured-only, screen 4.80-5.10 mm", text)
        self.assertNotIn("UNKNOWN: 2 x S5th", text)
        self.assertIn("wrist_interposer", text)

    def test_live_cad_cheek_and_tip_throats_and_clean_docs(self):
        import sys
        if str(HAND20_DIR) not in sys.path:
            sys.path.insert(0, str(HAND20_DIR))
        from slim import links, tipshape
        self.assertAlmostEqual(links.FLOOR, 1.80, places=3)
        self.assertAlmostEqual(links.CHEEK_THROAT_R * 2.0, 3.04, places=3)
        self.assertAlmostEqual(tipshape.FINGER_TIP_CBORE_R * 2.0, 3.00, places=3)
        for doc in (HW_DIR / "README.md", HW_DIR / "CHECKLIST.md",
                    HW_DIR / "crosswalk.csv", HW_DIR / "sorting/README.md"):
            content = doc.read_text(encoding="utf-8")
            self.assertNotIn("<<<<<<<", content, str(doc))
            self.assertNotIn(">>>>>>>", content, str(doc))
            self.assertNotIn("print-review36", content, str(doc))
            self.assertNotIn("tip34", content, str(doc))

    def test_cli_exit_codes_and_malformed_csv(self):
        self.assertEqual(main(["mockup", str(REPO_MOCKUP_BOM)]), 0)
        with tempfile.TemporaryDirectory() as tmp:
            bad = Path(tmp) / "bad.csv"
            bad.write_text("col1,col2\na,b\n", encoding="utf-8")
            self.assertEqual(main(["slim", str(bad)]), 2)
        self.assertEqual(main(["invalid", "x.csv"]), 2)


if __name__ == "__main__":
    unittest.main()
