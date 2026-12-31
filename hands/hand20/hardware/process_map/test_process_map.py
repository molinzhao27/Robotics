#!/usr/bin/env python3
"""Lightweight regression tests for hardware/process_map/build_map.py."""
from __future__ import annotations

import csv
import hashlib
import json
import os
import tempfile
import unittest
from pathlib import Path

from hardware.process_map.build_map import (
    HAS_SURFACE_CHECK,
    PLATE_C_COVER_NAMES,
    PLATE_HISTORIC_PRE_C_COVER_NAMES,
    RETIRED_PLATE118_PIP_CLAMP_3MF_SHA256,
    RETIRED_PLATE_PIP_CLAMPS,
    WORKING_HAND_416_COVER_NAMES,
    bidirectional_surface_distance,
    build_process_map,
    main,
    write_outputs,
)

CACHE_ROOT = Path(os.environ["HAND20_CACHE"]) if os.environ.get("HAND20_CACHE") else None
MECH_DIR = (CACHE_ROOT / "snapshots/final-core93/out/slim/mechanism") if CACHE_ROOT else None
PRINT_LIB_V31 = (CACHE_ROOT / "print-library-v31") if CACHE_ROOT else None
PRINT_LIB_V32 = (CACHE_ROOT / "print-library-v32") if CACHE_ROOT else None
PRINT_LIB_V33 = (CACHE_ROOT / "print-library-v33") if CACHE_ROOT else None
PRINT_LIB_V27 = (CACHE_ROOT / "print-library-v27") if CACHE_ROOT else None
PEARL_DIR = (CACHE_ROOT / "snapshots/final-pearl141/out/slim/organic") if CACHE_ROOT else None
SEAM_DIR = (CACHE_ROOT / "snapshots/final-seam137/out/slim/balanced") if CACHE_ROOT else None
PLATE_REHEARSAL_DIR = (CACHE_ROOT / "opus-web/web150/exports4/mechanical") if CACHE_ROOT else None


def _write_synthetic_export(
    root: Path,
    *,
    include_plate: bool = False,
    plate_cover_names: set[str] | frozenset[str] | None = None,
    cup_process: str = "cast",
    cup_material: str = "Cast elastomer, nominal Shore A 40 soft warm white",
    guard_screw_sku: str | None = None,
    skeleton_sha: str = "7961ee5f" + "0" * 56,
    variant_name: str | None = None,
) -> None:
    if guard_screw_sku is None:
        guard_screw_sku = "ISO 14581 M2x8" if include_plate else "ISO 14581 M2x6"
    rows = [
        {"name": "palm_frame", "quantity": "1", "sku": "", "process": "print", "material": "PETG", "group": "palm", "link": "palm", "stl": "stl/palm_frame.stl"},
        {"name": "thumb_ip_pad", "quantity": "1", "sku": "", "process": "cast", "material": "Polyurethane elastomer, nominal Shore A 40", "group": "thumb", "link": "thumb_ip", "stl": "reference/thumb_ip_pad.stl"},
        {"name": "wrist_loom_band", "quantity": "1", "sku": "", "process": "cast", "material": "elastomer", "group": "palm", "link": "palm", "stl": "reference/wrist_loom_band.stl"},
        {"name": "index_mcp_link", "quantity": "1", "sku": "", "process": "machine", "material": "17-4PH H900 stainless steel", "group": "finger", "link": "index_mcp", "stl": "reference/index_mcp_link.stl"},
        {"name": "index_dip_link", "quantity": "1", "sku": "", "process": "machine", "material": "7075-T6 aluminium", "group": "finger", "link": "index_dip", "stl": "reference/index_dip_link.stl"},
        {"name": "palm_board_insulator_1", "quantity": "1", "sku": "", "process": "machine", "material": "PET sheet", "group": "palm", "link": "palm", "stl": "reference/palm_board_insulator_1.stl"},
        {"name": "drive_index_mcp_stator", "quantity": "1", "sku": "Mosrac J1506", "process": "buy", "material": "SUS304 / motor assembly", "group": "drive", "link": "index_mcp", "stl": "reference/drive_index_mcp_stator.stl"},
        {"name": "drive_index_mcp_rotor", "quantity": "1", "sku": "", "process": "reference", "material": "SUS304 output", "group": "drive", "link": "index_mcp", "stl": "reference/drive_index_mcp_rotor.stl"},
        {"name": "drive_index_mcp_contacts", "quantity": "1", "sku": "", "process": "reference", "material": "plated copper (assumed)", "group": "drive", "link": "index_mcp", "stl": "reference/drive_index_mcp_contacts.stl"},
        {"name": "palm_guard_1_screw", "quantity": "1", "sku": guard_screw_sku, "process": "buy", "material": "Steel", "group": "palm", "link": "palm", "stl": ""},
        {"name": "palm_guard_1_insert", "quantity": "1", "sku": "RX-M2x4", "process": "buy", "material": "Brass", "group": "palm", "link": "palm", "stl": ""},
        {"name": "wrist_interposer", "quantity": "1", "sku": "", "process": "buy", "material": "FR-4", "group": "electronics", "link": "palm", "stl": ""},
        {"name": "interposer_j1", "quantity": "1", "sku": "", "process": "reference", "material": "connector keepout", "group": "electronics", "link": "palm", "stl": ""},
        {"name": "tap_index_mcp", "quantity": "1", "sku": "", "process": "reference", "material": "insulated tap envelope", "group": "electronics", "link": "index_mcp", "stl": ""},
        {"name": "loom_j1", "quantity": "1", "sku": "", "process": "reference", "material": "four loose insulated wires", "group": "electronics", "link": "palm", "stl": ""},
    ]
    if include_plate:
        names = sorted(plate_cover_names if plate_cover_names is not None else PLATE_C_COVER_NAMES)
        for pname in names:
            if pname.endswith("_dip_cup"):
                proc = cup_process
                mat = cup_material
                stl_dir = "reference" if proc == "cast" else "stl"
            elif pname in ("plate_palm_grip", "plate_thumb_ip_shell"):
                proc = "print"
                mat = "TPU 95A"
                stl_dir = "stl"
            else:
                proc = "print"
                mat = "PETG"
                stl_dir = "stl"
            rows.append({
                "name": pname, "quantity": "1", "sku": "", "process": proc,
                "material": mat, "group": "cover", "link": "palm" if pname in ("plate_shield", "plate_palm", "plate_palm_grip") else "finger",
                "stl": f"{stl_dir}/{pname}.stl",
            })
    with (root / "bom.csv").open("w", newline="", encoding="utf-8") as stream:
        w = csv.DictWriter(stream, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)

    parts = []
    for r in rows:
        meta = {}
        if r["name"].endswith("_rotor"):
            meta = {"role": "rotor", "included_in": "drive_index_mcp_stator"}
        elif r["name"].endswith("_contacts"):
            meta = {"role": "contacts", "included_in": "drive_index_mcp_stator"}
        elif r["name"].startswith("interposer_j"):
            meta = {"role": "wrist"}
        elif r["name"].startswith("tap_"):
            meta = {"role": "rear tap"}
        elif r["name"].startswith("loom_"):
            meta = {"role": "loom"}
        parts.append({
            "name": r["name"],
            "process": r["process"],
            "material": r["material"],
            "stl_sha256": "a" * 64,
            "triangles": 100,
            "volume_mm3": 100.0,
            "meta": meta,
        })
    (root / "manifest.json").write_text(
        json.dumps({
            "variant": variant_name or ("mechanical" if include_plate else "mechanism"),
            "skeleton_sha256": skeleton_sha,
            "parts": parts,
        }),
        encoding="utf-8",
    )


class TestProcessMap(unittest.TestCase):
    def test_wrist_loom_band_separated_from_cast_thumb_pad_and_missing_tooling_hold(self):
        with tempfile.TemporaryDirectory() as tmp:
            bare_dir = Path(tmp) / "bare"
            bare_dir.mkdir()
            _write_synthetic_export(bare_dir, include_plate=False)
            res = build_process_map(bare_dir)
            sp = res["unambiguous_splits"]
            self.assertEqual(sp["unmapped_rows"], 0)
            self.assertEqual(sp["cast_elastomer_thumb_pad"], 1)
            self.assertEqual(sp["open_lashing_envelopes"], 1)

            band = next(r for r in res["records"] if r["instance_id"] == "wrist_loom_band")
            pad = next(r for r in res["records"] if r["instance_id"] == "thumb_ip_pad")
            pcb = next(r for r in res["records"] if r["instance_id"] == "wrist_interposer")

            self.assertEqual(band["method_category"], "open_lashing_envelope")
            self.assertEqual(band["library_3mf_status"], "ENVELOPE_ONLY_NO_FIXTURE")
            self.assertIn("open 2.5x1 mm lashing", band["hold_reason"].lower())
            self.assertIn("never a cast closed ring", band["hold_reason"].lower())
            self.assertEqual(pad["method_category"], "cast_elastomer_thumb_pad")
            self.assertEqual(pad["library_3mf_status"], "MISSING_TOOLING_HOLD")
            self.assertIn("KiCad 9 routed P0 candidate", pcb["sku_or_candidate"])

            out_dir = Path(tmp) / "out"
            write_outputs(res, out_dir)
            for fname in ("process_map.csv", "summary.json", "REPORT.md"):
                txt = (out_dir / fname).read_text(encoding="utf-8")
                self.assertNotIn("/Users/", txt, fname)
                self.assertNotIn("/.cache/", txt, fname)

    def test_negative_stale_branch_and_dummy_screw_swaps_fail_loudly(self):
        with tempfile.TemporaryDirectory() as tmp:
            bare = Path(tmp) / "bare"
            stale_pearl = Path(tmp) / "stale_pearl"
            bad_plate = Path(tmp) / "bad_plate"
            bad_seam = Path(tmp) / "bad_seam"
            for d in (bare, stale_pearl, bad_plate, bad_seam):
                d.mkdir()
            _write_synthetic_export(bare, include_plate=False)
            # 1. Stale/different branch skeleton_sha256
            _write_synthetic_export(stale_pearl, include_plate=False, skeleton_sha="deadbeef" * 8, variant_name="organic")
            # 2. Plate with plate_shield but stale M2x6 guard screw
            _write_synthetic_export(bad_plate, include_plate=True, guard_screw_sku="ISO 14581 M2x6", variant_name="mechanical")
            # 3. Non-Plate Seam erroneously carrying M2x8 guard screw
            _write_synthetic_export(bad_seam, include_plate=False, guard_screw_sku="ISO 14581 M2x8", variant_name="balanced")

            res = build_process_map(
                bare,
                variant_dirs={"pearl": stale_pearl, "plate": bad_plate, "seam": bad_seam},
            )
            self.assertTrue(any("STALE_OR_DIFFERENT_BRANCH" in c for c in res["variant_conflicts"]), res["variant_conflicts"])
            self.assertEqual(sum("SCREW_SWAP_CONFLICT" in c for c in res["variant_conflicts"]), 2, res["variant_conflicts"])

            rc = main([
                "--mech-dir", str(bare),
                "--variant-dir", f"plate={bad_plate}",
                "--out", str(Path(tmp) / "out"),
            ])
            self.assertEqual(rc, 1)

    def test_negative_missing_actual_files_raises(self):
        with tempfile.TemporaryDirectory() as tmp:
            empty = Path(tmp) / "empty"
            empty.mkdir()
            with self.assertRaises(FileNotFoundError):
                build_process_map(empty)

    def test_negative_unmapped_row_returns_nonzero(self):
        with tempfile.TemporaryDirectory() as tmp:
            d = Path(tmp) / "bad"
            d.mkdir()
            _write_synthetic_export(d, include_plate=False)
            with (d / "bom.csv").open("a", newline="", encoding="utf-8") as stream:
                csv.writer(stream).writerow(["mystery_part", "1", "", "unknown_proc", "mystery", "g", "l", ""])
            rc = main(["--mech-dir", str(d), "--out", str(Path(tmp) / "out")])
            self.assertEqual(rc, 1)

    @unittest.skipUnless(HAS_SURFACE_CHECK, "trimesh/scipy not available")
    def test_bidirectional_surface_check_accepts_rotated_and_rejects_perturbed(self):
        import numpy as np
        import trimesh

        box = trimesh.creation.box(extents=(10.0, 20.0, 30.0))
        rot = trimesh.transformations.rotation_matrix(np.deg2rad(90.0), [0, 0, 1])
        trans = trimesh.transformations.translation_matrix([15.0, -7.0, 4.0])
        box_rot = box.copy()
        box_rot.apply_transform(trans @ rot)
        same = bidirectional_surface_distance(box, box_rot, sample_count=600)
        self.assertLessEqual(same["bidir_max_mm"], 0.001)

        box_bad = trimesh.creation.box(extents=(10.0, 20.0, 31.0))
        diff = bidirectional_surface_distance(box, box_bad, sample_count=600)
        self.assertGreater(diff["bidir_max_mm"], 0.40)

    def test_small_taps_7075_vs_17_4ph_split_no_blanket_yamawa_on_h900(self):
        with tempfile.TemporaryDirectory() as tmp:
            bare = Path(tmp) / "bare"
            bare.mkdir()
            _write_synthetic_export(bare, include_plate=False)
            res = build_process_map(bare)
            h900 = next(r for r in res["records"] if r["instance_id"] == "index_mcp_link")
            al7075 = next(r for r in res["records"] if r["instance_id"] == "index_dip_link")
            self.assertIn("drop Yamawa SP / OSG OTT for H900", h900["hold_reason"])
            self.assertIn("shop to propose", h900["hold_reason"])
            self.assertIn("3.50-4.10", al7075["hold_reason"])
            self.assertIn("mask before anodise", al7075["hold_reason"])

    def test_v32_blacklisted_digests_rejected_in_8e_and_10c(self):
        from hardware.process_map.build_map import FORBIDDEN_3MF_DIGESTS, index_print_library

        for prefix in ("087fb23643af", "b5e6e39c", "a4ffeeae", "17e96476", "2246320b"):
            self.assertTrue(
                any(k.startswith(prefix) for k in FORBIDDEN_3MF_DIGESTS),
                f"Missing v32 blacklisted digest prefix {prefix}",
            )
        # Verify tooling kit blacklist enforcement (e.g., 10c-cast173-specimen-molds)
        with tempfile.TemporaryDirectory() as tmp:
            lib = Path(tmp) / "lib"
            d10c = lib / "10c-cast173-specimen-molds"
            d10c.mkdir(parents=True)
            dummy = d10c / "bad.3mf"
            dummy.write_bytes(b"fake")
            bad_sha = hashlib.sha256(b"fake").hexdigest()
            FORBIDDEN_3MF_DIGESTS[bad_sha] = "synthetic failed cast173 test"
            try:
                _, hits = index_print_library(lib)
                self.assertTrue(any("BLACKLISTED_3MF_DIGEST" in h and "10c-cast173-specimen-molds/bad.3mf" in h for h in hits), hits)
            finally:
                FORBIDDEN_3MF_DIGESTS.pop(bad_sha, None)

    def test_option_c_443_plate_identities_and_same_count_wrong_part_rejection(self):
        self.assertEqual(len(PLATE_C_COVER_NAMES), 31)
        self.assertEqual(len(PLATE_HISTORIC_PRE_C_COVER_NAMES), 34)
        self.assertEqual(len(RETIRED_PLATE_PIP_CLAMPS), 3)
        self.assertIn("plate_little_mcp_clamp", PLATE_C_COVER_NAMES)
        self.assertTrue(PLATE_C_COVER_NAMES.isdisjoint(RETIRED_PLATE_PIP_CLAMPS))

        with tempfile.TemporaryDirectory() as tmp:
            bare = Path(tmp) / "bare"
            bare.mkdir()
            _write_synthetic_export(bare, include_plate=False, skeleton_sha="a3af3118" + "0" * 56)

            # 1. Exact Option C 31 surviving identities pass cleanly (0 conflicts)
            plate_ok = Path(tmp) / "plate_c_ok"
            plate_ok.mkdir()
            _write_synthetic_export(
                plate_ok, include_plate=True, plate_cover_names=PLATE_C_COVER_NAMES,
                skeleton_sha="a3af3118" + "0" * 56,
            )
            res_ok = build_process_map(bare, variant_dirs={"plate": plate_ok}, plate_revision="option_c")
            self.assertEqual(res_ok["variant_conflicts"], [])
            vd = res_ok["variant_deltas"][0]
            self.assertEqual(vd["added_over_412_core"], 31)
            self.assertEqual(vd["delta_counts"]["printed"], 27)
            self.assertEqual(vd["delta_counts"]["soft_cast"], 4)
            self.assertEqual(vd["plate_revision"], "option_c")
            self.assertEqual(vd["release_state"], "INTEGRATED_CANDIDATE_HOLD")
            drows = {r["instance_id"]: r for r in vd["delta_rows"]}
            for f in ("index", "middle", "ring", "little"):
                self.assertEqual(drows[f"plate_{f}_dip_cup"]["library_status"], "CAST_MOLD_REVIEWED_UNVALIDATED_HOLD")
                self.assertIn("reference/", drows[f"plate_{f}_dip_cup"]["kit_or_3mf_location"])
                self.assertNotIn("TPU", drows[f"plate_{f}_dip_cup"]["kit_or_3mf_location"])
            self.assertEqual(drows["plate_thumb_ip_shell"]["bom_process"], "print")

            # 1b. Negative: Option C Plate with contradictory printed TPU 95A on finger cups MUST FAIL CLOSED
            plate_bad_cup = Path(tmp) / "plate_c_bad_cup"
            plate_bad_cup.mkdir()
            _write_synthetic_export(
                plate_bad_cup, include_plate=True, plate_cover_names=PLATE_C_COVER_NAMES,
                cup_process="print", cup_material="TPU 95A",
                skeleton_sha="a3af3118" + "0" * 56,
            )
            res_bad_cup = build_process_map(bare, variant_dirs={"plate": plate_bad_cup}, plate_revision="option_c")
            self.assertTrue(any("CUP_PROCESS_MATERIAL_CONFLICT" in c for c in res_bad_cup["variant_conflicts"]), res_bad_cup["variant_conflicts"])

            # 1c. Working hand (416 = 412 bare + 4 cast contact cups ONLY, bare M2x6 guard screws, thumb_ip_pad kept)
            working_ok = Path(tmp) / "working_416"
            working_ok.mkdir()
            _write_synthetic_export(
                working_ok, include_plate=True, plate_cover_names=WORKING_HAND_416_COVER_NAMES,
                guard_screw_sku="ISO 14581 M2x6", variant_name="working",
                skeleton_sha="a3af3118" + "0" * 56,
            )
            res_w_ok = build_process_map(bare, variant_dirs={"working": working_ok}, plate_revision="option_c")
            self.assertEqual(res_w_ok["variant_conflicts"], [])
            wd = res_w_ok["variant_deltas"][0]
            self.assertEqual(wd["added_over_412_core"], 4)
            self.assertEqual(wd["delta_counts"]["soft_cast"], 4)
            self.assertEqual(wd["delta_counts"]["printed"], 0)
            self.assertEqual(wd["release_state"], "WORKING_HAND_416_HOLD")

            # Negative: 416 working hand with M2x8 guard screws or extra panel MUST FAIL CLOSED
            working_bad_screw = Path(tmp) / "working_bad_screw"
            working_bad_screw.mkdir()
            _write_synthetic_export(
                working_bad_screw, include_plate=True, plate_cover_names=WORKING_HAND_416_COVER_NAMES,
                guard_screw_sku="ISO 14581 M2x8", variant_name="working",
                skeleton_sha="a3af3118" + "0" * 56,
            )
            res_w_screw = build_process_map(bare, variant_dirs={"working": working_bad_screw}, plate_revision="option_c")
            self.assertTrue(any("SCREW_SWAP_CONFLICT" in c for c in res_w_screw["variant_conflicts"]), res_w_screw["variant_conflicts"])

            working_bad_part = Path(tmp) / "working_bad_part"
            working_bad_part.mkdir()
            _write_synthetic_export(
                working_bad_part, include_plate=True,
                plate_cover_names=(set(WORKING_HAND_416_COVER_NAMES) - {"plate_little_dip_cup"}) | {"plate_shield"},
                guard_screw_sku="ISO 14581 M2x6", variant_name="working",
                skeleton_sha="a3af3118" + "0" * 56,
            )
            res_w_part = build_process_map(bare, variant_dirs={"working": working_bad_part}, plate_revision="option_c")
            self.assertTrue(any("WORKING_HAND_IDENTITY_MISMATCH" in c for c in res_w_part["variant_conflicts"]), res_w_part["variant_conflicts"])

            # 2. Same-count-wrong-part (still 31 parts, but swaps surviving plate_little_mcp_clamp for retired plate_index_pip_clamp) -> MUST FAIL CLOSED
            swapped_pip = (set(PLATE_C_COVER_NAMES) - {"plate_little_mcp_clamp"}) | {"plate_index_pip_clamp"}
            self.assertEqual(len(swapped_pip), 31)
            plate_bad_pip = Path(tmp) / "plate_c_bad_pip"
            plate_bad_pip.mkdir()
            _write_synthetic_export(
                plate_bad_pip, include_plate=True, plate_cover_names=swapped_pip,
                skeleton_sha="a3af3118" + "0" * 56,
            )
            res_bad_pip = build_process_map(bare, variant_dirs={"plate": plate_bad_pip}, plate_revision="option_c")
            self.assertTrue(any("RETIRED_PIP_CLAMP_PRESENT" in c for c in res_bad_pip["variant_conflicts"]), res_bad_pip["variant_conflicts"])
            self.assertTrue(any("PLATE_IDENTITY_MISMATCH" in c and "plate_little_mcp_clamp" in c for c in res_bad_pip["variant_conflicts"]), res_bad_pip["variant_conflicts"])

            # 3. Same-count-wrong-part with non-retired bogus part -> MUST FAIL CLOSED
            swapped_bogus = (set(PLATE_C_COVER_NAMES) - {"plate_index_dip_nail"}) | {"plate_bogus_extra"}
            self.assertEqual(len(swapped_bogus), 31)
            plate_bad_bogus = Path(tmp) / "plate_c_bad_bogus"
            plate_bad_bogus.mkdir()
            _write_synthetic_export(
                plate_bad_bogus, include_plate=True, plate_cover_names=swapped_bogus,
                skeleton_sha="a3af3118" + "0" * 56,
            )
            res_bad_bogus = build_process_map(bare, variant_dirs={"plate": plate_bad_bogus}, plate_revision="option_c")
            self.assertTrue(any("PLATE_IDENTITY_MISMATCH" in c and "plate_bogus_extra" in c for c in res_bad_bogus["variant_conflicts"]), res_bad_bogus["variant_conflicts"])

            # 4. Mixed release: 34-part historic pre-C manifest rejected under default option_c, and 31-part option_c rejected under historic_pre_c
            plate_34 = Path(tmp) / "plate_pre_c_34"
            plate_34.mkdir()
            _write_synthetic_export(
                plate_34, include_plate=True, plate_cover_names=PLATE_HISTORIC_PRE_C_COVER_NAMES,
                skeleton_sha="a3af3118" + "0" * 56,
            )
            res_mix_1 = build_process_map(bare, variant_dirs={"plate": plate_34}, plate_revision="option_c")
            self.assertTrue(any("RETIRED_PIP_CLAMP_PRESENT" in c for c in res_mix_1["variant_conflicts"]), res_mix_1["variant_conflicts"])
            res_mix_2 = build_process_map(bare, variant_dirs={"plate": plate_ok}, plate_revision="historic_pre_c")
            self.assertTrue(any("PLATE_IDENTITY_MISMATCH" in c for c in res_mix_2["variant_conflicts"]), res_mix_2["variant_conflicts"])

            # 5. Matching historic_pre_c archive passes ONLY when explicitly marked historic_pre_c and is stamped HISTORIC_PRE_C_ARCHIVE_446
            res_hist = build_process_map(bare, variant_dirs={"plate": plate_34}, plate_revision="historic_pre_c")
            self.assertEqual(res_hist["variant_conflicts"], [])
            self.assertEqual(res_hist["variant_deltas"][0]["release_state"], "HISTORIC_PRE_C_ARCHIVE_446")

    def test_medial_overlay_manifest_stl_path_safe_lookup_and_negative_controls(self):
        from gloves.mechanical.medial_overlay import _manifest_stl_path

        with tempfile.TemporaryDirectory() as tmp:
            exp = Path(tmp) / "exp"
            (exp / "reference").mkdir(parents=True)
            (exp / "stl").mkdir(parents=True)
            cup_file = exp / "reference" / "plate_middle_dip_cup.stl"
            nail_file = exp / "stl" / "plate_middle_dip_nail.stl"
            cup_file.write_text("solid cup\nendsolid cup\n", encoding="utf-8")
            nail_file.write_text("solid nail\nendsolid nail\n", encoding="utf-8")
            (exp / "manifest.json").write_text(json.dumps({
                "parts": [
                    {"name": "plate_middle_dip_cup", "stl": "reference/plate_middle_dip_cup.stl"},
                    {"name": "plate_middle_dip_nail", "stl": "stl/plate_middle_dip_nail.stl"},
                    {"name": "evil_traversal", "stl": "../outside.stl"},
                    {"name": "evil_abs", "stl": "/etc/passwd"},
                    {"name": "missing_file", "stl": "reference/does_not_exist.stl"},
                ]
            }), encoding="utf-8")

            self.assertEqual(_manifest_stl_path(exp, "plate_middle_dip_cup"), cup_file.resolve())
            self.assertEqual(_manifest_stl_path(exp, "plate_middle_dip_nail"), nail_file.resolve())
            with self.assertRaises(ValueError):
                _manifest_stl_path(exp, "evil_traversal")
            with self.assertRaises(ValueError):
                _manifest_stl_path(exp, "evil_abs")
            with self.assertRaises(FileNotFoundError):
                _manifest_stl_path(exp, "missing_file")
            with self.assertRaises(KeyError):
                _manifest_stl_path(exp, "plate_nonexistent")

    @unittest.skipUnless(
        MECH_DIR is not None and MECH_DIR.exists()
        and PRINT_LIB_V33 is not None and PRINT_LIB_V33.exists()
        and PEARL_DIR is not None and PEARL_DIR.exists()
        and SEAM_DIR is not None and SEAM_DIR.exists()
        and PLATE_REHEARSAL_DIR is not None and PLATE_REHEARSAL_DIR.exists(),
        "HAND20_CACHE with final-core93, print-library-v33, and skin snapshots not set",
    )
    def test_real_412_core_and_all_skins_reconciled_with_print_library_v33(self):
        # 1. Stale print-library-v27, v31 (retired 172), and v32 (retired seam-nails116) must fail due to blacklisted digests
        if PRINT_LIB_V27 is not None and PRINT_LIB_V27.exists():
            res_v27 = build_process_map(MECH_DIR, PRINT_LIB_V27, require_final_palm=True, plate_revision="historic_pre_c")
            self.assertTrue(any("BLACKLISTED_3MF_DIGEST" in c for c in res_v27["core_conflicts"]), res_v27["core_conflicts"])
        if PRINT_LIB_V31 is not None and PRINT_LIB_V31.exists():
            res_v31 = build_process_map(MECH_DIR, PRINT_LIB_V31, require_final_palm=True, plate_revision="historic_pre_c")
            self.assertTrue(
                any("BLACKLISTED_3MF_DIGEST" in c and "087fb23643af" in c for c in res_v31["core_conflicts"]),
                res_v31["core_conflicts"],
            )
        if PRINT_LIB_V32 is not None and PRINT_LIB_V32.exists():
            res_v32 = build_process_map(MECH_DIR, PRINT_LIB_V32, require_final_palm=True, plate_revision="historic_pre_c")
            self.assertTrue(any("BLACKLISTED_3MF_DIGEST" in c for c in res_v32["core_conflicts"]), res_v32["core_conflicts"])

        # 2. Under default option_c mode, pre-C print-library-v33 (containing plate118 a1fb6ab9957a) + 446-part Plate MUST FAIL CLOSED
        res_mixed = build_process_map(
            MECH_DIR,
            PRINT_LIB_V33,
            reviews_root=CACHE_ROOT,
            require_final_palm=True,
            variant_dirs={"plate": PLATE_REHEARSAL_DIR},
            rehearsal_variants={"plate"},
            plate_revision="option_c",
        )
        self.assertTrue(
            any("BLACKLISTED_3MF_DIGEST" in c and RETIRED_PLATE118_PIP_CLAMP_3MF_SHA256[:12] in c for c in res_mixed["core_conflicts"]),
            res_mixed["core_conflicts"],
        )
        self.assertTrue(
            any("RETIRED_PIP_CLAMP_PRESENT" in c for c in res_mixed["variant_conflicts"]),
            res_mixed["variant_conflicts"],
        )

        # 3. Matching historic pre-C archive (final-core93 + print-library-v33 + pre-C 446 Plate) passes ONLY under explicit plate_revision="historic_pre_c"
        res = build_process_map(
            MECH_DIR,
            PRINT_LIB_V33,
            reviews_root=CACHE_ROOT,
            require_final_palm=True,
            variant_dirs={
                "pearl": PEARL_DIR,
                "seam": SEAM_DIR,
                "plate": PLATE_REHEARSAL_DIR,
            },
            rehearsal_variants={"plate"},
            plate_revision="historic_pre_c",
        )
        self.assertEqual(res["total_bom_instances"], 412)
        self.assertEqual(res["core_conflicts"], [])
        self.assertEqual(res["variant_conflicts"], [])
        self.assertEqual(len(res["hash_matched_prints"]), 15)

        # Verify palm_frame + 4c-thumb-stencil-aid + 4d-opposition-wire-jig + 10c-cast173-specimen-molds hashes
        palm_rec = next(c for c in res["hash_matched_prints"] if c["name"] == "palm_frame")
        self.assertEqual(palm_rec["project_sha256"][:12], "99e8b6317ed2")
        self.assertTrue(res["tooling_crosslinks"]["palm_insert_coupons"]["present"])
        self.assertEqual(res["tooling_crosslinks"]["palm_insert_coupons"]["sha256_12"], "810efbbc9dc5")

        sa = res["tooling_crosslinks"]["thumb_stencil_aid"]
        self.assertTrue(sa["present"])
        self.assertEqual(sa["sha256_12"], "8602f9d572a3")
        self.assertEqual(sa["status"], "PRESENT_UNPRINTED_HOLD")
        self.assertEqual(sa["companion_files_sha256_12"]["4c-thumb-stencil-aid/thumb_stencil_mask_1to1.pdf"], "a73fdf10a060")
        self.assertEqual(sa["companion_files_sha256_12"]["4c-thumb-stencil-aid/thumb_stencil_mask_1to1.dxf"], "f36a3b2c08c3")
        self.assertEqual(sa["companion_files_sha256_12"]["4c-thumb-stencil-aid/thumb_stencil_mask_1to1.svg"], "716326113ce2")

        opp = res["tooling_crosslinks"]["opposition_wire_jig"]
        self.assertTrue(opp["present"])
        self.assertEqual(opp["sha256_12"], "0772140c63be")
        self.assertEqual(opp["status"], "PRESENT_UNPRINTED_HOLD")
        self.assertIn("WIRE HEIGHT & ROUTE ON HOLD", opp["purpose"])

        sm = res["tooling_crosslinks"]["cast173_specimen_molds"]
        self.assertTrue(sm["present"])
        self.assertEqual(sm["sha256_12"], "2cc652d95726")
        self.assertEqual(sm["status"], "PRESENT_UNPRINTED_HOLD")
        self.assertIn("NOT production cups", sm["purpose"])
        self.assertEqual(
            sm["companion_files_sha256_12"]["10c-cast173-specimen-molds/cast173-index-unpowered-mold-3pcs_PETG_L0.12_arachne65.3mf"],
            "2cc652d95726",
        )
        self.assertEqual(
            sm["companion_files_sha256_12"]["10c-cast173-specimen-molds/cast173-middle-unpowered-mold-3pcs_PETG_L0.08_a60_f15_t25.3mf"],
            "bdd607a81aae",
        )
        self.assertEqual(
            sm["companion_files_sha256_12"]["10c-cast173-specimen-molds/cast173-ring-unpowered-mold-3pcs_PETG_L0.12_arachne65.3mf"],
            "6f36414dfc47",
        )
        self.assertEqual(
            sm["companion_files_sha256_12"]["10c-cast173-specimen-molds/cast173-little-unpowered-mold-3pcs_PETG_L0.12_stock.3mf"],
            "6a71a45a1f6b",
        )

        # Verify historic pre-C Plate archive: 30/34 sliced in v32, explicitly labeled HISTORIC_PRE_C_ARCHIVE_REHEARSAL_446
        vmap = {vd["variant"]: vd for vd in res["variant_deltas"]}
        self.assertEqual(vmap["plate"]["release_state"], "HISTORIC_PRE_C_ARCHIVE_REHEARSAL_446")
        self.assertEqual(vmap["plate"]["added_over_412_core"], 34)
        self.assertEqual(vmap["plate"]["printed_sliced_in_library"], 30)
        self.assertEqual(len(vmap["plate"]["printed_unsliced_names"]), 4)
        drows = {r["instance_id"]: r for r in vmap["plate"]["delta_rows"]}
        self.assertIn("8d-thumb-asymmetric-trial/retainer166-c1-thumb-hood-side-xpos-down_TPU95A_L0.16_snug45.3mf", drows["plate_thumb_ip_shell"]["kit_or_3mf_location"])
        self.assertIn("no adhesive selected", drows["plate_thumb_ip_shell"]["requirement_mode"].lower())
        self.assertIn("0.8 mm bridge", drows["plate_thumb_ip_shell"]["requirement_mode"].lower())
        self.assertIn("8d-thumb-asymmetric-trial/thumbpack163-nail-cuticle-down_PETG_L0.08_arachne65.3mf", drows["plate_thumb_ip_nail"]["kit_or_3mf_location"])
        for f in ("index", "middle", "ring", "little"):
            self.assertIn("8e-plate-four-finger-nails/plate179-thick179-4nails-cuticle-down_PETG_L0.08_a60_f15_t25.3mf", drows[f"plate_{f}_dip_nail"]["kit_or_3mf_location"])
            self.assertEqual(drows[f"plate_{f}_dip_cup"]["library_status"], "PENDING_CAST_MOLD_HOLD")
            self.assertIn("ON HOLD", drows[f"plate_{f}_dip_cup"]["kit_or_3mf_location"])
            self.assertIn("NOT production cups", drows[f"plate_{f}_dip_cup"]["kit_or_3mf_location"])

        # Verify exact 8e thick179 3MF digest (02677d7f8432) directly via index_print_library (historic_pre_c)
        from hardware.process_map.build_map import index_print_library
        lib_idx, lib_hits = index_print_library(PRINT_LIB_V33, plate_revision="historic_pre_c")
        self.assertEqual(lib_hits, [])
        for f in ("index", "middle", "ring", "little"):
            self.assertEqual(lib_idx[f"plate_{f}_dip_nail"]["project_sha256"][:12], "02677d7f8432")

        with tempfile.TemporaryDirectory() as tmp:
            out_dir = Path(tmp) / "out"
            write_outputs(res, out_dir)
            for fname in ("process_map.csv", "variant_deltas.csv", "summary.json", "REPORT.md"):
                txt = (out_dir / fname).read_text(encoding="utf-8")
                self.assertNotIn("/Users/", txt, fname)
                self.assertNotIn("/.cache/", txt, fname)


if __name__ == "__main__":
    unittest.main()
