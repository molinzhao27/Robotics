"""python3 -m unittest delivery/test_restore_print.py    (in hands/hand20)

Tests restoring a reviewed print library from an already-extracted release folder
without touching any real cache or overwriting existing directories.
"""
import hashlib
import json
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import check  # noqa: E402
import library  # noqa: E402
import restore_print  # noqa: E402
from test_delivery import HOME, PLATE, archive, put  # noqa: E402


def digest(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def make_print_library(root: Path, *, title="HAND20 print kits (v25)", extra_files: dict[str, bytes | str] | None = None):
    """Write a minimal valid print-library folder with MANIFEST.json and SHA256SUMS."""
    files = {
        "index.html": '<!doctype html><p><a href="../index.html">Home</a> <a href="1-test/index.html">Kit</a></p>',
        "1-test/index.html": '<!doctype html><p><a href="../index.html">Back</a> <a href="plate.3mf">3MF</a></p>',
        "size-check/hand20-size-check-A4.pdf": b"%PDF-1.7\n%fresh-a4\n",
        "size-check/hand20-size-check-Letter.pdf": b"%PDF-1.7\n%fresh-letter\n",
    }
    if extra_files:
        files.update(extra_files)
    for rel, content in files.items():
        put(root, rel, content)
    archive(root / "1-test/plate.3mf", {"3D/3dmodel.model": "<model/>"})
    asset_rels = [r for r in sorted(files) if not r.endswith(".html")] + ["1-test/plate.3mf"]
    manifest = {
        "schema": library.SCHEMA,
        "title": title,
        "held_back": [],
        "kits": [{"id": "1-test", "title": "Test", "page": "1-test/index.html", "summary": "ok",
                  "baseline": False, "status": ["Sliced, not printed"], "projects": [], "stl": 0}],
        "files": [{"path": rel, "source": f"cache:{rel}", "sha256": digest(root / rel)} for rel in sorted(set(asset_rels))],
    }
    put(root, "MANIFEST.json", json.dumps(manifest, indent=1) + "\n")
    sums = "".join(
        f"{digest(p)}  {p.relative_to(root).as_posix()}\n"
        for p in sorted(root.rglob("*"))
        if p.is_file() and p.name != "SHA256SUMS"
    )
    put(root, "SHA256SUMS", sums)


class RestorePrintTests(unittest.TestCase):
    def setUp(self):
        td = tempfile.TemporaryDirectory()
        self.addCleanup(td.cleanup)
        self.top = Path(td.name).resolve()
        self.release = self.top / "extracted-release"
        self.src = self.release / "dist/print"
        make_print_library(self.src)

    def test_verify_and_restore_clean_release(self):
        dest = self.top / "fresh-clone/dist/print"
        errs, warns = restore_print.restore_print_dir(self.release, dest)
        self.assertEqual((errs, warns), ([], []))
        self.assertTrue((dest / "1-test/plate.3mf").is_file())
        self.assertEqual((dest / "SHA256SUMS").read_bytes(), (self.src / "SHA256SUMS").read_bytes())

    def test_refuses_overwrite_existing_destination(self):
        dest = self.top / "existing"
        put(dest, "keep.txt", "do not clobber")
        errs, _ = restore_print.restore_print_dir(self.release, dest)
        self.assertTrue(any("already exists" in e for e in errs), errs)
        self.assertEqual((dest / "keep.txt").read_text(), "do not clobber")

    def test_refuses_missing_file_unlisted_extra_and_manifest_drift(self):
        # Missing file listed in SHA256SUMS
        (self.src / "1-test/plate.3mf").unlink()
        errs, _ = restore_print.verify_print_dir(self.release)
        self.assertTrue(any("missing file" in e for e in errs), errs)
        # Re-create and add an unlisted extra file
        make_print_library(self.src)
        put(self.src, "1-test/sneaky.txt", "extra")
        errs, _ = restore_print.verify_print_dir(self.release)
        self.assertTrue(any("unlisted file" in e for e in errs), errs)
        (self.src / "1-test/sneaky.txt").unlink()
        # Manifest drift (SHA256SUMS matches disk, but MANIFEST.json has stale digest)
        mf = json.loads((self.src / "MANIFEST.json").read_text())
        mf["files"][0]["sha256"] = "0" * 64
        put(self.src, "MANIFEST.json", json.dumps(mf) + "\n")
        sums = "".join(
            f"{digest(p)}  {p.relative_to(self.src).as_posix()}\n"
            for p in sorted(self.src.rglob("*")) if p.is_file() and p.name != "SHA256SUMS"
        )
        put(self.src, "SHA256SUMS", sums)
        errs, _ = restore_print.verify_print_dir(self.release)
        self.assertTrue(any("MANIFEST.json drift" in e for e in errs), errs)

    def test_refuses_symlinks_named_plate_and_private_paths(self):
        # Symlink refused
        target = put(self.top, "outside.txt", "secret")
        (self.src / "link.txt").symlink_to(target)
        errs, _ = restore_print.verify_print_dir(self.release)
        self.assertTrue(any("symlink refused" in e for e in errs), errs)
        (self.src / "link.txt").unlink()
        # Named plater_name inside 3MF refused
        archive(self.src / "1-test/plate.3mf", {
            "3D/3dmodel.model": "<model/>",
            "Metadata/model_settings.config": PLATE.format("Palm"),
        })
        make_print_library(self.src)
        archive(self.src / "1-test/plate.3mf", {
            "3D/3dmodel.model": "<model/>",
            "Metadata/model_settings.config": PLATE.format("Palm"),
        })
        mf = json.loads((self.src / "MANIFEST.json").read_text())
        for row in mf["files"]:
            row["sha256"] = digest(self.src / row["path"])
        put(self.src, "MANIFEST.json", json.dumps(mf) + "\n")
        sums = "".join(
            f"{digest(p)}  {p.relative_to(self.src).as_posix()}\n"
            for p in sorted(self.src.rglob("*")) if p.is_file() and p.name != "SHA256SUMS"
        )
        put(self.src, "SHA256SUMS", sums)
        errs, _ = restore_print.verify_print_dir(self.release)
        self.assertTrue(any("plater_name" in e for e in errs), errs)
        # Private path refused
        make_print_library(self.src, extra_files={"1-test/leak.txt": HOME})
        errs, _ = restore_print.verify_print_dir(self.release)
        self.assertTrue(any("private path" in e for e in errs), errs)

    def test_refuses_renamed_outdated_size_sheet_and_internal_review_unless_allowed(self):
        # Positive check: fresh R120 L8 A4/Letter sheets matching canonical docs/size-check/ pass release verification.
        fake_hand = self.top / "r120_hand"
        final_a4 = b"%PDF-1.7\n%r120l8-fresh-a4\n"
        final_letter = b"%PDF-1.7\n%r120l8-fresh-letter\n"
        put(fake_hand, "docs/size-check/hand20-size-check-A4.pdf", final_a4)
        put(fake_hand, "docs/size-check/hand20-size-check-Letter.pdf", final_letter)
        make_print_library(
            self.src,
            extra_files={
                "size-check/hand20-size-check-A4.pdf": final_a4,
                "size-check/hand20-size-check-Letter.pdf": final_letter,
            },
        )
        errs_ok, warns_ok = restore_print.verify_print_dir(self.release, hand=fake_hand, allow_internal_review=False)
        self.assertEqual((errs_ok, warns_ok), ([], []))
        # Pre-R120-L8 size-check PDFs (f2f39a6f / dfc38afb) and provisional digests are blocked on non-draft release.
        self.assertIn("f2f39a6ff6eda637b23ec729781e5d06711db6e9077c95cadc63b18769aa54e5", check.PROVISIONAL_SIZE_CHECK_DIGESTS)
        self.assertIn("dfc38afb5a969b1eeb2da2ed04c5b52e88844ab99738db09b54790a3aa721977", check.PROVISIONAL_SIZE_CHECK_DIGESTS)
        # Genuine provisional digest rejection via isolated provisional fixture in tempdir.
        self.assertIn("11b48271e28dbadb487eb78813eea0cf721be9c306254208b62c61cfca0bb305", check.PROVISIONAL_SIZE_CHECK_DIGESTS)
        prov_a4 = b"%PDF-1.7\n%isolated-provisional-a4-fixture\n"
        prov_sha = hashlib.sha256(prov_a4).hexdigest()
        orig_prov = dict(check.PROVISIONAL_SIZE_CHECK_DIGESTS)
        orig_nonrel = dict(check.NON_RELEASE_SIZE_CHECK_DIGESTS)
        check.PROVISIONAL_SIZE_CHECK_DIGESTS[prov_sha] = "provisional A4 size-check PDF (isolated fixture)"
        check.NON_RELEASE_SIZE_CHECK_DIGESTS[prov_sha] = "provisional A4 size-check PDF (isolated fixture)"
        try:
            # Smuggle provisional A4 PDF under a different filename/title
            make_print_library(
                self.src,
                title="HAND20 print kits (v25 — internal review only)",
                extra_files={"1-test/completely-different-name.pdf": prov_a4},
            )
            errs, _ = restore_print.verify_print_dir(self.release, allow_internal_review=False)
            self.assertTrue(any("completely-different-name.pdf" in e and "provisional A4" in e for e in errs), errs)
            self.assertTrue(any("internal review only" in e for e in errs), errs)
            # With allow_internal_review=True, both become warnings and restore succeeds
            dest = self.top / "draft-restore"
            errs_d, warns_d = restore_print.restore_print_dir(self.release, dest, allow_internal_review=True)
            self.assertEqual(errs_d, [])
            self.assertTrue(any("provisional A4" in w for w in warns_d), warns_d)
            self.assertTrue(any("internal review only" in w for w in warns_d), warns_d)
        finally:
            check.PROVISIONAL_SIZE_CHECK_DIGESTS.clear()
            check.PROVISIONAL_SIZE_CHECK_DIGESTS.update(orig_prov)
            check.NON_RELEASE_SIZE_CHECK_DIGESTS.clear()
            check.NON_RELEASE_SIZE_CHECK_DIGESTS.update(orig_nonrel)

    def test_refuses_canonical_size_check_mismatch_when_hand_supplied(self):
        fake_hand = self.top / "hand"
        put(fake_hand, "docs/size-check/hand20-size-check-A4.pdf", b"%PDF-1.7\n%different-canonical\n")
        put(fake_hand, "docs/size-check/hand20-size-check-Letter.pdf", b"%PDF-1.7\n%fresh-letter\n")
        errs, _ = restore_print.verify_print_dir(self.release, hand=fake_hand)
        self.assertTrue(any("differs from canonical docs/size-check/hand20-size-check-A4.pdf" in e for e in errs), errs)

    def test_refuses_renamed_blacklisted_palm_frame_and_recipe(self):
        fake_bytes = b"simulated-defective-palm-frame"
        fake_sha = hashlib.sha256(fake_bytes).hexdigest()
        library.FORBIDDEN_PART_DIGESTS[fake_sha] = "test defective palm_frame"
        try:
            make_print_library(self.src, extra_files={"1-test/renamed_frame.3mf": fake_bytes})
            errs, _ = restore_print.verify_print_dir(self.release)
            self.assertTrue(any("renamed_frame.3mf" in e and "forbidden historical part" in e for e in errs), errs)
        finally:
            library.FORBIDDEN_PART_DIGESTS.pop(fake_sha, None)

    def test_v39_r120l8_rejects_withdrawn_4b_4d_and_superseded_thumb_plates(self):
        # All withdrawn v37/v38 thumb wire jigs (4b, 4d) and pre-R120-L8 thumb-dependent plates
        # (2-passive-hand plate 4, 2b sleeve form, 2e nail plates) must be blacklisted.
        for sha, label in (
            ("45e3744592b84849c9b873223772c3a21ffebe628077e527710b2b1cea26e931", "4b-thumb-wire-jig"),
            ("0772140c63be7da6b29301ec9f9b185b4dd678c16649f3ca0fc6dff3b10470f4", "4d-opposition-wire-jig"),
            ("51becab1c521c8573a348ad92d99bf5449aeec952d9c46ce95f0642ae5b59c11", "2-passive-hand"),
            ("9e8e670bd8347fa14a46f89d3275fb47565e5e2e0b9fa9bdc9da1d308801677f", "2-passive-hand"),
            ("e7dbf029dbb2a2985844a4c9b19611651e8e87644ae2b25a40c2f11457504969", "2-passive-hand"),
            ("4669df33b70b46db62df449d04002fe1081be2f07d78876e6b5e3e7dda265717", "2e-seam-film-nails"),
            ("a502511a38079d4bf3b3a4904a08b43e42d34e949147ee5c1294d3c5f95e0b58", "2e-seam-film-nails"),
            ("4ad8aaa0fff5843ceb350d60294f834b21c3ed589756ebef1d0f2babcf6aa664", "2e-seam-film-nails"),
            ("b207af9f674ff7e59506db5410c9f148e1e271dfda3b3dd581ffe1887fdbc3d7", "2b-cold-sleeve-form"),
            ("5b0ca96aaf304954412ce00466b93582de01d499d6ccad1aead02f8f2075fa71", "2b-cold-sleeve-form"),
        ):
            self.assertIn(sha, library.FORBIDDEN_PART_DIGESTS)
            self.assertIn(label, library.FORBIDDEN_PART_DIGESTS[sha])
        for sha in (
            "f2f39a6ff6eda637b23ec729781e5d06711db6e9077c95cadc63b18769aa54e5",
            "dfc38afb5a969b1eeb2da2ed04c5b52e88844ab99738db09b54790a3aa721977",
        ):
            self.assertIn(sha, restore_print.EXTRA_FORBIDDEN_R120L8_DIGESTS)

    def test_library269_valid_list_fit_only_passive_3mf_and_partial_gate(self):
        # 1. Withdrawn kit folders (4b, 8b, 8d) must fail verify_print_dir; 8c is approved carry-over.
        self.assertNotIn("8c-plate-digit-covers", restore_print.WITHDRAWN_R120L8_KIT_IDS)
        self.assertIn("8b-plate-palm-covers", restore_print.WITHDRAWN_R120L8_KIT_IDS)
        self.assertIn("8d-thumb-asymmetric-trial", restore_print.WITHDRAWN_R120L8_KIT_IDS)
        make_print_library(self.src, extra_files={"4b-thumb-wire-jig/note.txt": b"old\n"})
        errs_w, _ = restore_print.verify_print_dir(self.release)
        self.assertTrue(any("4b-thumb-wire-jig" in e and "withdrawn" in e for e in errs_w), errs_w)
        make_print_library(self.src, extra_files={"8b-plate-palm-covers/note.txt": b"old\n"})
        errs_8b, _ = restore_print.verify_print_dir(self.release)
        self.assertTrue(any("8b-plate-palm-covers" in e and "withdrawn" in e for e in errs_8b), errs_8b)

        # 2. Fit-only yoke surrogate placed inside 8-slim-powered-parts MUST fail closed.
        make_print_library(self.src, extra_files={"8-slim-powered-parts/R120_L8_CMC_yoke_UNPOWERED_mm.stl": b"solid y\nendsolid\n"})
        errs_k8, _ = restore_print.verify_print_dir(self.release)
        self.assertTrue(any("8-slim-powered-parts" in e and "never be placed" in e for e in errs_k8), errs_k8)

        # 3. Mismatched R120 L8 passive plate 4 3MF MUST fail closed.
        make_print_library(self.src, extra_files={"2-passive-hand/r120l8-plate4-thumb_PETG_L0.20.3mf": b"bad\n"})
        errs_p4, _ = restore_print.verify_print_dir(self.release)
        self.assertTrue(any("r120l8-plate4-thumb_PETG_L0.20.3mf" in e and "print-review269" in e for e in errs_p4), errs_p4)

        # 4. PARTIAL_MANIFEST.json must fail closed for release restore (allow_internal_review=False),
        #    and verify cleanly with warning when allow_internal_review=True.
        pdir = self.top / "partial_stage"
        pdir.mkdir()
        put(pdir, "PARTIAL_MANIFEST.json", json.dumps({"status": "PARTIAL_STAGING_NOT_COMPLETE_RELEASE"}))
        put(pdir, "1-test/ok.txt", b"ok\n")
        sums = "".join(
            f"{hashlib.sha256(p.read_bytes()).hexdigest()}  {p.relative_to(pdir).as_posix()}\n"
            for p in sorted(pdir.rglob("*")) if p.is_file()
        )
        put(pdir, "SHA256SUMS", sums)
        errs_rel, _ = restore_print.verify_print_dir(pdir, allow_internal_review=False)
        self.assertTrue(any("partial staging library is not eligible for release restore" in e for e in errs_rel), errs_rel)
        errs_rev, warns_rev = restore_print.verify_print_dir(pdir, allow_internal_review=True)
        self.assertEqual(errs_rev, [], errs_rev)
        self.assertTrue(any("partial staging library" in w for w in warns_rev), warns_rev)


if __name__ == "__main__":
    unittest.main()
