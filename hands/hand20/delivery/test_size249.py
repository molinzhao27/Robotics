"""Fail-closed unit tests & negative controls for size249 canonical size-check recheck validation."""
from __future__ import annotations

import hashlib
import json
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import check  # noqa: E402


def _sha(b: bytes) -> str:
    return hashlib.sha256(b).hexdigest()


def _make_stage(root: Path) -> dict:
    """Create minimal valid staging tree with widths.json, widths.recheck.json, Plate manifest, and PDFs."""
    (root / "slim").mkdir(parents=True)
    src_old = b"# old mechanical_digits\n"
    src_new = b"# new 226 mechanical_digits\n"
    (root / "slim/mechanical_digits.py").write_bytes(src_new)

    plate_dir = root / "dist/slim/mechanical"
    plate_dir.mkdir(parents=True)
    plate_226 = b'{"variant":"mechanical","rev":"226"}\n'
    (plate_dir / "manifest.json").write_bytes(plate_226)

    docs_sc = root / "docs/size-check"
    docs_sc.mkdir(parents=True)
    pack_sc = root / "dist/print/size-check"
    pack_sc.mkdir(parents=True)
    pdf_a4 = b"%PDF-1.4 A4 final\n"
    pdf_lt = b"%PDF-1.4 Letter final\n"
    (docs_sc / "hand20-size-check-A4.pdf").write_bytes(pdf_a4)
    (docs_sc / "hand20-size-check-Letter.pdf").write_bytes(pdf_lt)
    (pack_sc / "hand20-size-check-A4.pdf").write_bytes(pdf_a4)
    (pack_sc / "hand20-size-check-Letter.pdf").write_bytes(pdf_lt)

    widths_obj = {
        "schema": "hand20.size-check.widths.v1",
        "status": "final",
        "robot": {"inputs": [{"variant": "mechanical", "manifest_sha256": _sha(b"old-plate-219")}], "widths": {"index": {"pad": 19.34}}},
        "sources": {"slim/mechanical_digits.py": _sha(src_old)},
    }
    widths_bytes = (json.dumps(widths_obj, indent=1) + "\n").encode("utf-8")
    (docs_sc / "widths.json").write_bytes(widths_bytes)

    recheck_obj = {
        "schema": "hand20.size-check.recheck.v1",
        "widths_sha256": _sha(widths_bytes),
        "robot_inputs": [{"variant": "mechanical", "module": "all", "parts_used": 298, "manifest_sha256": _sha(plate_226)}],
        "sources": {"slim/mechanical_digits.py": _sha(src_new)},
    }
    (docs_sc / "widths.recheck.json").write_text(json.dumps(recheck_obj, indent=1) + "\n", encoding="utf-8")
    return {"print_library": "dist/print", "variants": "dist/slim"}


class TestSize249Recheck(unittest.TestCase):
    def test_valid_recheck_passes_nondraft(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            cfg = _make_stage(root)
            errs, warns = check.check_size_sheets(root, root / "dist", [], cfg, draft=False)
            self.assertEqual(errs, [])
            self.assertEqual(warns, [])

    def test_neg_mutated_width_number_fails_closed(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            cfg = _make_stage(root)
            wp = root / "docs/size-check/widths.json"
            w = json.loads(wp.read_text(encoding="utf-8"))
            w["robot"]["widths"]["index"]["pad"] = 19.35  # 0.01 mm mutation
            wp.write_text(json.dumps(w, indent=1) + "\n", encoding="utf-8")
            errs, _ = check.check_size_sheets(root, root / "dist", [], cfg, draft=False)
            self.assertTrue(any("widths_sha256 does not match" in e for e in errs), errs)

    def test_neg_mutated_cad_source_fails_closed(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            cfg = _make_stage(root)
            (root / "slim/mechanical_digits.py").write_bytes(b"# tampered source\n")
            errs, _ = check.check_size_sheets(root, root / "dist", [], cfg, draft=False)
            self.assertTrue(any("slim/mechanical_digits.py changed" in e for e in errs), errs)

    def test_neg_stale_recheck_hash_or_plate_manifest_fails_closed(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            cfg = _make_stage(root)
            # Mutate staged Plate manifest (e.g., wrong Plate export)
            (root / "dist/slim/mechanical/manifest.json").write_bytes(b'{"variant":"mechanical","rev":"227"}\n')
            errs, _ = check.check_size_sheets(root, root / "dist", [], cfg, draft=False)
            self.assertTrue(any("mechanical/manifest.json" in e for e in errs), errs)

    def test_neg_dropped_source_key_in_recheck_fails_closed(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            cfg = _make_stage(root)
            rp = root / "docs/size-check/widths.recheck.json"
            r = json.loads(rp.read_text(encoding="utf-8"))
            r["sources"] = {}
            rp.write_text(json.dumps(r, indent=1) + "\n", encoding="utf-8")
            errs, _ = check.check_size_sheets(root, root / "dist", [], cfg, draft=False)
            self.assertTrue(any("incomplete or invalid sources map" in e for e in errs), errs)

    def test_neg_mismatched_packaged_pdf_fails_closed(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            cfg = _make_stage(root)
            (root / "dist/print/size-check/hand20-size-check-A4.pdf").write_bytes(b"%PDF-1.4 stale\n")
            errs, _ = check.check_size_sheets(root, root / "dist", [], cfg, draft=False)
            self.assertTrue(any("is stale" in e and "A4.pdf" in e for e in errs), errs)


if __name__ == "__main__":
    unittest.main()
