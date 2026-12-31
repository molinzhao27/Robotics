"""python3 -m unittest delivery/test_package.py    (in hands/hand20)"""
import hashlib
import json
import sys
import tempfile
import unittest
import zipfile
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import build  # noqa: E402
import package  # noqa: E402
from common import load_config  # noqa: E402
from test_delivery import HOME, PLATE, archive, make_working_hand, put, release  # noqa: E402


class PortablePackage(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.top = Path(temporary.name).resolve()
        self.root = self.top / "hand20"
        self.root.mkdir()
        self.config = load_config()
        release(self.root)
        put(self.root, "dist/native/hand.blend", "BLENDER")
        put(self.root, "dist/native/hand.FCStd", archive(self.root / "dist/native/hand.FCStd", {"Document.xml": "<doc/>"}).read_bytes())
        put(self.root, "docs/architecture.md", "# Architecture\n\nSee [contract](../contract.md) and [Personal profile](../../personal/profile.json).\n")
        put(self.root, "contract.md", "# Contract\n")
        put(self.root, "electronics/README.md", "# Electronics\n\nBoard: [interposer.kicad_pcb](interposer.kicad_pcb).\n")
        put(self.root, "electronics/interposer.kicad_pcb", "(kicad_pcb)\n")
        put(self.root, "verification/assembly/SEQUENCE.md", "# Sequence\n")
        put(self.root, "hardware/CHECKLIST.md", "# Checklist\n")
        # Unlinked heavy/unrelated file outside dist/ must NOT be packaged.
        put(self.root, "scratch_heavy/huge.bin", "0" * 4096)

    def test_release_package_and_relocated_verify(self):
        ok, missing, errors, _ = build.build(self.root, self.config, draft=False)
        self.assertEqual((ok, missing, errors), (True, [], []))
        out = self.top / "hand20-release.zip"
        ok, manifest, errs = package.create(self.root, out, self.config)
        self.assertTrue(ok, errs)
        self.assertFalse(manifest["draft"])
        # Source repo file must remain untouched.
        self.assertIn("../../personal/profile.json", (self.root / "docs/architecture.md").read_text())
        with zipfile.ZipFile(out) as zf:
            names = set(zf.namelist())
            self.assertIn("hand20/dist/index.html", names)
            self.assertIn("hand20/dist/native/hand.blend", names)
            self.assertIn("hand20/dist/native/hand.FCStd", names)
            self.assertIn("hand20/docs/architecture.md", names)
            self.assertIn("hand20/contract.md", names)
            self.assertIn("hand20/electronics/interposer.kicad_pcb", names)
            self.assertIn("hand20/verification/assembly/SEQUENCE.md", names)
            self.assertIn("hand20/hardware/CHECKLIST.md", names)
            self.assertNotIn("hand20/scratch_heavy/huge.bin", names)
            arch_in_zip = zf.read("hand20/docs/architecture.md").decode()
            self.assertIn("Personal profile (external precedent, not bundled)", arch_in_zip)
            self.assertNotIn("../../personal/", arch_in_zip)
        ok, vman, verrs, vnotes = package.verify(out, self.config, require_release=True)
        self.assertTrue(ok, verrs)
        self.assertEqual(vnotes, [])
        self.assertFalse(vman["draft"])

    def test_draft_refused_as_release_and_allowed_as_draft(self):
        (self.root / "dist/viewer/hand20.html").unlink()
        ok, _, errs, _ = build.build(self.root, self.config, draft=True)
        self.assertEqual((ok, errs), (True, []))
        out = self.top / "hand20-draft.zip"
        ok, _, errs = package.create(self.root, out, self.config, allow_draft=False)
        self.assertFalse(ok)
        self.assertIn("is a draft", "\n".join(errs))
        self.assertFalse(out.exists())

        ok, manifest, errs = package.create(self.root, out, self.config, allow_draft=True)
        self.assertTrue(ok, errs)
        self.assertTrue(manifest["draft"])
        ok, _, verrs, _ = package.verify(out, self.config, require_release=False)
        self.assertTrue(ok, verrs)
        ok, _, verrs, _ = package.verify(out, self.config, require_release=True)
        self.assertFalse(ok)
        self.assertIn("is a draft", "\n".join(verrs))

    def test_missing_linked_sibling_caught_in_relocated_verify(self):
        self.assertTrue(build.build(self.root, self.config, draft=False)[0])
        out = self.top / "hand20.zip"
        self.assertTrue(package.create(self.root, out, self.config)[0])
        broken = self.top / "hand20-missing.zip"
        with zipfile.ZipFile(out) as zin, zipfile.ZipFile(broken, "w") as zout:
            for info in zin.infolist():
                if info.filename != "hand20/docs/architecture.md":
                    zout.writestr(info, zin.read(info))
        ok, _, verrs, _ = package.verify(broken, self.config, require_release=True)
        self.assertFalse(ok)
        joined = "\n".join(verrs)
        self.assertIn("docs/architecture.md", joined)

    def test_tampered_file_and_named_plate_caught(self):
        self.assertTrue(build.build(self.root, self.config, draft=False)[0])
        out = self.top / "hand20.zip"
        self.assertTrue(package.create(self.root, out, self.config)[0])
        tampered = self.top / "hand20-tampered.zip"
        with zipfile.ZipFile(out) as zin, zipfile.ZipFile(tampered, "w") as zout:
            for info in zin.infolist():
                data = b"edited" if info.filename == "hand20/docs/architecture.md" else zin.read(info)
                zout.writestr(info, data)
        ok, _, verrs, _ = package.verify(tampered, self.config, require_release=True)
        self.assertFalse(ok)
        self.assertIn("changed vs PACKAGE.SHA256SUMS", "\n".join(verrs))

        # Named plate inside dist/print prevents packaging.
        archive(self.root / "dist/print/named.3mf", {"Metadata/model_settings.config": PLATE.format("Palm")})
        ok, _, errs = package.create(self.root, self.top / "bad.zip", self.config)
        self.assertFalse(ok)
        self.assertIn("plater_name", "\n".join(errs))

    def test_source_link_free_r120_cad_zip_is_refused_before_creation(self):
        config = dict(self.config, source_links=False)
        self.assertTrue(build.build(self.root, config, draft=False)[0])
        out = self.top / "no-source.zip"
        ok, _, errors = package.create(self.root, out, config)
        self.assertFalse(ok)
        self.assertIn("source_links=true", "\n".join(errors))
        self.assertFalse(out.exists())

    def test_package_manifest_metadata_must_match_payload(self):
        self.assertTrue(build.build(self.root, self.config, draft=False)[0])
        out = self.top / "hand20.zip"
        self.assertTrue(package.create(self.root, out, self.config)[0])
        manifest_name = "hand20/PACKAGE.json"
        checksums_name = "hand20/PACKAGE.SHA256SUMS"

        def wrong_file_digest(manifest):
            manifest["files"][0]["sha256"] = "0" * 64

        def wrong_working_count(manifest):
            manifest["working_hand"]["parts"] = 999

        mutations = {
            "file_count": lambda m: m.update(file_count=0),
            "total_bytes": lambda m: m.update(total_bytes=0),
            "files": wrong_file_digest,
            "working_hand": wrong_working_count,
            "draft": lambda m: m.pop("draft"),
            "source_links": lambda m: m.update(source_links="true"),
        }
        for field, mutate in mutations.items():
            with self.subTest(field=field):
                bad = self.top / f"bad-{field}.zip"
                with zipfile.ZipFile(out) as zin, zipfile.ZipFile(bad, "w") as zout:
                    manifest = json.loads(zin.read(manifest_name))
                    mutate(manifest)
                    payload = (json.dumps(manifest, sort_keys=True) + "\n").encode()
                    digest = hashlib.sha256(payload).hexdigest()
                    sums = zin.read(checksums_name).decode().splitlines()
                    sums = [f"{digest}  PACKAGE.json" if line.endswith("  PACKAGE.json") else line
                            for line in sums]
                    for info in zin.infolist():
                        data = (payload if info.filename == manifest_name else
                                ("\n".join(sums) + "\n").encode() if info.filename == checksums_name else
                                zin.read(info))
                        zout.writestr(info, data)
                ok, _, errs, _ = package.verify(bad, self.config, require_release=True)
                self.assertFalse(ok)
                self.assertIn(field, "\n".join(errs))

    def test_private_path_and_traversal_rejected(self):
        put(self.root, "docs/architecture.md", f"# Leak\n{HOME}\n")
        self.assertFalse(build.build(self.root, self.config, draft=True)[0])

        traversal = self.top / "traversal.zip"
        with zipfile.ZipFile(traversal, "w") as zf:
            zf.writestr("hand20/../evil.txt", "x")
        ok, _, verrs, _ = package.verify(traversal, self.config)
        self.assertFalse(ok)
        self.assertIn("unsafe zip member path", "\n".join(verrs))

        for bad_dir in ("logs", "scratch", ".work"):
            with self.subTest(bad_dir=bad_dir):
                bad_zip = self.top / f"{bad_dir}.zip"
                with zipfile.ZipFile(bad_zip, "w") as zf:
                    zf.writestr(f"hand20/{bad_dir}/run.log", "x")
                ok, _, verrs, _ = package.verify(bad_zip, self.config)
                self.assertFalse(ok)
                self.assertIn("forbidden", "\n".join(verrs))

    def test_working_hand_draft_and_release_zip_packaging_and_privacy(self):
        import shutil
        make_working_hand(self.root, include_fcstd=True, include_replay=True)
        # 1) Full release ZIP with working hand passes release verification.
        ok, missing, errs, _ = build.build(self.root, self.config, draft=False)
        self.assertEqual((ok, missing, errs), (True, [], []))
        rel_zip = self.top / "hand20-with-working-release.zip"
        ok, manifest, perrs = package.create(self.root, rel_zip, self.config)
        self.assertTrue(ok, perrs)
        self.assertIn("working_hand", manifest)
        self.assertEqual(manifest["working_hand"]["parts"], 416)
        ok, _, verrs, _ = package.verify(rel_zip, self.config, require_release=True)
        self.assertTrue(ok, verrs)

        # 2) Working-only handoff (covers pending) packages under --allow-draft and verifies offline,
        #    while remaining refused by --release.
        for pending in ("dist/slim/balanced", "dist/slim/organic", "dist/renders", "dist/viewer"):
            shutil.rmtree(self.root / pending)
        ok, _, errs, _ = build.build(self.root, self.config, draft=True)
        self.assertEqual((ok, errs), (True, []))
        draft_zip = self.top / "hand20-working-only-draft.zip"
        ok, dman, perrs = package.create(self.root, draft_zip, self.config, allow_draft=True)
        self.assertTrue(ok, perrs)
        self.assertTrue(dman["draft"])
        self.assertEqual(dman["working_hand"]["parts"], 416)
        with zipfile.ZipFile(draft_zip) as zf:
            names = set(zf.namelist())
            self.assertIn("hand20/dist/slim/working/assembly.step", names)
            self.assertIn("hand20/dist/slim/working/working_hand.json", names)
            self.assertIn("hand20/dist/working/pickup_replay.html", names)
            self.assertIn("hand20/dist/working/motion_allowlist.json", names)
            self.assertIn("hand20/dist/working/plate_motion_allowlist.json", names)
            self.assertIn("hand20/dist/working/working_hand_sheet.png", names)
            self.assertIn("hand20/tools/working_hand/README.md", names)
        ok, _, verrs, _ = package.verify(draft_zip, self.config, require_release=False)
        self.assertTrue(ok, verrs)
        ok, _, verrs, _ = package.verify(draft_zip, self.config, require_release=True)
        self.assertFalse(ok)
        self.assertIn("is a draft", "\n".join(verrs))

        # 3) Privacy leak inside dist/working/ blocks build and packaging.
        put(self.root, "dist/working/motion_inventory.json", json.dumps({"path": HOME}))
        self.assertFalse(build.build(self.root, self.config, draft=True)[0])


if __name__ == "__main__":
    unittest.main()
