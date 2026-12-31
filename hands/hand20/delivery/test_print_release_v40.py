"""Tests for the two print readers. Run from the hand20 root.

    python3 -m unittest delivery.test_print_release_v40
    python3 delivery/test_print_release_v40.py --all FULL_PRINT_DIR --unpowered UNPOWERED_PRINT_DIR

The second command requires genuine v40 inputs and checks independent relocated
packages. It never writes to either input or imports code from the package.
"""
from __future__ import annotations

import argparse
import json
import shutil
import sys
import tempfile
import unittest
import zipfile
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import check  # noqa: E402
import library  # noqa: E402
import package  # noqa: E402
import restore_print  # noqa: E402
from common import HERE, INDEX, INVENTORY, SUMS, load_config, sha256  # noqa: E402

RELEASE_ID = "hand20.r120l8.v40"


def write_manifest(folder: Path, data) -> None:
    (folder / library.MANIFEST).write_text(json.dumps(data, indent=1, ensure_ascii=False) + "\n", encoding="utf-8")
    (folder / SUMS).write_text(check.sums_text(folder), encoding="utf-8")


class PrintReaderTests(unittest.TestCase):
    def setUp(self):
        from test_restore_print import make_print_library

        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name).resolve()
        self.folder = self.root / "dist/print"
        make_print_library(self.folder)
        self.manifest = json.loads((self.folder / library.MANIFEST).read_bytes())

    def test_standalone_and_earlier_scopes_keep_native_checks(self):
        for scope in ("all", "unpowered"):
            with self.subTest(scope=scope):
                write_manifest(self.folder, dict(self.manifest, title="Print kits (v39)", edition="v39",
                                                 scope=scope, release_tier="digital-prototype",
                                                 physically_validated=False, held_motor_kits=[]))
                self.assertEqual(check.check_library(self.root, {}), [])
                self.assertEqual(restore_print.verify_print_dir(self.folder), ([], []))
        (self.folder / "1-test/plate.3mf").unlink()
        self.assertTrue(any("changed after" in e for e in check.check_library(self.root, {})))
        self.assertTrue(any("missing file" in e for e in restore_print.verify_print_dir(self.root)[0]))

    def test_any_v40_identity_requires_the_catalog(self):
        for fields in ({"title": "Print kits (v40)"},
                       {"edition": "v40 (R120 L8)", "release_id": "changed"},
                       {"release_id": RELEASE_ID, "title": "Earlier kits", "edition": "v39"}):
            for scope in ("all", "unpowered"):
                with self.subTest(fields=fields, scope=scope):
                    write_manifest(self.folder, dict(self.manifest, scope=scope, **fields))
                    self.assert_catalog_errors()
        # The generated page is another claim even if all manifest markers were removed.
        (self.folder / INDEX).write_text("<title>Print kits (v40)</title>", encoding="utf-8")
        write_manifest(self.folder, self.manifest)
        self.assert_catalog_errors()

    def assert_catalog_errors(self):
        expected = library.verify_release(self.folder)
        self.assertTrue(expected)
        self.assertEqual(check.check_library(self.root, {}), expected)
        for review in (False, True):
            errors, _ = restore_print.verify_print_dir(self.root, allow_internal_review=review)
            self.assertEqual(errors, expected)
        dest = self.root / "restored"
        self.assertEqual(restore_print.restore_print_dir(self.folder, dest)[0], expected)
        self.assertFalse(dest.exists())

    def test_malformed_manifest_is_refused(self):
        for data in ([], dict(self.manifest, files=None), dict(self.manifest, files=[None]),
                     dict(self.manifest, files=[{"path": [], "sha256": ""}])):
            with self.subTest(data=data):
                write_manifest(self.folder, data)
                self.assertTrue(check.check_library(self.root, {}))
                self.assertTrue(restore_print.verify_print_dir(self.folder)[0])


    def test_relocated_reader_includes_the_verifier_and_catalog(self):
        config = load_config()
        stage_package(self.root, config)
        archive = self.root.parent / (self.root.name + ".zip")
        self.addCleanup(archive.unlink, missing_ok=True)
        ok, _, errors = package.create(self.root, archive, config)
        self.assertTrue(ok, errors)
        with zipfile.ZipFile(archive) as bundle:
            for name in ("delivery/restore_print.py", *check.PRINT_READER_DEPENDENCIES):
                self.assertEqual(bundle.read(f"hand20/{name}"), (HERE.parent / name).read_bytes())
        ok, _, errors, _ = package.verify(archive, config, require_release=True)
        self.assertTrue(ok, errors)
        for name in ("delivery/library.py", "delivery/library.json", "delivery/style.css",
                     "viewer/vendor/instrument-sans.woff2"):
            (self.root / name).unlink()
            errors, _ = check.check_links(self.root, self.root / "dist", True)
            self.assertTrue(any(name in error for error in errors))


def stage_package(root: Path, config: dict) -> None:
    """A print-only ZIP with a minimal front page and the real reader sources."""
    dist = root / "dist"
    for name in ("delivery/restore_print.py", *check.PRINT_READER_DEPENDENCIES):
        (root / name).parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(HERE.parent / name, root / name)
    (dist / INDEX).write_text(
        '<!doctype html><title>HAND20 print reader test</title>\n'
        '<a href="print/index.html">Print kits</a>\n'
        '<a href="../delivery/restore_print.py">Print reader</a>\n', encoding="utf-8")
    refresh_inventory(root, config)


def refresh_inventory(root: Path, config: dict) -> None:
    dist = root / "dist"
    errors, linked = check.check_links(root, dist, config["source_links"])
    if errors:
        raise AssertionError(errors)
    inventory = check.inventory(root, dist, linked, config)
    (dist / INVENTORY).write_text(check.inventory_text(inventory), encoding="utf-8")
    (dist / SUMS).write_text(check.sums_text(dist), encoding="utf-8")


def repack(root: Path, target: Path, clean: dict, *, omit: str | None = None) -> None:
    """Rebuild both package records after the test edits. Omit no integrity layer."""
    records = []
    for row in clean["files"]:
        if row["path"] == omit:
            continue
        asset = root / row["path"]
        records.append({"path": row["path"], "sha256": sha256(asset), "bytes": asset.stat().st_size})
    data = dict(clean, files=records, file_count=len(records), total_bytes=sum(row["bytes"] for row in records))
    control = root / package.MANIFEST
    control.write_text(json.dumps(data, indent=1, sort_keys=True, ensure_ascii=False) + "\n", encoding="utf-8")
    sums = {row["path"]: row["sha256"] for row in records}
    sums[package.MANIFEST] = sha256(control)
    (root / package.PKG_SUMS).write_text("".join(f"{sums[path]}  {path}\n" for path in sorted(sums)),
                                         encoding="utf-8")
    with zipfile.ZipFile(target, "w") as bundle:
        for name in [*sums, package.PKG_SUMS]:
            bundle.write(root / name, f"{data['root_name']}/{name}")


def exercise_release(source: Path, scope: str) -> dict:
    """Restore the real library, then test valid and rehashed invalid ZIPs."""
    config = load_config()
    with tempfile.TemporaryDirectory() as tmp:
        root = Path(tmp).resolve() / "hand20"
        folder = root / "dist/print"
        errors, notes = restore_print.restore_print_dir(source, folder, hand=HERE.parent)
        if errors:
            raise AssertionError((scope, "restore", errors))
        original = (folder / library.MANIFEST).read_bytes()
        manifest = json.loads(original)
        if (manifest.get("release_id"), manifest.get("scope"), manifest.get("physically_validated")) != (
                RELEASE_ID, scope, False):
            raise AssertionError(f"Expected the {scope} v40 digital prototype")
        if errors := library.verify_release(folder):
            raise AssertionError((scope, "catalog", errors))
        stage_package(root, config)
        archive = root.parent / "library.zip"
        ok, clean, errors = package.create(root, archive, config)
        if not ok:
            raise AssertionError((scope, "package", errors))
        ok, relocated, errors, _ = package.verify(archive, config, require_release=True)
        if not ok or relocated != clean:
            raise AssertionError((scope, "fresh relocation", errors))
        record = {"scope": scope, "release_id": manifest["release_id"],
                  "physically_validated": manifest["physically_validated"],
                  "held_motor_kits": manifest["held_motor_kits"],
                  "powered_motion_authorized": manifest["powered_motion_authorized"],
                  "physical_print_authorized": manifest["physical_print_authorized"],
                  "production_release": manifest["production_release"],
                  "kits": len(manifest["kits"]), "assets": len(manifest["files"]),
                  "projects": sum(len(kit["projects"]) for kit in manifest["kits"]),
                  "manifest_sha256": sha256(folder / library.MANIFEST), "print_sums_sha256": sha256(folder / SUMS),
                  "zip_sha256": sha256(archive), "zip_files": clean["file_count"], "restore_notes": len(notes),
                  "relocated_release": True, "rejections": {}}
        for case in ("omitted_project", "swapped_titles", "swapped_sources", "downgraded_edition",
                     "stripped_identity", "lifted_hold"):
            altered = json.loads(original)
            projects = [p for kit in altered["kits"] for p in kit["projects"] if p.get("place")]
            first = projects[0]
            second = next(p for p in projects if p["title"] != first["title"])
            if case == "omitted_project":
                # Leave every physical file, file record and link in place to isolate the missing project row.
                kit = next(k for k in altered["kits"] if first in k["projects"])
                kit["projects"].remove(first)
            elif case == "swapped_titles":
                first["title"], second["title"] = second["title"], first["title"]
            elif case == "swapped_sources":
                rows = {row["path"]: row for row in altered["files"]}
                a, b = rows[first["place"]], rows[second["place"]]
                a["source"], b["source"] = b["source"], a["source"]
            elif case == "lifted_hold":
                altered["powered_motion_authorized"] = True
            else:
                altered.update(title="Earlier standalone kits", edition="v39")
                if case == "stripped_identity":
                    del altered["release_id"]
            write_manifest(folder, altered)
            refresh_inventory(root, config)
            dist = root / "dist"
            linked = check.check_links(root, dist, config["source_links"])[1]
            if errors := check.check_sums(root, dist, linked, config):
                raise AssertionError((scope, case, "inventory", errors))
            expected = library.verify_release(folder)
            if not expected:
                raise AssertionError((scope, case, "catalog accepted modified data"))
            for reader, errors in (("delivery", check.check_library(root, config)),
                                   ("restore", restore_print.verify_print_dir(root)[0])):
                if errors != expected:
                    raise AssertionError((scope, case, reader, errors, expected))
            repack(root, archive, clean)
            ok, _, errors, _ = package.verify(archive, config, require_release=True)
            if ok or errors != expected:
                raise AssertionError((scope, case, "relocated package", errors, expected))
            record["rejections"][case] = {"catalog_errors": len(expected), "first_error": expected[0],
                                          "check": True, "restore": True, "relocated": True}
        # The manifest itself is the source of most identity markers. Its removal must fail natively.
        (folder / library.MANIFEST).unlink()
        (folder / SUMS).write_text(check.sums_text(folder), encoding="utf-8")
        refresh_inventory(root, config)
        expected = check.check_library(root, config)
        restore_errors, _ = restore_print.verify_print_dir(root)
        if not all(any(library.MANIFEST in problem for problem in errors) for errors in (expected, restore_errors)):
            raise AssertionError((scope, "missing manifest", expected, restore_errors))
        repack(root, archive, clean, omit="dist/print/" + library.MANIFEST)
        ok, _, errors, _ = package.verify(archive, config, require_release=True)
        if ok or errors != expected:
            raise AssertionError((scope, "missing manifest on relocation", errors, expected))
        record["rejections"]["missing_manifest"] = {"native_errors": len(expected), "first_error": expected[0],
                                                     "check": True, "restore": True, "relocated": True}
        return record


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--all", required=True, type=Path)
    parser.add_argument("--unpowered", required=True, type=Path)
    args = parser.parse_args()
    result = {scope: exercise_release(path, scope) for scope, path in vars(args).items()}
    print(json.dumps(result, indent=2, sort_keys=True, ensure_ascii=False))


if __name__ == "__main__":
    if "--all" in sys.argv or "--unpowered" in sys.argv:
        main()
    else:
        unittest.main()
