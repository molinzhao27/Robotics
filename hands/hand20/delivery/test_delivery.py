"""python3 -m unittest delivery/test_delivery.py    (in hands/hand20)

The stand-in files live in a temporary folder and are deleted with it.
"""
import hashlib
import json
import shutil
import struct
import sys
import tempfile
import unittest
import zipfile
import zlib
from functools import lru_cache
from pathlib import Path

PROJECT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PROJECT))
sys.path.insert(0, str(PROJECT / "delivery"))
import build  # noqa: E402
import check  # noqa: E402
from common import load_config  # noqa: E402
from slim.architecture import motion_sources  # noqa: E402

# Spelled in pieces so this file passes its own leak check.
HOME = "/" + "Users/" + "someone/project/model.blend"
VARIANTS = ("mechanism", "balanced", "organic", "mechanical")
PLATE = '<config><plate><metadata key="plater_name" value="{}"/></plate></config>'


def put(root: Path, name: str, data="x"):
    path = root / name
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(data.encode() if isinstance(data, str) else data)
    return path


def archive(path: Path, members: dict):
    path.parent.mkdir(parents=True, exist_ok=True)
    with zipfile.ZipFile(path, "w", zipfile.ZIP_DEFLATED) as out:
        for name, data in members.items():
            out.writestr(zipfile.ZipInfo(name), data)
    return path


def export(root: Path, variant: str, **changes):
    folder = f"dist/slim/{variant}"
    mesh = b"solid " + variant.encode()
    put(root, f"{folder}/stl/part.stl", mesh)
    put(root, f"{folder}/assembly.step", "ISO-10303-21;")
    manifest = {"schema": "hand20.export.v1", "profile": "slim", "variant": variant, "module": "all",
                "pose": "neutral", "diagnostic": False, "errors": [], "step": "assembly.step",
                "skeleton_sha256": check.ACTIVE_R120L8_SKELETON_SHA256,
                "not_checked": ["clearance in any pose"],
                "parts": [{"stl": "stl/part.stl", "printable": True,
                           "stl_sha256": hashlib.sha256(mesh).hexdigest()}]}
    put(root, f"{folder}/manifest.json", json.dumps(manifest | changes))


def viewer(root: Path, draft=False, moves="audited"):
    flag = "true" if draft else "false"
    put(root, "dist/viewer/hand20.html",
        '<script>const S={"schema":"hand20.viewer.v1","draft":%s,"profile":"slim","moves":"%s"}</script>' % (flag, moves))


def picture(root: Path, name: str, variants, **changes):
    put(root, f"dist/renders/{name}.png", b"\x89PNG\r\n\x1a\n")
    shown = [{"variant": v, "profile": "slim", "skeleton_sha256": check.ACTIVE_R120L8_SKELETON_SHA256,
              "glb_sha256": hashlib.sha256(v.encode()).hexdigest()} for v in variants]
    record = {"schema": "hand20.render.v1", "pose": "neutral", "view": name.rsplit("_", 1)[-1],
              "diagnostic": False, "exports": shown}
    put(root, f"dist/renders/{name}.json", json.dumps(record | changes))


def library(root: Path, **files):
    """A stand-in for what library.py writes to dist/print/."""
    files = {"index.html": "<p>kits</p>", "1-check/index.html": "<p>kit</p>", "size-check/sheet-A4.pdf": "%PDF-1.7\n",
             "size-check/sheet-Letter.pdf": "%PDF-1.7\n"} | files
    listed = []
    for name, data in sorted(files.items()):
        path = put(root, f"dist/print/{name}", data)
        listed.append({"path": name, "sha256": hashlib.sha256(path.read_bytes()).hexdigest()})
    kit = {"id": "1-check", "title": "Printer check", "page": "1-check/index.html", "baseline": False,
           "status": ["Sliced, not printed"], "projects": [{"title": "Ladder"}], "stl": []}
    put(root, "dist/print/MANIFEST.json", json.dumps(
        {"schema": "hand20.print-library.v1", "title": "Kits", "held_back": [], "kits": [kit], "files": listed}))


@lru_cache(maxsize=1)
def source_table():
    return motion_sources.table(PROJECT)


def release(root: Path):
    # Exercise the real solved bank in every package, including relocated ZIPs.
    for name in ("slim/architecture/profile.json", "slim/palm.py", "slim/wiring/summary.json",
                 "slim/wiring/shapes.npz", "slim/wiring/shapes.py", "slim/wiring/rod.py",
                 "slim/wiring/routes.py", "slim/wiring/feeds.py", "slim/wiring/wrist_feed.py",
                 "slim/wiring/simulate.py"):
        put(root, name, (PROJECT / name).read_bytes())
    viewer(root)
    for variant in VARIANTS:
        export(root, variant)
        put(root, f"dist/slim/{variant}/assembly.glb", variant)
        picture(root, f"{variant}_neutral_portrait", [variant])
    make_working_hand(root, create_parents=True)
    picture(root, "lineup_neutral", VARIANTS[1:])
    put(root, "dist/native/hand.step")
    put(root, "dist/drawings/H20-GA01.pdf", "%PDF-1.7\n")
    put(root, "dist/drawings/H20-GA01.json", '{"status": "BASELINE, PRELIMINARY"}')
    put(root, "dist/print/kit part.stl", "solid")
    archive(root / "dist/print/plate 1.3mf", {"Metadata/model_settings.config": PLATE.format("")})
    library(root)
    put(root, "printing/README.md", "```sh\n# not a title\n```\n# HAND20 on the printer\n")
    put(root, "slim/part.py", "pass")
    put(root, "viewer/notes.json", json.dumps({"looks": {"balanced": {"name": "Seam", "line": "Knit"}},
                                               "disclaimer": "Not built."}))
    put(root, "viewer/notes-slim.json", json.dumps({"extends": "notes.json", "facts": [["Joints", "20", "one each"]],
                                                    "risks": [{"title": "Heat", "body": "Unsolved."}]}))


class Case(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.root = Path(temporary.name).resolve() / "hand20"
        self.root.mkdir()
        self.config = load_config()
        release(self.root)

    def build(self, draft=False):
        return build.build(self.root, self.config, draft)

    def page(self):
        return (self.root / "dist/index.html").read_text()

    def without_library(self):
        (self.root / "dist/print/MANIFEST.json").unlink()
        self.config["required"] = {k: v for k, v in self.config["required"].items() if "library" not in k}

    def refused(self, text):
        ok, missing, errors, _ = self.build()
        self.assertFalse(ok)
        self.assertIn(text, "\n".join(missing + errors))
        self.assertFalse((self.root / "dist/index.html").exists(), "a failed release left a page")
        self.assertFalse((self.root / "dist/SHA256SUMS").exists())


class Release(Case):
    def test_complete_release(self):
        ok, missing, errors, _ = self.build()
        self.assertEqual((ok, missing, errors), (True, [], []))
        page = self.page()
        for wanted in ('href="viewer/hand20.html#look=balanced"', 'href="viewer/hand20.html#look=bare"',
                       'href="slim/organic/assembly.step"', 'href="print/index.html"',
                       'href="print/1-check/index.html"', 'href="print/size-check/sheet-A4.pdf"', ">US Letter<",
                       'href="viewer/hand20.html"', 'href="#cad"', 'href="../slim/"', ">Seam<",
                       "Baseline, preliminary", "Not built.", "Clearance in any pose", ">Heat<"):
            self.assertIn(wanted, page)
        # The front page sends people to the kits, never to a pile of print files.
        self.assertNotIn(".3mf", page)
        self.assertNotIn("printing/", page)
        self.assertNotIn("Draft", page)
        self.assertEqual(check.check(self.root, self.config)[0], [])

    def test_size_sheets_and_unpowered_hand_are_on_the_opening_screen(self):
        library(self.root, **{"2-passive-hand/index.html": "<p>kit</p>"})
        self.assertTrue(self.build()[0])
        header = self.page().split("</header>")[0]
        for wanted in ("print/size-check/sheet-A4.pdf", "print/size-check/sheet-Letter.pdf", "print/2-passive-hand/index.html"):
            self.assertIn(f'href="{wanted}"', header)
        # Never a link to a kit this release does not carry.
        shutil.rmtree(self.root / "dist/print/2-passive-hand")
        library(self.root)
        self.assertTrue(self.build()[0])
        self.assertNotIn("Unpowered hand", self.page().split("</header>")[0])

    def test_prefers_canonical_size_check_and_rejects_stale_packaged_pdfs(self):
        # Matching canonical docs/size-check PDFs are preferred over dist/print/size-check.
        put(self.root, "docs/size-check/sheet-A4.pdf", "%PDF-1.7\n")
        put(self.root, "docs/size-check/sheet-Letter.pdf", "%PDF-1.7\n")
        ok, missing, errors, _ = self.build()
        self.assertEqual((ok, missing, errors), (True, [], []))
        page = self.page()
        self.assertIn('href="../docs/size-check/sheet-A4.pdf"', page)
        self.assertIn('href="../docs/size-check/sheet-Letter.pdf"', page)
        # Stale packaged PDF (differs from canonical docs/size-check) fails release and leaves no index.
        put(self.root, "docs/size-check/sheet-A4.pdf", "%PDF-1.7\n%updated\n")
        ok, missing, errors, _ = self.build()
        self.assertFalse(ok)
        self.assertTrue(any("is stale (differs from docs/size-check/sheet-A4.pdf)" in e for e in errors), errors)
        self.assertFalse((self.root / "dist/index.html").exists())

    def test_rejects_outdated_size_sheet_digests_renamed_duplicates_internal_review_and_cad_drift(self):
        # Pre-R120-L8 Option C size-check PDFs (f2f39a6f / dfc38afb) and older provisional PDFs
        # must all be blocked on a non-draft R120 L8 release until regenerated against R120 L8.
        for blocked in (
            "11b48271e28dbadb487eb78813eea0cf721be9c306254208b62c61cfca0bb305",
            "fc3c2ddd0e2b981dfc8ebbfbb6cdd00258d24244a26032255b2673d1bbd222c8",
            "f2f39a6ff6eda637b23ec729781e5d06711db6e9077c95cadc63b18769aa54e5",
            "dfc38afb5a969b1eeb2da2ed04c5b52e88844ab99738db09b54790a3aa721977",
        ):
            self.assertIn(blocked, check.PROVISIONAL_SIZE_CHECK_DIGESTS)
            self.assertIn(blocked, check.NON_RELEASE_SIZE_CHECK_DIGESTS)

        final_a4 = b"%PDF-1.7\n%r120l8-fresh-a4\n"
        final_letter = b"%PDF-1.7\n%r120l8-fresh-letter\n"
        prov_a4 = b"%PDF-1.7\n%isolated-provisional-a4-fixture\n"
        prov_letter = b"%PDF-1.7\n%isolated-provisional-letter-fixture\n"
        prov_a4_sha = hashlib.sha256(prov_a4).hexdigest()
        prov_letter_sha = hashlib.sha256(prov_letter).hexdigest()
        prov_widths = json.dumps({"status": "provisional", "sources": {}}).encode("utf-8")
        orig_prov = dict(check.PROVISIONAL_SIZE_CHECK_DIGESTS)
        orig_nonrel = dict(check.NON_RELEASE_SIZE_CHECK_DIGESTS)
        check.PROVISIONAL_SIZE_CHECK_DIGESTS[prov_a4_sha] = "provisional A4 size-check PDF (isolated fixture)"
        check.PROVISIONAL_SIZE_CHECK_DIGESTS[prov_letter_sha] = "provisional Letter size-check PDF (isolated fixture)"
        check.NON_RELEASE_SIZE_CHECK_DIGESTS[prov_a4_sha] = "provisional A4 size-check PDF (isolated fixture)"
        check.NON_RELEASE_SIZE_CHECK_DIGESTS[prov_letter_sha] = "provisional Letter size-check PDF (isolated fixture)"
        try:
            # 1) Provisional PDFs & provisional widths.json fail a non-draft release even when docs/ and dist/print/ match.
            (self.root / "dist/print/size-check/sheet-A4.pdf").unlink()
            (self.root / "dist/print/size-check/sheet-Letter.pdf").unlink()
            put(self.root, "docs/size-check/hand20-size-check-A4.pdf", prov_a4)
            put(self.root, "docs/size-check/hand20-size-check-Letter.pdf", prov_letter)
            put(self.root, "docs/size-check/widths.json", prov_widths)
            library(self.root, **{
                "size-check/hand20-size-check-A4.pdf": prov_a4,
                "size-check/hand20-size-check-Letter.pdf": prov_letter,
            })
            (self.root / "dist/print/size-check/sheet-A4.pdf").unlink()
            (self.root / "dist/print/size-check/sheet-Letter.pdf").unlink()
            mf = json.loads((self.root / "dist/print/MANIFEST.json").read_text())
            mf["files"] = [r for r in mf["files"] if not r["path"].endswith(("sheet-A4.pdf", "sheet-Letter.pdf"))]
            (self.root / "dist/print/MANIFEST.json").write_text(json.dumps(mf))
            ok, _, errors, _ = self.build(draft=False)
            self.assertFalse(ok)
            self.assertTrue(any("provisional A4 size-check PDF" in e for e in errors), errors)
            self.assertTrue(any("widths.json: status is 'provisional'" in e for e in errors), errors)
            self.assertFalse((self.root / "dist/index.html").exists())
            # Draft build is still allowed with intelligible warnings (notes).
            ok_d, _, errors_d, notes_d = self.build(draft=True)
            self.assertTrue(ok_d, errors_d)
            self.assertTrue(any("provisional A4 size-check PDF" in n for n in notes_d), notes_d)
            self.assertTrue(any("widths.json: status is 'provisional'" in n for n in notes_d), notes_d)
            # 2) Swapping just ONE PDF or smuggling a provisional/outdated PDF under another filename/title is caught.
            put(self.root, "docs/size-check/hand20-size-check-A4.pdf", final_a4)
            put(self.root, "docs/size-check/hand20-size-check-Letter.pdf", final_letter)
            put(self.root, "docs/size-check/widths.json", json.dumps({"status": "final", "sources": {}}))
            put(self.root, "dist/print/size-check/hand20-size-check-A4.pdf", final_a4)
            put(self.root, "dist/print/size-check/hand20-size-check-Letter.pdf", final_letter)
            put(self.root, "dist/bonus/renamed-provisional-sheet.pdf", prov_a4)
            mf = json.loads((self.root / "dist/print/MANIFEST.json").read_text())
            for row in mf["files"]:
                p = self.root / "dist/print" / row["path"]
                row["sha256"] = hashlib.sha256(p.read_bytes()).hexdigest()
            (self.root / "dist/print/MANIFEST.json").write_text(json.dumps(mf))
            ok2, _, errors2, _ = self.build(draft=False)
            self.assertFalse(ok2)
            self.assertTrue(any("dist/bonus/renamed-provisional-sheet.pdf" in e and "provisional A4" in e for e in errors2), errors2)
            (self.root / "dist/bonus/renamed-provisional-sheet.pdf").unlink()
            # 3) Actual FINAL measured A4/Letter PDFs + widths.json status='final' + matching sources are accepted.
            put(self.root, "slim/fake_cad.py", "x = 1\n")
            fake_sha = hashlib.sha256((self.root / "slim/fake_cad.py").read_bytes()).hexdigest()
            put(self.root, "docs/size-check/widths.json", json.dumps({"status": "final", "sources": {"slim/fake_cad.py": fake_sha}}))
            ok3, _, errors3, _ = self.build(draft=False)
            self.assertTrue(ok3, errors3)
            inv = json.loads((self.root / "dist/inventory.json").read_text())
            self.assertIn("size_check", inv)
            self.assertEqual(inv["size_check"]["canonical"]["hand20-size-check-A4.pdf"],
                             hashlib.sha256(final_a4).hexdigest())
            self.assertEqual(inv["size_check"]["canonical"]["hand20-size-check-Letter.pdf"],
                             hashlib.sha256(final_letter).hexdigest())
            # 4) CAD source drift in widths.json fails non-draft release, succeeds as draft with warning.
            put(self.root, "slim/fake_cad.py", "x = 2\n")
            ok4, _, errors4, _ = self.build(draft=False)
            self.assertFalse(ok4)
            self.assertTrue(any("docs/size-check is stale: slim/fake_cad.py changed" in e for e in errors4), errors4)
            ok4d, _, errors4d, notes4d = self.build(draft=True)
            self.assertTrue(ok4d, errors4d)
            self.assertTrue(any("docs/size-check is stale: slim/fake_cad.py changed" in n for n in notes4d), notes4d)
            # 5) Print library marked internal review only fails non-draft release, warns on draft.
            put(self.root, "slim/fake_cad.py", "x = 1\n")
            mf["title"] = "HAND20 print kits (v25 — internal review only)"
            (self.root / "dist/print/MANIFEST.json").write_text(json.dumps(mf))
            ok5, _, errors5, _ = self.build(draft=False)
            self.assertFalse(ok5)
            self.assertTrue(any("internal review only" in e for e in errors5), errors5)
            ok5d, _, errors5d, notes5d = self.build(draft=True)
            self.assertTrue(ok5d, errors5d)
            self.assertTrue(any("internal review only" in n for n in notes5d), notes5d)
        finally:
            check.PROVISIONAL_SIZE_CHECK_DIGESTS.clear()
            check.PROVISIONAL_SIZE_CHECK_DIGESTS.update(orig_prov)
            check.NON_RELEASE_SIZE_CHECK_DIGESTS.clear()
            check.NON_RELEASE_SIZE_CHECK_DIGESTS.update(orig_nonrel)

    def test_zstd_blend_private_path_is_caught(self):
        import shutil
        import subprocess
        payload = b"BLENDER-v400\x00" + HOME.encode() + b"/secret.png\x00"
        try:
            from compression import zstd
            compressed = zstd.compress(payload)
        except ImportError:
            zstd_bin = shutil.which("zstd")
            if not zstd_bin:
                self.skipTest("neither Python 3.14 compression.zstd nor zstd CLI available")
            proc = subprocess.run([zstd_bin, "-q", "-c"], input=payload, capture_output=True, check=True, timeout=30)
            compressed = proc.stdout
        blend = put(self.root, "dist/native/leak.blend", compressed)
        errors, notes = check.check_contents(self.root / "dist", [blend])
        self.assertTrue(any("private path" in e for e in errors), (errors, notes))
        self.assertEqual(notes, [])

    def test_same_inputs_same_bytes_and_caches_left_out(self):
        self.build()
        first = [(self.root / "dist" / n).read_bytes() for n in ("index.html", "inventory.json", "SHA256SUMS")]
        put(self.root, "dist/.DS_Store", HOME)
        put(self.root, "dist/__pycache__/a.pyc", HOME)
        put(self.root, "slim/__pycache__/part.pyc", HOME)
        ok, _, errors, _ = self.build()
        self.assertEqual((ok, errors), (True, []))
        self.assertEqual(first, [(self.root / "dist" / n).read_bytes()
                                 for n in ("index.html", "inventory.json", "SHA256SUMS")])
        listed = [line.split("  ", 1)[1] for line in (self.root / "dist/SHA256SUMS").read_text().splitlines()]
        self.assertEqual(listed, sorted(listed))
        self.assertIn("inventory.json", listed)
        self.assertNotIn("SHA256SUMS", listed)
        self.assertFalse([n for n in listed if "DS_Store" in n or "pycache" in n])
        inventory = json.loads((self.root / "dist/inventory.json").read_text())
        self.assertNotIn("inventory.json", [f["path"] for f in inventory["files"]])
        self.assertIn("slim/part.py", [f["path"] for f in inventory["linked_outside_dist"]])

    def test_later_changes_are_caught(self):
        self.build()
        put(self.root, "dist/native/hand.step", "edited")
        put(self.root, "dist/native/new.step", "new")
        errors = "\n".join(check.check(self.root, self.config)[0])
        self.assertIn("native/hand.step: changed", errors)
        self.assertIn("native/new.step: not listed", errors)

    def test_part_folders_are_one_row_each(self):
        for name in ("a.step", "b.step"):
            put(self.root, f"dist/parts/slim/balanced/{name}")
        put(self.root, "dist/parts/slim/balanced/manifest.json", "{}")
        put(self.root, "dist/parts/baseline/mechanism/old.step")
        self.without_library()
        self.assertTrue(self.build()[0])
        page = self.page()
        self.assertIn('href="parts/slim/balanced/"', page)
        self.assertIn("Seam, part STEP files", page)
        self.assertNotIn("a.step", page)
        self.assertLess(page.index('id="cad"'), page.index('href="parts/slim/balanced/"'))
        self.assertLess(page.index('href="parts/slim/balanced/"'), page.index('id="print"'))
        self.assertGreater(page.index('href="parts/baseline/mechanism/"'), page.index('id="baseline"'))

    def test_extra_views_are_short_links(self):
        picture(self.root, "balanced_neutral_palm", ["balanced"])
        self.assertTrue(self.build()[0])
        self.assertIn('href="renders/balanced_neutral_palm.png">Palm</a>', self.page())

    def test_copied_kit_listed_once(self):
        source = self.root / "printing/kit/plate 1.3mf"
        source.parent.mkdir()
        source.write_bytes((self.root / "dist/print/plate 1.3mf").read_bytes())
        self.without_library()
        self.assertTrue(self.build()[0])
        self.assertEqual(self.page().count("plate%201.3mf"), 1)

    def test_dist_alone(self):
        self.config["source_links"] = False
        self.assertTrue(self.build()[0])
        self.assertNotIn('href="../', self.page())

    def test_urdf_physics_evidence_and_blend_links(self):
        put(self.root, "dist/slim/balanced/assembly.blend", "BLENDER")
        put(self.root, "dist/urdf/hand20_slim.urdf", "<robot name='hand20'/>")
        put(self.root, "dist/urdf/meshes/palm.stl", "solid p")
        put(self.root, "dist/physics/hand.xml", "<mujoco/>")
        put(self.root, "docs/evidence/actuator.md", "# Actuator evidence\n")
        self.assertTrue(self.build()[0])
        page = self.page()
        for wanted in ('href="slim/balanced/assembly.blend"', 'id="physics"', 'href="urdf/hand20_slim.urdf"',
                       'href="urdf/"', 'href="physics/hand.xml"', 'href="../docs/evidence/actuator.md"'):
            self.assertIn(wanted, page)
        self.assertNotIn("palm.stl", page)

    def test_leaves_a_foreign_page_alone(self):
        put(self.root, "dist/index.html", "mine")
        self.assertFalse(self.build()[0])
        self.assertEqual(self.page(), "mine")


class Gaps(Case):
    def test_missing_viewer(self):
        (self.root / "dist/viewer/hand20.html").unlink()
        self.refused("the 3D viewer")

    def test_draft_viewer(self):
        viewer(self.root, draft=True)
        self.refused("built with --draft")

    def test_diagnostic_export(self):
        export(self.root, "organic", diagnostic=True)
        self.refused("diagnostic export")

    def test_changed_mesh(self):
        put(self.root, "dist/slim/balanced/stl/part.stl", "other")
        self.refused("STL files missing or changed")

    def test_wrong_hand(self):
        export(self.root, "balanced", profile=None)
        self.refused("is not the slim hand")

    def test_render_of_the_other_hand_never_shown(self):
        picture(self.root, "balanced_neutral_portrait", ["balanced"],
                exports=[{"variant": "balanced", "profile": "baseline"}])
        self.refused("does not show the slim hand")
        self.assertTrue(self.build(draft=True)[0])
        self.assertNotIn('="renders/balanced_neutral_portrait', self.page())

    def test_stale_render(self):
        put(self.root, "dist/slim/organic/assembly.glb", "newer")
        self.refused("older organic export")

    def test_render_without_record(self):
        (self.root / "dist/renders/mechanical_neutral_portrait.json").unlink()
        self.refused("no render record")

    def test_baseline_viewer(self):
        put(self.root, "dist/viewer/hand20.html",
            '<script>{"schema":"hand20.viewer.v1","draft":false,"profile":"baseline","moves":"none","parts":[{"g":"transmission"}]}</script>')
        self.refused("shows the baseline hand")

    def test_work_image(self):
        put(self.root, "dist/renders/diagnostic_balanced.png")
        self.refused("named as a work image")

    def test_draft_says_so_and_shows_no_placeholder(self):
        (self.root / "dist/viewer/hand20.html").unlink()
        put(self.root, "dist/renders/diagnostic_balanced.png")
        for variant in VARIANTS:
            (self.root / f"dist/renders/{variant}_neutral_portrait.png").unlink()
        ok, missing, errors, _ = self.build(draft=True)
        self.assertEqual((ok, errors), (True, []))
        self.assertIn("Draft, not a release", self.page())
        self.assertIn("is a draft", check.check(self.root, self.config)[1][0])
        self.assertNotIn('="renders/diagnostic_balanced', self.page())
        self.assertNotIn("Rotate and inspect", self.page())
        self.assertNotIn("Rotate in 3D", self.page())
        self.assertEqual(self.page().count("<img"), 1)  # the line-up is the only real picture

    def test_check_results(self):
        put(self.root, "dist/validation/sweep.md", "# Sweep\n")
        put(self.root, "dist/validation/summary.json", json.dumps({"schema": "hand20.checks.v1", "checks": [
            {"title": "Hinge sweep", "status": "fail", "detail": "rubs", "file": "sweep.md"}]}))
        self.assertTrue(self.build()[0])
        self.assertIn('<li class="fail"><b>Fail</b>', self.page())


class Front(Case):
    def order(self, *names):
        page = self.page()
        return sorted(names, key=lambda n: page.index(f'="renders/{n}.png"'))

    def test_open_then_rest_then_flat(self):
        for pose in ("rest", "open"):
            picture(self.root, f"balanced_{pose}_portrait", ["balanced"], pose=pose)
        picture(self.root, "balanced_open_palm", ["balanced"], pose="open")
        self.assertTrue(self.build()[0])
        names = ("balanced_neutral_portrait", "balanced_open_palm", "balanced_rest_portrait", "balanced_open_portrait")
        self.assertEqual(self.order(*names), ["balanced_open_portrait", "balanced_rest_portrait",
                                              "balanced_neutral_portrait", "balanced_open_palm"])

    def test_mechanism_needs_a_three_quarter_view(self):
        (self.root / "dist/renders/mechanism_neutral_portrait.png").unlink()
        picture(self.root, "mechanism_neutral_palm", ["mechanism"])
        self.refused("a three-quarter (portrait) render of mechanism")

    def test_render_on_old_joints(self):
        export(self.root, "organic", skeleton_sha256="new")
        picture(self.root, "organic_neutral_portrait", ["organic"], exports=[
            {"variant": "organic", "profile": "slim", "skeleton_sha256": "old",
             "glb_sha256": hashlib.sha256(b"organic").hexdigest()}])
        self.refused("older joint axes")

    def test_filename_and_render_record_must_agree(self):
        # The sidecar and GLB are valid, but the image cannot prove the named look.
        picture(self.root, "mechanical_neutral_portrait", ["organic"])
        self.refused("render filename disagrees with render record exports")

    def test_contour_is_kept_apart(self):
        for name in ("CONTOUR.md", "config/layout.json", "contourcad/build.py"):
            put(self.root, f"dist/contour/{name}", "{}")
        self.assertTrue(self.build()[0])
        page = self.page()
        section = page[page.index('<section id="contour">'):page.index("</main>")]
        for wanted in ("alternate design study", "do not mix", 'href="contour/CONTOUR.md"',
                       ">Kinematics and settings<", ">Source<"):
            self.assertIn(wanted, section)
        self.assertEqual(page.count('href="contour/'), section.count('href="contour/'))

    def contour_viewer(self, name, edition):
        put(self.root, f"dist/contour/viewer/contour-{name}.html",
            '<script>{"schema":"hand20.contour.viewer.v1","edition":{"id":"%s"}}</script>' % edition)

    def test_contour_viewers_and_parts_total(self):
        self.contour_viewer("fork", "fork")
        self.contour_viewer("v42", "v42")
        put(self.root, "dist/contour/BOM_fork_revision_399.csv",
            "bucket,qty\nmachined_metal,103\npolymer_kobra_x_test,8\nfit_coupon,1\n")
        put(self.root, "dist/contour/BOM.csv", "bucket,qty\nmachined_metal,1\n")
        self.assertTrue(self.build()[0])
        section = self.page().split('<section id="contour">')[1]
        for wanted in ('href="contour/viewer/contour-fork.html"', 'href="contour/viewer/contour-v42.html"', "Mosrac J1506",
                       "Revised fork, the current version", "Not for the new glove", "<b>111 parts</b>", "Never built"):
            self.assertIn(wanted, section)
        self.assertLess(section.index("contour-fork.html"), section.index("contour-v42.html"))
        self.assertNotIn("contour-fitted.html", self.page())

    def test_viewer_moves_need_their_audit(self):
        viewer(self.root, moves="unaudited")
        self.refused("staged moves without a matching clearance audit")
        put(self.root, "dist/viewer/hand20.html", '<script>{"schema":"hand20.viewer.v1","draft":false,"profile":"slim"}</script>')
        self.refused("staged moves without a matching clearance audit")

    def test_glove_link_needs_a_page_that_holds_it(self):
        self.contour_viewer("fork", "fork")
        self.assertTrue(self.build()[0])
        self.assertNotIn("#cover=glove", self.page())
        for unsure, said in (("", "Drawn in Neutral, Graceful and Rest<"), ('"rest"', "Drawn in Neutral, Graceful and Rest. Fit in Rest to be confirmed<")):
            put(self.root, "dist/contour/viewer/contour-fork.html",
                '<script>{"schema":"hand20.contour.viewer.v1","edition":{"id":"fork"},'
                '"glove_poses":["neutral","graceful","rest"],"glove_unconfirmed":[%s]}</script>' % unsure)
            self.assertTrue(self.build()[0])
            page = self.page()
            self.assertIn('href="contour/viewer/contour-fork.html#cover=glove"', page)
            self.assertIn(said, page)

    def test_contour_viewer_of_another_version(self):
        self.contour_viewer("fork", "v42")
        self.refused("contour-fork.html does not hold that Contour version")
        self.assertTrue(self.build(draft=True)[0])
        self.assertNotIn('href="contour/viewer/contour-fork.html"><span', self.page())

    def test_film_is_optional_and_waits_for_a_click(self):
        self.assertTrue(self.build()[0])
        self.assertNotIn("<video", self.page())
        self.assertNotIn('href="#motion"', self.page())
        put(self.root, "dist/motion/hand20_slim_motion.mp4", "film")
        put(self.root, "dist/motion/pinch.png",
            b"\x89PNG\r\n\x1a\n" + struct.pack(">I4sII", 13, b"IHDR", 1440, 810) + b"\x08\x02\0\0\0")
        self.assertTrue(self.build()[0])
        page = self.page()
        player = page[page.index("<video"):page.index("</figure>")]
        for wanted in ("controls", "muted", "loop", 'preload="none"', 'poster="motion/pinch.png"', 'width="1440" height="810"',
                       'href="motion/hand20_slim_motion.mp4" download', "Simulated kinematics", "No hand has been built"):
            self.assertIn(wanted, player)
        self.assertNotIn("autoplay", page)
        self.assertIn("media-src 'self' file:", page)
        self.assertIn("motion/hand20_slim_motion.mp4", (self.root / "dist/SHA256SUMS").read_text())

    def test_every_kit_is_listed_even_without_a_group(self):
        self.config["print_groups"] = [{"title": "Start here", "kits": {"not-made": "Never shown"}}]
        self.assertTrue(self.build()[0])
        self.assertIn("More kits", self.page())
        self.assertIn('href="print/1-check/index.html"', self.page())
        self.assertNotIn("Never shown", self.page())

    def test_each_hand_has_its_cad_in_the_table(self):
        self.assertTrue(self.build()[0])
        for variant in VARIANTS:
            self.assertIn(f'href="slim/{variant}/assembly.step"', self.page())
            self.assertIn(f'href="slim/{variant}/assembly.glb"', self.page())

    def test_library_edited_afterwards(self):
        self.build()
        put(self.root, "dist/print/1-check/index.html", "<p>edited</p>")
        self.assertIn("after the print library was assembled", "\n".join(check.check(self.root, self.config)[0]))


class Integrity(Case):
    def test_links(self):
        for link, reason in (("gone.pdf", "is missing"), ("Native/hand.step", ""),
                             ("https://example.com/x.js", "leaves the disk"), ("/etc/hosts", "is absolute"),
                             ("../../outside", "outside the HAND20 folder")):
            with self.subTest(link=link):
                put(self.root, "dist/extra.html", f'<a href="{link}">x</a>')
                ok, _, errors, _ = self.build()
                self.assertFalse(ok)
                self.assertIn(repr(link), "\n".join(errors))
                self.assertIn(reason, "\n".join(errors))

    def test_network_stylesheet_and_css(self):
        put(self.root, "dist/extra.html", '<style>body{background:url(//cdn.example/a.png)}</style>')
        self.refused("leaves the disk")

    def test_links_inside_scripts_are_not_links(self):
        put(self.root, "dist/extra.html", "<script>s='<a href=\"nowhere\">'</script>")
        self.assertTrue(self.build()[0])

    def test_every_kind_of_private_path(self):
        for sample in (HOME, "/" + "home/someone/x", "C:" + "\\Users\\someone", "/private" + "/var/x",
                       "/var" + "/folders/ab", "/Vol" + "umes/Disk", "~" + "/Desktop/x", ".cache/" + "hand20-x",
                       "file:" + "///opt/x"):
            with self.subTest(sample=sample):
                put(self.root, "dist/validation/report.txt", sample)
                self.assertFalse(self.build()[0])

    def test_path_in_text(self):
        put(self.root, "dist/validation/report.json", json.dumps({"file": HOME}))
        self.refused("private path")

    def test_path_in_linked_source(self):
        put(self.root, "slim/part.py", f"P = '{HOME}'")
        self.refused("slim/part.py: private path")

    def test_path_inside_3mf(self):
        archive(self.root / "dist/print/bad.3mf", {"Metadata/x.config": HOME})
        self.refused("bad.3mf!Metadata/x.config: private path")

    def test_path_in_png_text(self):
        body = b"File\0\0" + zlib.compress(HOME.encode())
        chunk = struct.pack(">I4s", len(body), b"zTXt") + body + b"\0\0\0\0"
        put(self.root, "dist/renders/balanced_neutral_portrait.png", b"\x89PNG\r\n\x1a\n" + chunk)
        self.refused("text chunk): private path")

    def test_path_in_pdf_stream(self):
        put(self.root, "dist/drawings/H20-GA01.pdf",
            b"%PDF-1.7\nstream\n" + zlib.compress(HOME.encode()) + b"\nendstream")
        self.refused("(stream): private path")

    def test_gcode(self):
        put(self.root, "dist/print/plate.gcode", "G1 X0")
        self.refused("G-code must not ship")

    def test_gcode_in_3mf(self):
        archive(self.root / "dist/print/sliced.3mf", {"Metadata/plate_1.gcode": "G1"})
        self.refused("G-code inside an archive")

    def test_named_plate(self):
        archive(self.root / "dist/print/named.3mf", {"Metadata/model_settings.config": PLATE.format("Palm")})
        self.refused("named plater_name")

    def test_named_plate_element_body(self):
        xml = '<config><plate><metadata key="plater_name">Palm</metadata></plate></config>'
        archive(self.root / "dist/print/named_body.3mf", {"Metadata/model_settings.config": xml})
        self.refused("named plater_name")

    def test_broken_3mf(self):
        put(self.root, "dist/print/broken.3mf", "not a zip")
        self.refused("cannot be read")

    def test_symlink(self):
        (self.root / "dist/native/link.step").symlink_to(self.root / "dist/native/gone")
        self.refused("symlink")


def make_working_hand(
    root: Path,
    *,
    create_parents: bool = False,
    bare_sha: str | None = None,
    plate_sha: str | None = None,
    guard_screw: str = "M2x6",
    extra_plate_part: str | None = None,
    omit_cup: str | None = None,
    add_sources_sha256: bool = False,
    inherits_motion_pins: bool = False,
    hide_not_checked: bool = False,
    include_fcstd: bool = False,
    include_replay: bool = False,
) -> Path:
    """Create a synthetic 416-part dist/slim/working fixture for delivery tests."""
    folder = root / "dist/slim/working"
    if folder.exists():
        shutil.rmtree(folder)
    folder.mkdir(parents=True)
    bare_mf = root / "dist/slim/mechanism/manifest.json"
    plate_mf = root / "dist/slim/mechanical/manifest.json"
    skel_sha = "f" * 64
    if bare_mf.is_file():
        skel_sha = json.loads(bare_mf.read_text()).get("skeleton_sha256", skel_sha)

    stl_bytes = b"solid p\nendsolid p\n"
    stl_sha = hashlib.sha256(stl_bytes).hexdigest()
    put(folder, "stl/part.stl", stl_bytes)
    put(folder, "reference/cup.stl", stl_bytes)

    parts = []
    # 25 looms + 382 generic parts + four guard screws + cast thumb pad.
    for i in range(25):
        parts.append({"name": f"loom_{i:02d}", "process": "reference", "printable": False,
                      "stl": "stl/part.stl", "stl_sha256": stl_sha, "solids": 1})
    for i in range(382):
        parts.append({"name": f"bare_part_{i:03d}", "process": "machine", "printable": False,
                      "stl": "stl/part.stl", "stl_sha256": stl_sha, "solids": 1})
    for i in range(1, 5):
        grip = 3.9 if "8" in guard_screw else 1.9
        sku = f"ISO 14581 {guard_screw}"
        parts.append({"name": f"palm_guard_{i}_screw", "process": "buy", "printable": False,
                      "sku": sku, "meta": {"grip_mm": grip, "sku": sku},
                      "stl": "stl/part.stl", "stl_sha256": stl_sha, "solids": 1})
    parts.append({"name": "thumb_ip_pad", "process": "cast", "material": "elastomer_40A", "printable": False,
                  "stl": "reference/cup.stl", "stl_sha256": stl_sha, "solids": 1})
    for cup in check.WORKING_CUPS:
        if cup == omit_cup:
            continue
        parts.append({"name": cup, "process": "cast", "material": "elastomer_40A", "printable": False,
                      "stl": "reference/cup.stl", "stl_sha256": stl_sha, "solids": 1})
    if extra_plate_part:
        parts.append({"name": extra_plate_part, "process": "print", "printable": True,
                      "stl": "stl/part.stl", "stl_sha256": stl_sha, "solids": 1})

    if create_parents:
        for path in (bare_mf, plate_mf):
            data = json.loads(path.read_bytes())
            if path == bare_mf:
                data["parts"] = parts[:412]
            else:
                data["parts"] = parts + [dict(parts[25], name=f"plate_cover_{i}") for i in range(27)]
                data["sources_sha256"] = source_table()
            put(path.parent, "stl/part.stl", stl_bytes)
            put(path.parent, "reference/cup.stl", stl_bytes)
            path.write_text(json.dumps(data), encoding="utf-8")
    if bare_sha is None:
        bare_sha = check.sha256(bare_mf)
    if plate_sha is None:
        plate_sha = check.sha256(plate_mf)
    sources = json.loads(plate_mf.read_bytes())["sources_sha256"]
    motion = {"audited": False, "inherits_motion_pins": inherits_motion_pins, "plate_curl_gap_mm": 2.2}
    manifest = {
        "schema": "hand20.export.v1",
        "profile": "slim",
        "variant": "working",
        "pose": "neutral",
        "module": "all",
        "diagnostic": False,
        "errors": [],
        "skeleton_sha256": skel_sha,
        "step": "assembly.step",
        "glb": "assembly.glb",
        "motion": motion,
        "not_checked": [] if hide_not_checked else ["cup retention, stretch, wear and grip", "motion of this 416-part hand"],
        "parts": parts,
    }
    if add_sources_sha256:
        manifest["sources_sha256"] = {"slim/palm.py": "0" * 64}
    put(folder, "assembly.step", "ISO-10303-21;\nEND-ISO-10303-21;\n")
    put(folder, "assembly.glb", b"glTF" + b"\x00" * 16)
    put(folder, "bom.csv", "name,quantity\n")
    put(folder, "bom_delta.csv", "change,name\nadd,plate_index_dip_cup\n")
    if include_fcstd:
        archive(folder / "assembly.FCStd", {"Document.xml": "<doc/>"})
    m_bytes = (json.dumps(manifest, indent=1, sort_keys=True) + "\n").encode("utf-8")
    put(folder, "manifest.json", m_bytes)
    proof = {
        "schema": "hand20.working_hand.v2",
        "variant": "working",
        "pose": "neutral",
        "parts": len(parts),
        "solids": len(parts),
        "manifest_sha256": hashlib.sha256(m_bytes).hexdigest(),
        "parents": {
            "bare_manifest_sha256": bare_sha,
            "plate_manifest_sha256": plate_sha,
            "skeleton_sha256": skel_sha,
            "wire_stamp": json.loads((root / "slim/wiring/summary.json").read_bytes())["stamp"],
            "sources_table_sha256": hashlib.sha256(json.dumps(sources, sort_keys=True).encode()).hexdigest(),
        },
        "proof": {"identical_to_bare": 412, "identical_to_plate": 4, "altered": 0, "removed": 0},
        "motion": motion,
    }
    put(folder, "working_hand.json", json.dumps(proof, indent=1, sort_keys=True) + "\n")
    sums = "".join(
        f"{hashlib.sha256(p.read_bytes()).hexdigest()}  {p.relative_to(folder).as_posix()}\n"
        for p in sorted(folder.rglob("*")) if p.is_file() and p.name != "SHA256SUMS"
    )
    put(folder, "SHA256SUMS", sums)
    if include_replay:
        put(root, "dist/working/pickup_replay.html", "<!doctype html><title>Replay</title><p>Offline replay</p>")
        inv_416 = {
            "schema": "hand20.working_hand.motion_inventory.v1",
            "variant": "working",
            "skeleton_sha256": skel_sha,
            "manifest_sha256": hashlib.sha256(m_bytes).hexdigest(),
            "parts": {},
        }
        inv_416_bytes = (json.dumps(inv_416, indent=1) + "\n").encode("utf-8")
        put(root, "dist/working/motion_inventory.json", inv_416_bytes)
        allow_416 = {
            "schema": "hand20.working_hand.motion_allowlist.v1",
            "variant": "working",
            "parts": 416,
            "skeleton_sha256": skel_sha,
            "inventory_sha256": hashlib.sha256(json.dumps(inv_416, sort_keys=True).encode()).hexdigest(),
            "hinges": {"j1": {}},
            "moves": {"m1": {}},
        }
        put(root, "dist/working/motion_allowlist.json", json.dumps(allow_416, indent=1) + "\n")
        inv_443 = {
            "schema": "hand20.slim.motion_inventory.v1",
            "variant": "mechanical",
            "skeleton_sha256": skel_sha,
            "parts": {},
        }
        inv_443_bytes = (json.dumps(inv_443, indent=1) + "\n").encode("utf-8")
        put(root, "dist/working/plate_motion_inventory.json", inv_443_bytes)
        allow_443 = {
            "schema": "hand20.slim.motion_allowlist.v1",
            "parts": 443,
            "skeleton_sha256": skel_sha,
            "inventory_sha256": hashlib.sha256(json.dumps(inv_443, sort_keys=True).encode()).hexdigest(),
            "hinges": {"j1": {}},
            "moves": {"m1": {}},
        }
        put(root, "dist/working/plate_motion_allowlist.json", json.dumps(allow_443, indent=1) + "\n")
        png_bytes = b"\x89PNG\r\n\x1a\n" + b"\x00" * 16
        put(root, "dist/working/working_hand_sheet.png", png_bytes)
        put(root, "dist/working/working_hand_sheet.json", json.dumps({
            "image_sha256": hashlib.sha256(png_bytes).hexdigest(),
            "exports": {"working": [{"manifest_sha256": hashlib.sha256(m_bytes).hexdigest(), "parts": 416}]},
        }, indent=1) + "\n")
        put(root, "tools/working_hand/README.md", "# Exposed working hand\n")
    return folder


class WorkingHandDelivery(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.root = Path(temporary.name).resolve() / "hand20"
        self.root.mkdir()
        self.config = load_config()
        release(self.root)

    def build(self, draft=False):
        return build.build(self.root, self.config, draft=draft)

    def test_working_hand_first_class_section_and_working_only_draft_browsing(self):
        make_working_hand(self.root, include_fcstd=True, include_replay=True)
        # 1) Full release with dist/slim/working succeeds and surfaces first-class links & warnings.
        ok, missing, errors, _ = self.build(draft=False)
        self.assertEqual((ok, missing, errors), (True, [], []))
        page = (self.root / "dist/index.html").read_text(encoding="utf-8")
        self.assertIn('id="working"', page)
        self.assertIn("Working hand (416)", page)
        self.assertIn("slim/working/assembly.step", page)
        self.assertIn("slim/working/assembly.glb", page)
        self.assertIn("slim/working/assembly.FCStd", page)
        self.assertIn("slim/working/bom_delta.csv", page)
        self.assertIn("slim/working/working_hand.json", page)
        self.assertIn("working/pickup_replay.html", page)
        self.assertIn("working/motion_allowlist.json", page)
        self.assertIn("working/plate_motion_allowlist.json", page)
        self.assertIn("working/working_hand_sheet.png", page)
        self.assertIn("does not inherit bare/Plate motion pins", page)
        self.assertIn("physical build is untested", page)
        self.assertIn("416 Working-hand motion audit", page)
        self.assertIn("443 Plate motion audit", page)
        self.assertIn("tools/working_hand/README.md", page)
        self.assertIn("M2×6", page)
        self.assertIn("NOT a cover and NOT a release variant", page)

        # 2) Working-only handoff (covers/renders/viewer pending) browses cleanly under --draft
        #    without weakening non-draft full release requirements.
        for pending in ("dist/slim/balanced", "dist/slim/organic", "dist/renders", "dist/viewer"):
            shutil.rmtree(self.root / pending)
        ok_rel, missing_rel, _, _ = self.build(draft=False)
        self.assertFalse(ok_rel)
        self.assertTrue(missing_rel)
        ok_draft, _, errs_draft, _ = self.build(draft=True)
        self.assertEqual((ok_draft, errs_draft), (True, []))
        draft_page = (self.root / "dist/index.html").read_text(encoding="utf-8")
        self.assertIn('id="working"', draft_page)
        self.assertIn("slim/working/assembly.step", draft_page)

    def test_working_hand_rejects_stale_219_m2x8_cup_count_parent_mismatch_and_hidden_holds(self):
        # 1) Stale 219 parent hash rejected.
        make_working_hand(self.root, bare_sha="76a4d1009ede45d387e142ff105fb9fd9df18fee37fcd73edd635220152cf4af")
        ok, _, errs, _ = self.build(draft=True)
        self.assertFalse(ok)
        self.assertTrue(any("stale final-core219" in e for e in errs), errs)

        # 2) M2x8 guard screw rejected (belongs to Plate only).
        make_working_hand(self.root, guard_screw="M2x8")
        ok, _, errs, _ = self.build(draft=True)
        self.assertFalse(ok)
        self.assertTrue(any("M2x8 belongs to Plate" in e for e in errs), errs)

        # 3) Missing cup or extra Plate part rejected.
        make_working_hand(self.root, omit_cup="plate_little_dip_cup")
        ok, _, errs, _ = self.build(draft=True)
        self.assertFalse(ok)
        self.assertTrue(any("exactly 416" in e for e in errs), errs)

        make_working_hand(self.root, omit_cup="plate_little_dip_cup", extra_plate_part="plate_index_dip_nail")
        ok, _, errs, _ = self.build(draft=True)
        self.assertFalse(ok)
        self.assertTrue(any("exactly the 4 dip cups" in e for e in errs), errs)

        # 4) sources_sha256 smuggled into working manifest rejected.
        make_working_hand(self.root, add_sources_sha256=True)
        ok, _, errs, _ = self.build(draft=True)
        self.assertFalse(ok)
        self.assertTrue(any("sources_sha256" in e for e in errs), errs)

        # 5) Hiding safety/held statuses rejected.
        make_working_hand(self.root, inherits_motion_pins=True, hide_not_checked=True)
        ok, _, errs, _ = self.build(draft=True)
        self.assertFalse(ok)
        self.assertTrue(any("inherits_motion_pins=false" in e for e in errs), errs)
        self.assertTrue(any("not_checked" in e for e in errs), errs)

        # 6) Mismatched parent SHA vs sibling dist/slim/mechanism rejected.
        make_working_hand(self.root, bare_sha="1" * 64)
        ok, _, errs, _ = self.build(draft=True)
        self.assertFalse(ok)
        self.assertTrue(any("bare_manifest_sha256" in e and "mechanism/manifest.json" in e for e in errs), errs)

        # 7) Tampered file vs internal SHA256SUMS rejected.
        folder = make_working_hand(self.root)
        put(folder, "bom_delta.csv", "tampered\n")
        ok, _, errs, _ = self.build(draft=True)
        self.assertFalse(ok)
        self.assertTrue(any("bom_delta.csv: changed vs dist/slim/working/SHA256SUMS" in e for e in errs), errs)

        # 8) Stale 416 motion inventory, mismatched allowlist inventory_sha256, and stale render sheet rejected.
        make_working_hand(self.root, include_replay=True)
        inv_path = self.root / "dist/working/motion_inventory.json"
        inv_d = json.loads(inv_path.read_text())
        inv_d["manifest_sha256"] = "0" * 64
        inv_path.write_text(json.dumps(inv_d))
        ok, _, errs, _ = self.build(draft=True)
        self.assertFalse(ok)
        self.assertTrue(any("motion_inventory.json manifest_sha256 is stale" in e for e in errs), errs)
        self.assertTrue(any("motion_allowlist.json inventory_sha256 does not match" in e for e in errs), errs)

        make_working_hand(self.root, include_replay=True)
        sheet_j = self.root / "dist/working/working_hand_sheet.json"
        sd = json.loads(sheet_j.read_text())
        sd["exports"]["working"][0]["manifest_sha256"] = "0" * 64
        sheet_j.write_text(json.dumps(sd))
        ok, _, errs, _ = self.build(draft=True)
        self.assertFalse(ok)
        self.assertTrue(any("working_hand_sheet.json working manifest_sha256 is stale" in e for e in errs), errs)

    def test_pack240_working_viewer_a2_relief_rig_renders_and_negative_guards(self):
        import zipfile
        folder = make_working_hand(self.root, include_replay=True)
        stock_mf = json.loads((folder / "manifest.json").read_text())
        stock_skel = stock_mf["skeleton_sha256"]
        stock_mf_sha = hashlib.sha256((folder / "manifest.json").read_bytes()).hexdigest()
        stock_glb_sha = hashlib.sha256((folder / "assembly.glb").read_bytes()).hexdigest()

        # A bare legacy marker must neither authorize the viewer nor leak via extras.
        old = put(self.root, "dist/working/hand20-working-416.html",
                  '<html><script>{"schema":"hand20.working_viewer.v1","draft":false,"profile":"slim","moves":"audited"}</script></html>')
        ok, missing, errors, _ = self.build(draft=True)
        self.assertFalse(ok)
        self.assertTrue(any("working viewer" in e for e in missing))
        self.assertTrue(any("working viewer" in e for e in errors))
        self.assertNotIn('href="working/hand20-working-416.html', (self.root / "dist/index.html").read_text())
        old.unlink()

        # Independent renders, rig, FreeCAD, reports and A2 remain available without the viewer.
        png_bytes = b"\x89PNG\r\n\x1a\n\x00\x00\x00\rIHDR\x00\x00\x00\x01\x00\x00\x00\x01\x08\x02\x00\x00\x00\x90wS\xde"
        for rname, pose, gsha in (
            ("slim_working_hero_portrait", "hero", "a" * 64),
            ("slim_working_neutral_portrait", "neutral", stock_glb_sha),
        ):
            put(self.root, f"dist/working/renders/{rname}.png", png_bytes)
            put(self.root, f"dist/working/renders/{rname}.json", json.dumps({
                "schema": "hand20.render.v1", "view": "portrait", "pose": pose,
                "exports": [{"variant": "working", "profile": "slim",
                             "skeleton_sha256": stock_skel, "glb_sha256": gsha}],
            }))
        blend = put(self.root, "dist/native/hand20_slim_working416_staged_rig.blend", b"BLENDER")
        mp4 = put(self.root, "dist/working/rig/hand20_slim_working416_motion_1440.mp4", b"\x00\x00\x00\x18ftypmp42")
        put(self.root, "dist/working/rig/proof_frames/0073.png", png_bytes)
        put(self.root, "dist/working/rig/SUMMARY.json", json.dumps({
            "schema": "hand20.rig238.summary.v1", "variant": "working", "parts": 416,
            "parent_manifest_sha256": stock_mf_sha, "check_wired_ok": True,
            "blend": {"sha256": hashlib.sha256(blend.read_bytes()).hexdigest()},
            "mp4": {"sha256": hashlib.sha256(mp4.read_bytes()).hexdigest()},
        }))
        fc_path = self.root / "dist/native/hand20-slim-working-pose.FCStd"
        with zipfile.ZipFile(fc_path, "w") as zf:
            zf.writestr("Document.xml", "<Document/>")
        put(self.root, "dist/working/grip/SUMMARY.md", "# Matched mu=0.25 grip summary\n")
        put(self.root, "dist/working/grip/ERRATA.md", "# Friction errata\n")
        put(self.root, "dist/working/reports/SEATPROOF236_REPORT.md", "# Seatproof236\n")
        put(self.root, "dist/working/reports/WITHDRAW236_REPORT.md", "# Withdraw236\n")

        # Separate A2 little-cup relief export (415 unchanged + plate_little_dip_cup_relief).
        a2_dir = self.root / "dist/slim/working_little_relief"
        a2_parts = []
        for p in stock_mf["parts"]:
            row = dict(p)
            if row["name"] == "plate_little_dip_cup":
                row["name"] = "plate_little_dip_cup_relief"
            a2_parts.append(row)
        for p in a2_parts:
            if not (a2_dir / p["stl"]).exists():
                put(a2_dir, p["stl"], (folder / p["stl"]).read_bytes())
        put(a2_dir, "assembly.step", "ISO-10303-21;")
        put(a2_dir, "assembly.glb", "glb-a2")
        put(a2_dir, "bom.csv", "part,qty\n")
        put(a2_dir, "bom_delta.csv", "action,part\nreplace,plate_little_dip_cup_relief\n")
        put(a2_dir, "parts/plate_little_dip_cup_relief.step", "ISO-10303-21;")
        put(a2_dir, "parts/plate_little_dip_cup_relief.stl", "solid cup")
        put(a2_dir, "proof/motion_416.json", json.dumps({"ok": True}))
        put(a2_dir, "proof/motion_443.json", json.dumps({"ok": True}))
        a2_mf = {
            "schema": "hand20.export.v1", "profile": "slim", "variant": "working_little_relief",
            "pose": "neutral", "module": "all", "step": "assembly.step", "glb": "assembly.glb",
            "skeleton_sha256": stock_skel,
            "derived_from": {"manifest_sha256": stock_mf_sha, "variant": "working",
                             "replaced": {"plate_little_dip_cup": "plate_little_dip_cup_relief"}},
            "motion": {"audited": False, "inherits_motion_pins": False},
            "not_checked": ["cup relief under load, casting or on a printed part"],
            "parts": a2_parts,
        }
        put(a2_dir, "manifest.json", json.dumps(a2_mf))
        a2_mf_sha = hashlib.sha256((a2_dir / "manifest.json").read_bytes()).hexdigest()
        a2_fin = {
            "schema": "hand20.working_finish.v1", "variant": "working_little_relief", "parts": 416,
            "manifest_sha256": a2_mf_sha,
            "provenance": {"stock_416_manifest_sha256": stock_mf_sha},
            "replaced": {"in": {"name": "plate_little_dip_cup_relief"}, "out": {"name": "plate_little_dip_cup"}},
            "unchanged": {"manifest_rows_identical": 415, "mesh_files_identical": 415,
                          "glb": {"meshes_identical": 415, "meshes_replaced": 1}},
        }
        put(a2_dir, "finish.json", json.dumps(a2_fin))
        sums_lines = [
            f"{hashlib.sha256(p.read_bytes()).hexdigest()}  {p.relative_to(a2_dir).as_posix()}\n"
            for p in sorted(a2_dir.rglob("*")) if p.is_file() and p.name != "SHA256SUMS"
        ]
        put(a2_dir, "SHA256SUMS", "".join(sums_lines))

        ok, _, errors, _ = self.build(draft=True)
        self.assertTrue(ok, errors)
        page = (self.root / "dist/index.html").read_text()
        self.assertIn('id="working"', page)
        for wanted in (
            "slim/working/assembly.step",
            'id="working-a2"',
            "slim/working_little_relief/assembly.step",
            "slim/working_little_relief/parts/plate_little_dip_cup_relief.step",
            "working/rig/hand20_slim_working416_motion_1440.mp4",
            "native/hand20_slim_working416_staged_rig.blend",
            "native/hand20-slim-working-pose.FCStd",
            "working/grip/SUMMARY.md",
            "working/reports/SEATPROOF236_REPORT.md",
            "working/reports/WITHDRAW236_REPORT.md",
        ):
            self.assertIn(wanted, page)

        # Negative 1: A2 borrowing stock motion pins must fail check_working_hand.
        a2_mf["motion"]["inherits_motion_pins"] = True
        put(a2_dir, "manifest.json", json.dumps(a2_mf))
        errs = check.check_working_hand(self.root, self.config)
        self.assertTrue(any("no stock motion pin borrowing" in e for e in errs), errs)

        # Negative 2: A2 mismatched proof label must fail check_working_hand.
        a2_mf["motion"]["inherits_motion_pins"] = False
        put(a2_dir, "manifest.json", json.dumps(a2_mf))
        a2_fin["replaced"]["in"]["name"] = "plate_little_dip_cup"
        put(a2_dir, "finish.json", json.dumps(a2_fin))
        errs2 = check.check_working_hand(self.root, self.config)
        self.assertTrue(any("replaced in/out labels" in e for e in errs2), errs2)

        # Negative 3: Stale compare236 file inside dist/working/grip/ must fail check_working_hand.
        put(self.root, "dist/working/grip/compare236_notes.md", "# Stale\n")
        errs3 = check.check_working_hand(self.root, self.config)
        self.assertTrue(any("stale compare236" in e for e in errs3), errs3)

    def test_experience254_appendix_section_coverings_separation_and_first_run_links(self):
        make_working_hand(self.root, include_replay=True)
        put(self.root, "dist/native/hand20_slim_working416_white.blend", b"BLENDER")
        put(self.root, "dist/intake/hand20-j1506-intake-A4.pdf", b"%PDF-1.4\n%%EOF\n")
        put(self.root, "dist/intake/j1506_leaded_sample_request_en.txt", "J1506 inquiry\n")
        # Portable engineering-study appendix (separate from stock dist/print/ and dist/slim/).
        app_root = self.root / "dist/appendix/astra-fit245"
        put(app_root, "views/inspection.pdf", b"%PDF-1.4\n%%EOF\n")
        put(app_root, "README.md", "# Trial study\nSee [sheets](views/inspection.pdf) and [step](geometry/j10_marked_threading.step).\n")
        put(app_root, "METHOD.md", "# Method\n")
        put(app_root, "geometry/j10_marked_threading.step", "ISO-10303-21;\nEND-ISO-10303-21;\n")
        put(app_root, "geometry/factory_held.step", "ISO-10303-21;\nEND-ISO-10303-21;\n")
        put(app_root, "SHA256SUMS", "0" * 64 + "  README.md\n")

        ok, _missing, errs_b, _notes = build.build(self.root, self.config, draft=True)
        self.assertTrue(ok)
        self.assertEqual(errs_b, [])
        page = (self.root / "dist/index.html").read_text(encoding="utf-8")
        # Dedicated appendix section with explicit trial-only + J10 wording and relative links.
        self.assertIn('<section id="appendix">', page)
        self.assertIn("appendix/astra-fit245/views/inspection.pdf", page)
        self.assertIn("appendix/astra-fit245/README.md", page)
        self.assertIn("appendix/astra-fit245/geometry/j10_marked_threading.step", page)
        self.assertIn("alternative fixed straight-exit feed nominally clears", page)
        self.assertIn("loose housing body alone is not enough", page)
        self.assertIn("no OEM connector or motor determination", page)
        self.assertIn("Trial designs ONLY", page)
        # The actual primary ordering and deep links are exercised on the audited page
        # by test_working_viewer.py. This portable appendix fixture carries no playback data.
        self.assertIn('id="coverings"', page)
        self.assertIn('id="working"', page)
        self.assertIn("R120 L8", page)
        self.assertNotIn("Seam232", page)
        self.assertNotIn("2e-seam-film-nails", page)
        for needle in (
            "slim/working/assembly.step",
            "slim/working/assembly.glb",
            "native/hand20_slim_working416_white.blend",
            "intake/hand20-j1506-intake-A4.pdf",
            "intake/j1506_leaded_sample_request_en.txt",
        ):
            self.assertIn(needle, page)
        # Strict check.py passes with zero link/path/safety errors.
        errors, _ = check.check(self.root, self.config)
        self.assertEqual(errors, [], errors)

    def test_delivery256_r120_only_guards_reject_old_stamps_and_pre_v39_print(self):
        make_working_hand(self.root, include_replay=False)
        forged = put(self.root, "dist/working/hand20-working-416.html",
                     '<script type="application/json" id="spec">{"schema":"hand20.working_viewer.r120l8.v1",'
                     '"draft":false,"profile":"slim","mount":"HAND20_R120_L8","moves":"audited",'
                     '"poses":["neutral","pinch_index"]}</script>')
        ok, missing, errors, _ = self.build()
        self.assertFalse(ok)
        self.assertTrue(any("working viewer" in e for e in missing + errors))
        self.assertFalse((self.root / "dist/index.html").exists())
        forged.unlink()
        ok, _, errors, _ = self.build(draft=True)
        self.assertTrue(ok, errors)
        self.assertNotIn("#pose=pinch_index", (self.root / "dist/index.html").read_text())

        # Negative 1: pre-R120-L8 profile_sha256 in dist/slim/mechanism/manifest.json must fail check_r120_only.
        mf_path = self.root / "dist/slim/mechanism/manifest.json"
        mf_orig = mf_path.read_text(encoding="utf-8")
        mf_bad = json.loads(mf_orig)
        mf_bad["profile_sha256"] = "ece28c7a6544778cd8ac1f73fe6442ad8ed321ced54e6c809fa430fd55c2b26b"
        mf_bad["wire_stamp"] = "d2f6a8dfe4da8a88"
        mf_path.write_text(json.dumps(mf_bad), encoding="utf-8")
        r_errs = check.check_r120_only(self.root, self.config)
        self.assertTrue(any("superseded pre-R120-L8 Option C profile.json" in e for e in r_errs), r_errs)
        self.assertTrue(any("superseded pre-R120-L8 wire bank stamp" in e for e in r_errs), r_errs)
        mf_path.write_text(mf_orig, encoding="utf-8")

        # Negative 2: pre-v39 print library MANIFEST.json must fail check_r120_only.
        pmf = self.root / "dist/print/MANIFEST.json"
        pmf_orig = pmf.read_text(encoding="utf-8")
        pdata = json.loads(pmf_orig)
        pdata["edition"] = "v38 (pre-R120-L8)"
        pmf.write_text(json.dumps(pdata), encoding="utf-8")
        r_errs2 = check.check_r120_only(self.root, self.config)
        self.assertTrue(any("pre-v39 print library" in e for e in r_errs2), r_errs2)
        pmf.write_text(pmf_orig, encoding="utf-8")

    def test_resealed_working_mesh_cannot_disagree_with_manifest(self):
        folder = self.root / "dist/slim/working"
        path = folder / "stl/part.stl"
        path.write_text("solid other\nendsolid other\n")
        sums = "".join(
            f"{check.sha256(p)}  {p.relative_to(folder).as_posix()}\n"
            for p in sorted(folder.rglob("*")) if p.is_file() and p.name != "SHA256SUMS"
        )
        (folder / "SHA256SUMS").write_text(sums)
        errors = check.check_working_hand(self.root, self.config)
        self.assertTrue(any("mesh hash differs from manifest" in error for error in errors), errors)

    def test_resealed_working_part_swap_does_not_prove_parent_lineage(self):
        folder = self.root / "dist/slim/working"
        manifest_path = folder / "manifest.json"
        proof_path = folder / "working_hand.json"
        manifest = json.loads(manifest_path.read_bytes())
        proof = json.loads(proof_path.read_bytes())
        for part in ("bare_part_000", check.WORKING_CUPS[0]):
            with self.subTest(part=part):
                altered = json.loads(json.dumps(manifest))
                row = next(row for row in altered["parts"] if row["name"] == part)
                row["stl_sha256"] = "f" * 64
                manifest_path.write_text(json.dumps(altered))
                proof["manifest_sha256"] = check.sha256(manifest_path)
                proof_path.write_text(json.dumps(proof))
                # Keep the proof's declared counts and internal file manifest consistent.
                sums = "".join(
                    f"{check.sha256(path)}  {path.relative_to(folder).as_posix()}\n"
                    for path in sorted(folder.rglob("*")) if path.is_file() and path.name != "SHA256SUMS"
                )
                (folder / "SHA256SUMS").write_text(sums)
                errors = check.check_r120_only(self.root, self.config)
                self.assertTrue(any(part in error and "parent" in error for error in errors), errors)

    def test_readypack258_positive_r120_binding_yoke_links_kit8_exclusion_and_relocation(self):
        import package  # noqa: E402
        w_mp = self.root / "dist/slim/working/manifest.json"
        self.assertNotIn("wire_stamp", json.loads(w_mp.read_bytes()))
        self.assertEqual(check.check_r120_only(self.root, self.config), [])
        # Stage mock yoke machining STEP & UNPOWERED surrogate (using patched expected hashes for lightweight fixture).
        orig_step_sha = check.ACTIVE_R120L8_YOKE_MACHINING_STEP_SHA256
        orig_stl_sha = check.ACTIVE_R120L8_YOKE_SURROGATE_STL_SHA256
        fake_step = b"ISO-10303-21;\n/* R120_L8_CMC_yoke_17-4PH_H900_mm */\nEND-ISO-10303-21;\n"
        fake_stl = b"solid R120_L8_CMC_yoke_UNPOWERED_mm\nendsolid\n"
        put(self.root, "dist/machining/R120_L8_CMC_yoke_17-4PH_H900_mm.step", fake_step)
        put(self.root, "dist/fit-only/R120_L8_CMC_yoke_UNPOWERED_mm.stl", fake_stl)
        check.ACTIVE_R120L8_YOKE_MACHINING_STEP_SHA256 = hashlib.sha256(fake_step).hexdigest()
        check.ACTIVE_R120L8_YOKE_SURROGATE_STL_SHA256 = hashlib.sha256(fake_stl).hexdigest()
        try:
            # Update dist/print/MANIFEST.json to v39 so R120 check passes.
            pmf = self.root / "dist/print/MANIFEST.json"
            pd = json.loads(pmf.read_text(encoding="utf-8"))
            pd["edition"] = "v39 (R120 L8 test)"
            pmf.write_text(json.dumps(pd, indent=1) + "\n", encoding="utf-8")

            ok, _missing, errs_b, _notes = build.build(self.root, self.config, draft=True)
            self.assertTrue(ok, errs_b)
            self.assertEqual(errs_b, [])
            page = (self.root / "dist/index.html").read_text(encoding="utf-8")
            self.assertIn('id="yoke-r120"', page)
            self.assertIn("machining/R120_L8_CMC_yoke_17-4PH_H900_mm.step", page)
            self.assertIn("fit-only/R120_L8_CMC_yoke_UNPOWERED_mm.stl", page)
            self.assertIn("strictly excluded from Kit 8", page)

            # Relocation check via package.py create + verify!
            zpath = self.root.parent / "r120_reloc.zip"
            ok_p, _, p_errs = package.create(self.root, zpath, self.config, allow_draft=True)
            self.assertTrue(ok_p, p_errs)
            self.assertEqual(p_errs, [], p_errs)
            ok_v, _, v_errs, _ = package.verify(zpath, self.config, require_release=False)
            self.assertTrue(ok_v, v_errs)
            self.assertEqual(v_errs, [], v_errs)

            # Negative 1: wrong skeleton_sha256 (even if not in old forbidden list!) MUST fail positive binding.
            md = json.loads(w_mp.read_text(encoding="utf-8"))
            md["skeleton_sha256"] = "1" * 64
            w_mp.write_text(json.dumps(md), encoding="utf-8")
            r_errs = check.check_r120_only(self.root, self.config)
            self.assertTrue(any("skeleton_sha256" in e and "active R120 L8" in e for e in r_errs), r_errs)
            md["skeleton_sha256"] = check.ACTIVE_R120L8_SKELETON_SHA256
            w_mp.write_text(json.dumps(md), encoding="utf-8")

            # Negative 2: wire_stamp disagreement across primary manifests MUST fail positive binding.
            md["wire_stamp"] = "9999999999999999"
            w_mp.write_text(json.dumps(md), encoding="utf-8")
            r_errs2 = check.check_r120_only(self.root, self.config)
            self.assertTrue(any("disagree on wire_stamp" in e for e in r_errs2), r_errs2)
            del md["wire_stamp"]
            w_mp.write_text(json.dumps(md), encoding="utf-8")

            # Negative 3: UNPOWERED yoke surrogate placed inside Kit 8 MUST fail closed.
            put(self.root, "dist/print/8-slim-powered-parts/R120_L8_CMC_yoke_UNPOWERED_mm.stl", fake_stl)
            r_errs3 = check.check_r120_only(self.root, self.config)
            self.assertTrue(any("never be placed in 8-slim-powered-parts" in e.lower() for e in r_errs3), r_errs3)
        finally:
            check.ACTIVE_R120L8_YOKE_MACHINING_STEP_SHA256 = orig_step_sha
            check.ACTIVE_R120L8_YOKE_SURROGATE_STL_SHA256 = orig_stl_sha


if __name__ == "__main__":
    unittest.main()
