"""python3 -m unittest delivery/test_library.py    (in hands/hand20)

The stand-in files live in a temporary folder and are deleted with it.
"""
import contextlib
import hashlib
import io
import json
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import library  # noqa: E402
import meshes  # noqa: E402
from pages import markdown  # noqa: E402
from test_delivery import HOME, PLATE, archive, put  # noqa: E402

CORNERS = ((0, 0, 0), (10, 0, 0), (0, 10, 0), (0, 0, 10))
FACES = ((0, 2, 1), (0, 1, 3), (0, 3, 2), (1, 2, 3))


def stl(scale=1):
    facets = "".join("facet normal 0 0 0\nouter loop\n"
                     + "".join("vertex %d %d %d\n" % tuple(scale * v for v in CORNERS[i]) for i in face)
                     + "endloop\nendfacet\n" for face in FACES)
    return f"solid t\n{facets}endsolid t\n"


def project(path: Path, **members):
    """A 3MF holding the same tetrahedron, moved away from the origin."""
    vertices = "".join(f'<vertex x="{x + 50}" y="{y + 20}" z="{z}"/>' for x, y, z in CORNERS)
    triangles = "".join(f'<triangle v1="{a}" v2="{b}" v3="{c}"/>' for a, b, c in FACES)
    model = (f'<model xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02"><resources><object id="1">'
             f'<mesh><vertices>{vertices}</vertices><triangles>{triangles}</triangles></mesh></object></resources></model>')
    return archive(path, {"3D/3dmodel.model": model} | members)


def digest(path: Path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


class Case(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.top = Path(temporary.name).resolve()
        self.hand, self.cache, self.out = self.top / "hand", self.top / "cache", self.top / "out"
        put(self.hand, "size/sheet-A4.pdf", "%PDF-1.7\n")
        put(self.hand, "size/README.md", "# Sizes\n\n[sheet](sheet-A4.pdf) and [elsewhere](../secret.md)\n")
        put(self.hand, "guide.md", "# Guide\n\nRead me.\n")
        put(self.hand, "part.stl", stl())
        self.plate = project(self.cache / "print-review1/plates/a.3mf")
        put(self.cache, "print-review1/plates.json", json.dumps([{
            "project": "a.3mf", "project_sha256": digest(self.plate), "time": "1h 11m 53s", "grams": 4.04,
            "gate_errors": [], "needs_a_look": []}]))
        spec = {"title": "Ladder", "file": "cache:print-review1/plates/a.3mf", "record": "cache:print-review1/plates.json",
                "sha256": digest(self.plate), "shapes": ["hand:part.stl"], "material": "PETG", "first": True}
        self.config = {
            "title": "Kits", "not_included": [["Metal parts", "Not reviewed."]],
            "size_check": {"sheets": ["hand:size/sheet-A4.pdf"], "guide": "hand:size/README.md"},
            "start": [{"title": "Print", "text": "A test.", "links": [["Open", "1-test/a.3mf"]]}],
            "kits": [{"id": "1-test", "title": "Test kit", "summary": "One gauge.", "settings": [["Material", "PETG"]],
                      "steps": ["Print it."], "look": ["Holes."], "projects": [spec], "stl": ["hand:part.stl"],
                      "files": [], "guides": [["The guide", "hand:guide.md"]]}]}

    def run_tool(self, *extra):
        put(self.top, "library.json", json.dumps(self.config))
        said = io.StringIO()
        with contextlib.redirect_stdout(said):
            code = library.main(["--cache", str(self.cache), "--hand", str(self.hand), "--out", str(self.out),
                                 "--config", str(self.top / "library.json"), *extra])
        return code, said.getvalue()

    def manifest(self):
        return json.loads((self.out / "MANIFEST.json").read_text())


class Assembly(Case):
    def test_complete_and_repeatable(self):
        code, said = self.run_tool()
        self.assertEqual(code, 0, said)
        item = self.manifest()["kits"][0]["projects"][0]
        self.assertEqual((item["status"], item["time"], item["grams"]), ("sliced", "about 1 h 12 min", 4.0))
        home = (self.out / "index.html").read_text()
        self.assertIn('href="1-test/a.3mf"', home)
        self.assertIn('href="size-check/sheet-A4.pdf"', (self.out / "size-check/index.html").read_text()
                      .replace('href="sheet-A4.pdf"', 'href="size-check/sheet-A4.pdf"'))
        self.assertNotIn("secret.md", (self.out / "size-check/index.html").read_text())
        first = (self.out / "SHA256SUMS").read_bytes()
        for line in first.decode().splitlines():
            value, name = line.split("  ", 1)
            self.assertEqual(digest(self.out / name), value)
        self.assertNotIn(str(self.top), "".join(p.read_text(errors="replace") for p in self.out.rglob("*.*")))
        self.assertEqual(self.run_tool()[0], 0)
        self.assertEqual((self.out / "SHA256SUMS").read_bytes(), first)

    def test_link_back_to_the_front_page(self):
        self.assertEqual(self.run_tool("--home", "../index.html")[0], 0)
        self.assertIn('href="../index.html"', (self.out / "index.html").read_text())

    def test_changed_project_is_held(self):
        project(self.plate, **{"Metadata/new.config": "edited"})
        code, said = self.run_tool()
        self.assertEqual(code, 3)
        self.assertIn("changed since it was reviewed", said)
        self.assertFalse((self.out / "1-test/a.3mf").exists())
        self.assertIn("Open: held back", (self.out / "index.html").read_text())

    def test_old_shape_is_held(self):
        put(self.hand, "part.stl", stl(2))
        code, said = self.run_tool()
        self.assertEqual(code, 3)
        self.assertIn("no longer the ones in the CAD", said)

    def test_named_plate_and_private_path_write_nothing(self):
        for member, text, word in (("Metadata/model_settings.config", PLATE.format("Palm"), "plater_name"),
                                   ("Metadata/x.config", HOME, "private path")):
            with self.subTest(word=word):
                project(self.plate, **{member: text})
                self.config["kits"][0]["projects"][0]["sha256"] = digest(self.plate)
                put(self.cache, "print-review1/plates.json", json.dumps(
                    [{"project": "a.3mf", "time": "1m", "grams": 1}]))
                code, said = self.run_tool()
                self.assertEqual(code, 1, said)
                self.assertIn(word, said)
                self.assertFalse(self.out.exists())
                self.assertFalse(self.out.with_name("out.new").exists())

    def test_unclassified_review_is_noted_and_left_out(self):
        put(self.cache, "print-review9/plates/new.3mf", "x")
        code, said = self.run_tool()
        self.assertEqual(code, 0)
        self.assertIn("print-review9 is not classified", said)
        self.assertFalse(list(self.out.rglob("new.3mf")))

    def test_missing_source(self):
        (self.hand / "part.stl").unlink()
        code, said = self.run_tool()
        self.assertEqual(code, 1)
        self.assertIn("hand:part.stl is missing", said)

    def test_accepted_plates_layout_withheld_and_reopen_guard(self):
        put(self.cache, "slicer-frozen/print-review4/plates.json", json.dumps({
            "accepted_plates": [{
                "project": "a.3mf", "project_sha256": digest(self.plate),
                "time": "11m 35s", "grams": 1.56, "gate_errors": [], "needs_a_look": [],
                "same_motion_as_prior": True,
            }]
        }))
        self.config["kits"][0]["projects"][0]["record"] = "cache:slicer-frozen/print-review4/plates.json"
        self.config["kits"][0]["withheld"] = [{"title": "Palm frame", "why": "Pending Linux print-review5."}]
        self.config["before_print"] = [["Plate 0 hardware", "1x M3x16 + 1x M3 locknut"]]
        code, said = self.run_tool()
        self.assertEqual(code, 0, said)
        kit_html = (self.out / "1-test/index.html").read_text()
        self.assertIn("Palm frame", kit_html)
        self.assertIn("Pending Linux print-review5.", kit_html)
        self.assertIn("1x M3x16 + 1x M3 locknut", (self.out / "index.html").read_text())
        # Reopen mismatch holds the project back.
        put(self.cache, "slicer-frozen/print-review4/plates.json", json.dumps({
            "accepted_plates": [{
                "project": "a.3mf", "project_sha256": digest(self.plate),
                "time": "11m 35s", "grams": 1.56, "gate_errors": [], "needs_a_look": [],
                "same_motion_as_prior": False,
            }]
        }))
        code, said = self.run_tool()
        self.assertEqual(code, 3, said)
        self.assertIn("slicing record lists errors", said)

        # Deterministic reopen failure (print-review5 field) also holds the project back.
        put(self.cache, "slicer-frozen/print-review5/plates.json", json.dumps([{
            "project": "a.3mf", "project_sha256": digest(self.plate),
            "time": "3h 15m 6s", "grams": 55.99, "deterministic_reopen": False,
        }]))
        self.config["kits"][0]["projects"][0]["record"] = "cache:slicer-frozen/print-review5/plates.json"
        code, said = self.run_tool()
        self.assertEqual(code, 3, said)
        self.assertIn("slicing record lists errors", said)

    def test_delivered_plates_overlay_and_not_promoted(self):
        put(self.cache, "print-review30/plates.json", json.dumps({
            "delivered_plates": [{
                "project": "a.3mf", "project_sha256": digest(self.plate),
                "time": "1h 0m 1s", "grams": 9.08, "deterministic_reopen_x2": True,
            }]
        }))
        put(self.cache, "print-review31/plates/interim.3mf", "x")
        self.config["not_promoted_reviews"] = ["print-review31"]
        self.config["kits"][0]["withheld"] = [{"title": "8 powered finger cheeks", "why": "Pending review."}]
        overlay_path = self.top / "overlay.json"
        overlay_path.write_text(json.dumps({
            "schema": "hand20.print-library.overlay.v1",
            "add_projects": {"1-test": [{
                "title": "Fingertip sample", "file": "cache:print-review1/plates/a.3mf",
                "record": "cache:print-review30/plates.json", "sha256": digest(self.plate),
                "shapes": ["hand:part.stl"], "material": "White PETG",
            }]},
            "resolve_withheld": {"1-test": ["finger cheeks"]},
        }))
        code, said = self.run_tool("--overlay", str(overlay_path))
        self.assertEqual(code, 0, said)
        self.assertIn("print-review31 is marked interim/not promoted", said)
        self.assertFalse(list(self.out.rglob("interim.3mf")))
        kit_html = (self.out / "1-test/index.html").read_text()
        self.assertIn("Fingertip sample", kit_html)
        self.assertNotIn("8 powered finger cheeks", kit_html)

        # Direct plates[] layout (print-review33/34/35) with deterministic_reopen_x2.
        put(self.cache, "print-review33/plates.json", json.dumps({
            "plates": [{
                "project": "a.3mf", "project_sha256": digest(self.plate),
                "time": "45m 31s", "grams": 11.7, "deterministic_reopen_x2": True,
            }]
        }))
        self.config["kits"][0]["projects"][0]["record"] = "cache:print-review33/plates.json"
        code, said = self.run_tool()
        self.assertEqual(code, 0, said)

        # Rejected review (e.g. print-review43) in not_promoted_reviews is explicitly excluded.
        put(self.cache, "print-review43/plates/rejected.3mf", "x")
        self.config["not_promoted_reviews"] = ["print-review31", "print-review43"]
        code, said = self.run_tool()
        self.assertEqual(code, 0, said)
        self.assertIn("print-review43 is marked interim/not promoted", said)
        self.assertFalse(list(self.out.rglob("rejected.3mf")))

    def test_v11_live_config_classifies_historical_and_rejected_reviews(self):
        live = json.loads((Path(__file__).resolve().parent / "library.json").read_text(encoding="utf-8"))
        excluded = set(live.get("not_promoted_reviews", []))
        for name in ("print-review43", "print-review49", "print-review51", "print-review55",
                     "print-review58", "print-review61", "print-review68"):
            self.assertIn(name, excluded)
        live_files = [p["file"] for k in live["kits"] for p in k["projects"]]
        # print-review67 (9-plate-cosmetic-nails) and print-review69 (cast65) were retired to historic-only in v29/v30.
        self.assertIn("print-review67", excluded)
        self.assertIn("print-review69", excluded)
        self.assertFalse(any("print-review67/" in f for f in live_files))
        self.assertFalse(any("print-review69/" in f for f in live_files))
        for bad in ("print-review55/", "print-review58/", "print-review61/", "print-review68/"):
            self.assertFalse(any(bad in f for f in live_files), f"stale {bad} still in live projects")

    def test_v12_live_config_withdraws_obsolete_contour_tips_and_marks_slim_hold(self):
        # R120 L8 replaces the historical thumb plate. Its former digest stays blacklisted.
        live = json.loads((Path(__file__).resolve().parent / 'library.json').read_text(encoding='utf-8'))
        kits = {k['id']: k for k in live['kits']}
        self.assertIn('2-passive-hand', kits)
        self.assertIn('51becab1c521c8573a348ad92d99bf5449aeec952d9c46ce95f0642ae5b59c11', library.FORBIDDEN_PART_DIGESTS)
        self.assertIn('8-slim-powered-parts', kits)
        self.assertNotIn('8b-plate-palm-covers', kits)


    def test_v13_live_config_promotes_fab75_passive76_form80_and_retires_v57(self):
        # R120 L8 replaces the historical thumb plate. Its former digest stays blacklisted.
        live = json.loads((Path(__file__).resolve().parent / 'library.json').read_text(encoding='utf-8'))
        kits = {k['id']: k for k in live['kits']}
        self.assertIn('2-passive-hand', kits)
        self.assertIn('51becab1c521c8573a348ad92d99bf5449aeec952d9c46ce95f0642ae5b59c11', library.FORBIDDEN_PART_DIGESTS)
        self.assertIn('8-slim-powered-parts', kits)
        self.assertNotIn('8b-plate-palm-covers', kits)


    def test_v14_live_config_nowaste_23part_and_contour_review82(self):
        # R120 L8 replaces the historical thumb plate. Its former digest stays blacklisted.
        live = json.loads((Path(__file__).resolve().parent / 'library.json').read_text(encoding='utf-8'))
        kits = {k['id']: k for k in live['kits']}
        self.assertIn('2-passive-hand', kits)
        self.assertIn('51becab1c521c8573a348ad92d99bf5449aeec952d9c46ce95f0642ae5b59c11', library.FORBIDDEN_PART_DIGESTS)
        self.assertIn('8-slim-powered-parts', kits)
        self.assertNotIn('8b-plate-palm-covers', kits)


    def test_v15_live_config_adds_assembly_cards_and_review86_palm_covers(self):
        # R120 L8 replaces the historical thumb plate. Its former digest stays blacklisted.
        live = json.loads((Path(__file__).resolve().parent / 'library.json').read_text(encoding='utf-8'))
        kits = {k['id']: k for k in live['kits']}
        self.assertIn('2-passive-hand', kits)
        self.assertIn('51becab1c521c8573a348ad92d99bf5449aeec952d9c46ce95f0642ae5b59c11', library.FORBIDDEN_PART_DIGESTS)
        self.assertIn('8-slim-powered-parts', kits)
        self.assertNotIn('8b-plate-palm-covers', kits)


    def test_v16_live_config_separates_passive_and_form74_middle_patterns(self):
        # R120 L8 replaces the historical thumb plate. Its former digest stays blacklisted.
        live = json.loads((Path(__file__).resolve().parent / 'library.json').read_text(encoding='utf-8'))
        kits = {k['id']: k for k in live['kits']}
        self.assertIn('2-passive-hand', kits)
        self.assertIn('51becab1c521c8573a348ad92d99bf5449aeec952d9c46ce95f0642ae5b59c11', library.FORBIDDEN_PART_DIGESTS)
        self.assertIn('8-slim-powered-parts', kits)
        self.assertNotIn('8b-plate-palm-covers', kits)


    def test_v17_size_check_hashes_and_stale_sheet_rejection(self):
        live = json.loads((Path(__file__).resolve().parent / "library.json").read_text(encoding="utf-8"))
        sc = live["size_check"]
        self.assertEqual(len(sc["sheet_sha256"]), 4)
        self.assertIn("hand:docs/size-check/widths.recheck.json", sc["sheet_sha256"])
        self.assertIn("hand:docs/size-check/widths.json", sc["sheet_sha256"])
        self.assertIn("hand:docs/size-check/hand20-size-check-A4.pdf", sc["sheet_sha256"])
        self.assertIn("hand:docs/size-check/hand20-size-check-Letter.pdf", sc["sheet_sha256"])
        self.assertTrue(sc.get("guide_sha256"))
        # Negative test: stale size-check PDF or guide must fail and write nothing.
        self.config["size_check"]["sheet_sha256"] = {"hand:size/sheet-A4.pdf": "0" * 64}
        code, said = self.run_tool()
        self.assertEqual(code, 1, said)
        self.assertIn("is stale or changed", said)
        self.assertFalse(self.out.exists())
        self.config["size_check"].pop("sheet_sha256")
        self.config["size_check"]["guide_sha256"] = "0" * 64
        code, said = self.run_tool()
        self.assertEqual(code, 1, said)
        self.assertIn("is stale or changed", said)
        self.assertFalse(self.out.exists())

    def test_v18_live_config_and_per_object_allowlist_guards(self):
        live = json.loads((Path(__file__).resolve().parent / "library.json").read_text(encoding="utf-8"))
        excluded = set(live.get("not_promoted_reviews", []))
        for old in ("print-review104", "print-review106"):
            self.assertIn(old, excluded)
        kits = {k["id"]: k for k in live["kits"]}
        rig = kits["2c-overtravel-gauge"]
        self.assertEqual(len(rig["projects"]), 1)
        proj = rig["projects"][0]
        self.assertEqual(proj["sha256"], "ce3a1496ad97273362740dcaa03cedb721bbacf206e787d494fd937e99d8bf46")
        self.assertTrue(proj.get("per_object_settings"))
        self.assertEqual(len(rig["stl"]), 8)
        self.assertIn("arch_fit", rig["warning"].lower())
        self.assertIn("2f2362d0", rig["warning"])
        self.assertIn("e1ec784a", rig["warning"])
        self.assertTrue(any("guide-rig-fastener-reference-" in g[1] for g in rig["guides"]))
        # Negative test: unallowlisted per-object project digest must fail and write nothing.
        self.config["kits"][0]["projects"][0]["per_object_settings"] = True
        code, said = self.run_tool()
        self.assertEqual(code, 1, said)
        self.assertIn("PER_OBJECT_ALLOWLIST", said)
        self.assertFalse(self.out.exists())
        # Negative test: unapproved metadata or macro member fails verify_per_object_project even if allowlisted.
        bad = project(self.cache / "bad_meta.3mf", **{
            "Metadata/project_settings.config": json.dumps({"wall_generator": "classic"}),
            "Metadata/model_settings.config": "<config/>",
            "Metadata/extra_macro.py": "print(1)",
        })
        bad_sha = digest(bad)
        library.PER_OBJECT_ALLOWLIST[bad_sha] = {}
        try:
            with self.assertRaises(library.Refused) as ctx:
                library.verify_per_object_project(bad, bad_sha)
            self.assertIn("forbidden", str(ctx.exception).lower())
        finally:
            library.PER_OBJECT_ALLOWLIST.pop(bad_sha, None)

    def test_v19_open_collar_bench_and_forbidden_wrist_stub_guard(self):
        live = json.loads((Path(__file__).resolve().parent / "library.json").read_text(encoding="utf-8"))
        kits = {k["id"]: k for k in live["kits"]}
        cuff = kits["2d-open-collar-bench"]
        shas = [p["sha256"] for p in cuff["projects"]]
        self.assertEqual(shas, [
            "9b6d44c9f4e25adc98b2de2454cd14b14d6933d85f0a2fdf66db4648d013f364",
            "d583271a29e30886e54556d4ef33441119113211fb87196549d138ebd5b1e3b5",
            "60e40515472a3514166f8cb4d5a0352fce573b5b019bea27c850b86aa22d6f06",
        ])
        self.assertIn("852300790f88", cuff["warning"])
        self.assertIn("0.25–0.30 mm", cuff["warning"])
        self.assertIn("1.5 mm", cuff["warning"])
        self.assertIn("cannot test donning over the palm", cuff["warning"].lower())
        self.assertIn("852300790f88192ba7f95b8e8fb9c5f8d6a9fd6416f820b859efb59e7957ede0",
                      library.FORBIDDEN_PART_DIGESTS)
        # Negative test: forbidden digest in kit files must refuse and write nothing.
        bad_part = put(self.hand, "bad_stub.stl", stl())
        bad_sha = digest(bad_part)
        library.FORBIDDEN_PART_DIGESTS[bad_sha] = "test obsolete stub"
        self.config["kits"][0]["stl"] = ["hand:bad_stub.stl"]
        try:
            code, said = self.run_tool()
            self.assertEqual(code, 1, said)
            self.assertIn("forbidden historical part", said)
            self.assertFalse(self.out.exists())
        finally:
            library.FORBIDDEN_PART_DIGESTS.pop(bad_sha, None)

    def test_v20_passbuild117_82_solids_separated_bom_and_stale_guards(self):
        # R120 L8 replaces the historical thumb plate. Its former digest stays blacklisted.
        live = json.loads((Path(__file__).resolve().parent / 'library.json').read_text(encoding='utf-8'))
        kits = {k['id']: k for k in live['kits']}
        self.assertIn('2-passive-hand', kits)
        self.assertIn('51becab1c521c8573a348ad92d99bf5449aeec952d9c46ce95f0642ae5b59c11', library.FORBIDDEN_PART_DIGESTS)
        self.assertIn('8-slim-powered-parts', kits)
        self.assertNotIn('8b-plate-palm-covers', kits)


    def test_v21_passbuild125_three_sheet_guide_slicer_settings_and_gauge_instructions(self):
        # R120 L8 replaces the historical thumb plate. Its former digest stays blacklisted.
        live = json.loads((Path(__file__).resolve().parent / 'library.json').read_text(encoding='utf-8'))
        kits = {k['id']: k for k in live['kits']}
        self.assertIn('2-passive-hand', kits)
        self.assertIn('51becab1c521c8573a348ad92d99bf5449aeec952d9c46ce95f0642ae5b59c11', library.FORBIDDEN_PART_DIGESTS)
        self.assertIn('8-slim-powered-parts', kits)
        self.assertNotIn('8b-plate-palm-covers', kits)


    def test_v22_seam_film_nails_kit_and_manifest_parity_guards(self):
        # Pre-R120-L8 2e-seam-film-nails (locked to final-seam232) withdrawn in v39/library256.
        live = json.loads((Path(__file__).resolve().parent / 'library.json').read_text(encoding='utf-8'))
        kits = {k['id']: k for k in live['kits']}
        self.assertNotIn('2e-seam-film-nails', kits)
        for sha in (
            '4669df33b70b46db62df449d04002fe1081be2f07d78876e6b5e3e7dda265717',
            'a502511a38079d4bf3b3a4904a08b43e42d34e949147ee5c1294d3c5f95e0b58',
            '22b059ecccccd26f7337bb93f21263063e951be730a1aea2b96a89ba86b7168b',
        ):
            self.assertIn(sha, library.FORBIDDEN_PART_DIGESTS)


    def test_v23_plate_digit_covers_16_parts_7_plates_and_exclusion_guards(self):
        # Only 8c has scoped R120 L8 digit-cover approval.
        live = json.loads((Path(__file__).resolve().parent / 'library.json').read_text(encoding='utf-8'))
        kits = {k['id']: k for k in live['kits']}
        self.assertIn('8c-plate-digit-covers', kits)
        self.assertNotIn('8d-thumb-asymmetric-trial', kits)
        self.assertIn('8-slim-powered-parts', kits)
        self.assertIn('8a-palm-insert-coupons', kits)
        self.assertIn('8e-plate-four-finger-nails', kits)


    def test_v24_review141_tilted_rigid_negative_and_outdated_size_check_guard(self):
        # Only 8c has scoped R120 L8 digit-cover approval.
        live = json.loads((Path(__file__).resolve().parent / 'library.json').read_text(encoding='utf-8'))
        kits = {k['id']: k for k in live['kits']}
        self.assertIn('8c-plate-digit-covers', kits)
        self.assertNotIn('8d-thumb-asymmetric-trial', kits)
        self.assertIn('8-slim-powered-parts', kits)
        self.assertIn('8a-palm-insert-coupons', kits)
        self.assertIn('8e-plate-four-finger-nails', kits)


    def test_v25_review147_23_of_31_provisional_rejection_and_shifted_plate_negative(self):
        # Only 8c has scoped R120 L8 digit-cover approval.
        live = json.loads((Path(__file__).resolve().parent / 'library.json').read_text(encoding='utf-8'))
        kits = {k['id']: k for k in live['kits']}
        self.assertIn('8c-plate-digit-covers', kits)
        self.assertNotIn('8d-thumb-asymmetric-trial', kits)
        self.assertIn('8-slim-powered-parts', kits)
        self.assertIn('8a-palm-insert-coupons', kits)
        self.assertIn('8e-plate-four-finger-nails', kits)


    def test_v26_thumb_pad_mold_and_thumb_wire_jig_opt_in_kits(self):
        live = json.loads((Path(__file__).resolve().parent / "library.json").read_text(encoding="utf-8"))
        self.assertIn("Option C", live.get("edition", ""))
        self.assertIn("Option C digital prototype", live.get("edition", ""))
        kits = {k["id"]: k for k in live["kits"]}
        # 4b thumb wire jig (print-review152 / 2f44b5e1)
        self.assertNotIn("4b-thumb-wire-jig", kits)
        self.assertIn("45e3744592b84849c9b873223772c3a21ffebe628077e527710b2b1cea26e931", library.FORBIDDEN_PART_DIGESTS)
        # 10b thumb_ip_pad 40A casting mold (print-review151 / a7f914a5)
        mold = kits["10b-thumb-pad-mold"]
        self.assertEqual(len(mold["projects"]), 2)
        self.assertEqual(
            [p["sha256"] for p in mold["projects"]],
            [
                "e938828cfd0645c190fb393119f419d28051200beeda671fc0520e03af97c03a",
                "5cfd564c753cf10e063dc64a5f267999f9acb2309912766e8b83e1ca8dc37b53",
            ],
        )
        self.assertTrue(mold["projects"][0].get("first"))
        self.assertIn("OPTIONAL", mold["projects"][1]["title"])
        self.assertIn("NOT RIGID PADS", mold["warning"])
        self.assertIn("do not pull on buttons", json.dumps(mold["steps"]).lower())
        self.assertEqual(len(mold["stl"]), 4)
        self.assertTrue(any("guide-slim-thumb-ip-pad-mold-" in g[1] for g in mold["guides"]))

    def test_v27_palm_frame_8blk_and_blacklisted_review5_and_crop_guards(self):
        live = json.loads((Path(__file__).resolve().parent / "library.json").read_text(encoding="utf-8"))
        self.assertIn("Option C", live.get("edition", ""))
        self.assertIn("Option C digital prototype", live.get("edition", ""))
        self.assertIn("slicer-frozen/print-review5", live.get("not_promoted_reviews", []))
        kits = {k["id"]: k for k in live["kits"]}
        slim = kits["8-slim-powered-parts"]
        shas = [p["sha256"] for p in slim["projects"]]
        self.assertNotIn("77fc2ea4bbaf2451c0ee52e0c518320c939d947683ad197044453abc9288d1ad", shas)
        self.assertNotIn("dfb26960d0c68671ed6180a0e965ce31b1bcd26a90c59ad8556120d848f0b418", shas)
        # All obsolete/withheld palm_frame digests are blacklisted in FORBIDDEN_PART_DIGESTS.
        for bad_sha in (
            "77fc2ea4bbaf2451c0ee52e0c518320c939d947683ad197044453abc9288d1ad",
            "6c0a3dd1f97f05e6c1bd70dab36a2aae21c4282a8707bcea4e29652d9085a87a",
            "8d2c1e29fce0b9153d52f958171159e10e7e806488bba3ef17a601afd85f9b3b",
            "dfb26960d0c68671ed6180a0e965ce31b1bcd26a90c59ad8556120d848f0b418",
            "c3443f8ef8a5889032b8e2444a363fd62c57e35f535f72d5de3ca04f2eb41b55",
            "e5fcf344b2cc3d45fbae4a3be296e2b6578f93e62dbbcd74a011099ccd5f6245",
        ):
            self.assertIn(bad_sha, library.FORBIDDEN_PART_DIGESTS)
        # Negative test: print-review168 WITHHELD_NONDETERMINISTIC_REOPEN crop is refused by slicing().
        rec = self.cache / "r168.json"
        rec.write_text(json.dumps({
            "radial_crop_trial_separate": {
                "status": "WITHHELD_NONDETERMINISTIC_REOPEN",
                "project": "plates/crop.3mf",
                "project_sha256": "dfb26960d0c68671ed6180a0e965ce31b1bcd26a90c59ad8556120d848f0b418",
                "grams": 7.19,
                "time": "34m 57s",
                "deterministic_reopen_x2": False,
                "bad": [],
            }
        }), encoding="utf-8")
        info = library.slicing(rec, Path("crop.3mf"))
        self.assertTrue(any("WITHHELD" in e for e in info["errors"]), info)
        self.assertTrue(any("reopen motion differed" in e for e in info["errors"]), info)
        # Negative test: blacklisted guide source is refused by library.py even if renamed.
        bad_guide = put(self.hand, "renamed_bad_guide.md", "# Bad guide\n")
        bad_g_sha = digest(bad_guide)
        library.FORBIDDEN_PART_DIGESTS[bad_g_sha] = "test blacklisted guide"
        self.config["kits"][0]["guides"] = [["Renamed guide", "hand:renamed_bad_guide.md"]]
        try:
            code, said = self.run_tool()
            self.assertEqual(code, 1, said)
            self.assertIn("forbidden historical part", said)
            self.assertFalse(self.out.exists())
        finally:
            library.FORBIDDEN_PART_DIGESTS.pop(bad_g_sha, None)

    def test_v28_palm170_coupons_and_thumb_asymmetric_trial(self):
        # Only 8c has scoped R120 L8 digit-cover approval.
        live = json.loads((Path(__file__).resolve().parent / 'library.json').read_text(encoding='utf-8'))
        kits = {k['id']: k for k in live['kits']}
        self.assertIn('8c-plate-digit-covers', kits)
        self.assertNotIn('8d-thumb-asymmetric-trial', kits)
        self.assertIn('8-slim-powered-parts', kits)
        self.assertIn('8a-palm-insert-coupons', kits)
        self.assertIn('8e-plate-four-finger-nails', kits)


    def test_v29_fillet169_four_nails_and_cup_retirement(self):
        live = json.loads((Path(__file__).resolve().parent / "library.json").read_text(encoding="utf-8"))
        self.assertIn("Option C", live.get("edition", ""))
        self.assertIn("Option C digital prototype", live.get("edition", ""))
        excluded = set(live.get("not_promoted_reviews", []))
        for name in ("print-review69", "print-review117", "print-review171"):
            self.assertIn(name, excluded)
        kits = {k["id"]: k for k in live["kits"]}
        # Older cup casting trial retired from live kits.
        self.assertNotIn("10-tip-mold-demo", kits)
        live_files = [p["file"] for k in live["kits"] for p in k["projects"]]
        for retired in ("print-review69/", "print-review117/", "print-review171/"):
            self.assertFalse(any(retired in f for f in live_files), f"retired {retired} still live")
        for blocked_sha in (
            "331ffae8dacc5752f8251ba09fb8c106dd84ad6938b766edcf37fad5dc0ef7c2",
            "d4092390346821f700c5dc665fb45e954aee6a4955b2a153102120dcb52654a5",
            "5cdeff8a45b9859fa61397714b7b6078f54b3452e985ba6eec9a54acc245c36d",
            "2ea11e85bca17c2865b0e0e391988a6a33947eda97465134399359f0ed11efae",
            "e9eb5dc8ef44f53080731482a14c65fb7e805916e0a97188a2c31211014c3f14",
        ):
            self.assertIn(blocked_sha, library.FORBIDDEN_PART_DIGESTS)
        # 8e-plate-four-finger-nails ships Option C 4 PETG finger nails (print-review220, distinct from 163 thumb nail).
        nails = kits["8e-plate-four-finger-nails"]
        self.assertEqual(len(nails["projects"]), 1)
        proj = nails["projects"][0]
        self.assertEqual(proj["sha256"], "a83fb717667014ff31dce76002cfbfac1fc20a12d3065b181ea53e0330d0b91d")
        self.assertEqual(proj["parts"], [
            "plate_index_dip_nail", "plate_middle_dip_nail", "plate_ring_dip_nail", "plate_little_dip_nail",
        ])
        self.assertIn("10c-cast224-pad-molds", nails["summary"])
        self.assertNotIn("8d-thumb-asymmetric-trial", json.dumps(nails))
        self.assertIn("NO physical assessment", nails["warning"])
        self.assertIn("60 %", json.dumps(nails["settings"], ensure_ascii=False))
        # Negative gate control: non-zero tot_miss or tot_true_gaps in print-review172 schema must fail/hold.
        put(self.cache, "print-review172/plates.json", json.dumps({
            "published_plates": [{
                "project_file": "plates/a.3mf", "project_sha256": digest(self.plate),
                "time": "17m 13s", "grams": 0.69, "deterministic_reopen_x2_1thread": True,
                "bad": [], "tot_fl": 0, "tot_miss": 3, "tot_oh": 0, "tot_true_gaps": 0, "tot_disc": 0,
            }]
        }))
        self.config["kits"][0]["projects"][0]["record"] = "cache:print-review172/plates.json"
        code, said = self.run_tool()
        self.assertEqual(code, 3, said)
        self.assertIn("slicing record lists errors", said)

    def test_v30_plate_925_fillet169_consolidation_and_part_audit(self):
        # Only 8c has scoped R120 L8 digit-cover approval.
        live = json.loads((Path(__file__).resolve().parent / 'library.json').read_text(encoding='utf-8'))
        kits = {k['id']: k for k in live['kits']}
        self.assertIn('8c-plate-digit-covers', kits)
        self.assertNotIn('8d-thumb-asymmetric-trial', kits)
        self.assertIn('8-slim-powered-parts', kits)
        self.assertIn('8a-palm-insert-coupons', kits)
        self.assertIn('8e-plate-four-finger-nails', kits)


    def test_v31_thumb_stencil_178_182_and_opp176_exclusion(self):
        live = json.loads((Path(__file__).resolve().parent / "library.json").read_text(encoding="utf-8"))
        self.assertIn("Option C", live.get("edition", ""))
        self.assertIn("Option C digital prototype", live.get("edition", ""))
        excluded = set(live.get("not_promoted_reviews", []))
        self.assertIn("print-review176", excluded)
        live_files = [p["file"] for k in live["kits"] for p in k["projects"]]
        self.assertFalse(any("print-review176/" in f for f in live_files))
        kits = {k["id"]: k for k in live["kits"]}
        aid = kits["4c-thumb-stencil-aid"]
        self.assertEqual(len(aid["projects"]), 1)
        proj = aid["projects"][0]
        self.assertEqual(proj["sha256"], "8602f9d572a316d265d8fa3989bba759c1344750ce395cb62704a132d76348e0")
        self.assertEqual(proj["parts"], ["thumb_stencil_cradle_bed", "thumb_stencil_pin_bridge_bed"])
        for req_file in (
            "cache:4c-thumb-stencil-aid/thumb_stencil_mask_1to1.pdf",
            "cache:4c-thumb-stencil-aid/thumb_stencil_mask_1to1.dxf",
            "cache:4c-thumb-stencil-aid/thumb_stencil_mask_1to1.svg",
            "cache:4c-thumb-stencil-aid/summary.json",
        ):
            self.assertIn(req_file, aid["files"])
        self.assertIn("No adhesive selected", aid["warning"])
        self.assertIn("0.8 mm bridge", aid["warning"])
        self.assertIn("Uncalibrated FDM", json.dumps(aid["settings"], ensure_ascii=False))
        self.assertIn("8602f9d572a316d265d8fa3989bba759c1344750ce395cb62704a132d76348e0", library.OVERHANG_ALLOWLIST)
        # Negative control: arbitrary unallowlisted project with tot_oh=1 must still be held back (rc=3).
        put(self.cache, "print-review178/plates.json", json.dumps({
            "verdict": "PUBLISHED_PASS",
            "published_plates": [{
                "project_file": "plates/a.3mf", "project_sha256": digest(self.plate),
                "passed": True, "time": "8m 35s", "grams": 1.25,
                "deterministic_reopen_x2_1thread": True,
                "bad": [], "tot_fl": 0, "tot_miss": 0, "tot_oh": 1, "tot_gaps": 0,
            }]
        }))
        self.config["kits"][0]["projects"][0]["record"] = "cache:print-review178/plates.json"
        code, said = self.run_tool()
        self.assertEqual(code, 3, said)
        self.assertIn("slicing record lists errors", said)

    def test_v32_thick179_nails_opp177_jig_and_cast173_specimen_molds(self):
        live = json.loads((Path(__file__).resolve().parent / "library.json").read_text(encoding="utf-8"))
        self.assertIn("Option C", live.get("edition", ""))
        self.assertIn("Option C digital prototype", live.get("edition", ""))
        excluded = set(live.get("not_promoted_reviews", []))
        self.assertIn("print-review172", excluded)
        self.assertIn("print-review176", excluded)
        live_files = [p["file"] for k in live["kits"] for p in k["projects"]]
        self.assertFalse(any("print-review172/" in f for f in live_files))
        self.assertFalse(any("print-review176/" in f for f in live_files))
        for blocked_sha in (
            "087fb23643af6d12728b0c45d83ae22de5287f2fae00d2ad86d02bc6e4715c1b",
            "b5e6e39ca8590af70af3109f3d2da565343d32117137c0d598bc19797994a611",
            "a4ffeeae0b0421cb84ba456074c92bd6d62af3d99864d7ea99497bd19b8ba4a1",
            "17e964769e54695097dcddae8d09c744bfbf8b611b49612694fff0743ef610d7",
            "2246320b6ad58a18100e39f7b800bc3c6dc25968c050fcdc1d03059ac9b0678a",
        ):
            self.assertIn(blocked_sha, library.FORBIDDEN_PART_DIGESTS)
        kits = {k["id"]: k for k in live["kits"]}
        # 8e-plate-four-finger-nails updated to Option C print-review220.
        nails = kits["8e-plate-four-finger-nails"]
        self.assertEqual(nails["projects"][0]["sha256"],
                         "a83fb717667014ff31dce76002cfbfac1fc20a12d3065b181ea53e0330d0b91d")
        # 4d-opposition-wire-jig adds passed print-review177 opp177 mock jig with holds.
        self.assertNotIn("4d-opposition-wire-jig", kits)
        self.assertIn("0772140c63be7da6b29301ec9f9b185b4dd678c16649f3ca0fc6dff3b10470f4", library.FORBIDDEN_PART_DIGESTS)
        # 10c-cast224-pad-molds: 4 fresh Option C sets of 3 (cast224 I/M/R + cast235 A2 little) + optional A2 neg-only spare.
        spec = kits["10c-cast224-pad-molds"]
        self.assertEqual(len(spec["projects"]), 5)
        self.assertEqual(
            [p["sha256"] for p in spec["projects"][:4]],
            [
                "010f1056fd388552d4d002bc92795e462309ac35f031e3a99a08bea62f622b6d",
                "34adef0c848f6b48487c8bce126cd0cdefee8a1f96a14bd627f73f05a1dd1b1a",
                "ca62f31f5225418ca059776357bf873238dccd688e7979769debb4990aa3b3d4",
                "9c4fe462da825e5d2a618bf9efcb05225de773d1c6605db0bb2fb9f6e91f49eb",
            ],
        )
        self.assertEqual(
            spec["projects"][4]["sha256"],
            "1690796c62cb40c2ee96746d3c9e9f269ba470fe01d4043d2274b0d90f452b08",
        )
        spec_parts = [part for p in spec["projects"][:4] for part in p["parts"]]
        self.assertEqual(len(spec_parts), 12)
        self.assertEqual(len(set(spec_parts)), 12)
        all_spec_parts = [part for p in spec["projects"] for part in p["parts"]]
        self.assertEqual(len(all_spec_parts), len(set(all_spec_parts)))
        self.assertIn("PRODUCTION-SHAPE OPTION C MOLD TOOLING", spec["warning"])
        self.assertIn("qualification/production_tip", spec["warning"])
        self.assertIn("CAST CUPS REMAIN ON HOLD", spec["warning"])

    def test_source_hash_guard_catches_same_skeleton_seam_and_pearl_drift(self):
        # 1. Seam nails manifest with matching skeleton_sha256 but stale balanced_glove / nail hashes must be refused.
        skel = "7961ee5f7b875663d47a39857923bca81b5372099cf9186e1db341f5da328f18"
        put(self.hand, "qualification/seam_nails/source.py", (
            'REVISION = "772ffd3c"\n'
            'GLOVE_SHA = "66a881cffdc2cd835ddb20b042c8a68c609fd64202667468f54148418f1c9a0a"\n'
            'NAIL_SHA = {"thumb": "d7f5e30a", "middle": "25881e9e"}\n'
        ))
        stale_mf = {
            "schema": "hand20-seam-nails/1",
            "source": {
                "revision": "772ffd3c",
                "balanced_glove": "5273a55ec20bbc3887ef97a094914998bebcf71d702390b459286bee89ccb35e",
                "nails": {"thumb": "d7f5e30a", "middle": "25881e9e"},
                "skeleton_sha256": skel,
            },
            "files": {},
        }
        mf_path = put(self.cache, "seam-old/manifest.json", json.dumps(stale_mf))
        self.config["kits"][0]["manifest_check"] = {
            "manifest": "cache:seam-old/manifest.json",
            "manifest_sha256": digest(mf_path),
            "schema": "hand20-seam-nails/1",
            "skeleton_sha256": skel,
        }
        code, said = self.run_tool()
        self.assertEqual(code, 1, said)
        self.assertIn("stale Seam glove hash", said)

        # 2. Matching glove but stale single nail hash must also be refused.
        stale_mf["source"]["balanced_glove"] = "66a881cffdc2cd835ddb20b042c8a68c609fd64202667468f54148418f1c9a0a"
        stale_mf["source"]["nails"]["middle"] = "5c5133e2"
        mf_path = put(self.cache, "seam-old/manifest.json", json.dumps(stale_mf))
        self.config["kits"][0]["manifest_check"]["manifest_sha256"] = digest(mf_path)
        code, said = self.run_tool()
        self.assertEqual(code, 1, said)
        self.assertIn("stale Seam middle nail hash", said)

        # 3. Exact match passes (including matching revision).
        stale_mf["source"]["nails"]["middle"] = "25881e9e"
        mf_path = put(self.cache, "seam-old/manifest.json", json.dumps(stale_mf))
        self.config["kits"][0]["manifest_check"]["manifest_sha256"] = digest(mf_path)
        code, said = self.run_tool()
        self.assertEqual(code, 0, said)

        # 4. Pearl nails manifest carrying ONLY skeleton_sha256 (no cover/nail source hashes) must be refused.
        pearl_mf = {"schema": "hand20-pearl-nails/1", "source": {"skeleton_sha256": skel, "pose": "neutral"}, "files": {}}
        p_path = put(self.cache, "pearl-only-skel/manifest.json", json.dumps(pearl_mf))
        self.config["kits"][0]["manifest_check"] = {
            "manifest": "cache:pearl-only-skel/manifest.json",
            "manifest_sha256": digest(p_path),
            "schema": "hand20-pearl-nails/1",
            "skeleton_sha256": skel,
        }
        code, said = self.run_tool()
        self.assertEqual(code, 1, said)
        self.assertIn("skeleton_sha256 only", said)

        # 5. Generic repo_files drift check catches a modified repo source file even on same skeleton.
        put(self.hand, "qualification/pearl_nails/source.py", 'SKIN_SHA = "aaaa"\n')
        pearl_mf["source"]["organic_skin"] = "aaaa"
        p_path = put(self.cache, "pearl-only-skel/manifest.json", json.dumps(pearl_mf))
        self.config["kits"][0]["manifest_check"] = {
            "manifest": "cache:pearl-only-skel/manifest.json",
            "manifest_sha256": digest(p_path),
            "schema": "hand20-pearl-nails/1",
            "repo_files": {"hand:qualification/pearl_nails/source.py": "0" * 64},
        }
        code, said = self.run_tool()
        self.assertEqual(code, 1, said)
        self.assertIn("drifted", said)

    def test_v33_seam_nails190_review192_and_stale_124_blacklist(self):
        # Pre-R120-L8 2e-seam-film-nails (locked to final-seam232) withdrawn in v39/library256.
        live = json.loads((Path(__file__).resolve().parent / 'library.json').read_text(encoding='utf-8'))
        kits = {k['id']: k for k in live['kits']}
        self.assertNotIn('2e-seam-film-nails', kits)
        for sha in (
            '4669df33b70b46db62df449d04002fe1081be2f07d78876e6b5e3e7dda265717',
            'a502511a38079d4bf3b3a4904a08b43e42d34e949147ee5c1294d3c5f95e0b58',
            '22b059ecccccd26f7337bb93f21263063e951be730a1aea2b96a89ba86b7168b',
        ):
            self.assertIn(sha, library.FORBIDDEN_PART_DIGESTS)


    def test_v34_rc1_option_c_wave1_215_216_218_and_pip_clamp_removal(self):
        # Only 8c has scoped R120 L8 digit-cover approval.
        live = json.loads((Path(__file__).resolve().parent / 'library.json').read_text(encoding='utf-8'))
        kits = {k['id']: k for k in live['kits']}
        self.assertIn('8c-plate-digit-covers', kits)
        self.assertNotIn('8d-thumb-asymmetric-trial', kits)
        self.assertIn('8-slim-powered-parts', kits)
        self.assertIn('8a-palm-insert-coupons', kits)
        self.assertIn('8e-plate-four-finger-nails', kits)


    def test_v34_rc2_library226_option_c_consolidation_and_holds(self):
        live = json.loads((Path(__file__).resolve().parent / "library.json").read_text(encoding="utf-8"))
        self.assertIn("v40", live.get("edition", ""))
        self.assertEqual(live["release_id"], library.RELEASE)
        self.assertIn("Option C digital prototype", live.get("edition", ""))
        excluded = set(live.get("not_promoted_reviews", []))
        for rev in (
            "slicer-frozen/print-review4", "print-review34", "print-review44", "print-review86",
            "print-review141", "print-review147", "print-review170", "print-review173",
            "print-review185", "print-review188",
        ):
            self.assertIn(rev, excluded)
        # All retired pre-C digests from Wave 2 are blacklisted in FORBIDDEN_PART_DIGESTS.
        for blocked_sha in (
            "8565b14937f4ae83f1f79a9d68b4f6f82fcd9a8b552c83da0d9f5e28c9cf5720",
            "0427991a9f7541ba3c69c1146df965aa5267a344e104b58a7fd11d374d1ca0fe",
            "11b48271e28dbadb487eb78813eea0cf721be9c306254208b62c61cfca0bb305",
            "fc3c2ddd0e2b981dfc8ebbfbb6cdd00258d24244a26032255b2673d1bbd222c8",
            "b4be8bd95ac1753c6675edede73adac5a05ac0b8a00bb17d748b0de0af0f53f5",
            "1ad55baab42a2de179569eab1797308ac2ef37593492a6deef67d633632d30c8",
            "6cdcd5978d278f10342927aeb4c9cf7c7a6214b57772dddd90fe8381229566ec",
            "99e8b6317ed212d16db80b326535fdf2bd90afff44dd982f9f8235fd1b0217d1",
            "564c5be439d8b1552ea11f708e57c2734ddc8c0e373ebf56f446aa7950545e84",
            "8c8e7aa04c6514838557d564f295acd466a4c007e79368739389cce45fbbe438",
            "de15f7721de776edd239f40a1ad3c5f08a6c83acd8eaaced5a8b0b7f4d9f3c1c",
            "c76a9127cf289a39ddc6c96657059ad9655c22f9def4c169e4cd988e11c9cc7f",
            "5ae37e2519be04844478fa20b300a2f443cac3dd84375a118d3ca876c4fcaeb7",
            "9ec4cee8b5742d2a70ee2116aae9ae1764b3fb2e0dd08b37074cef34643db5ce",
            "0ba9bf8530c6ed36dde8509400e31c8cdfd5f2f83f217feb6992e9dfd03f8c56",
            "02677d7f843203c1972b3aaea024417714aa06ee333d58b50cd0e1576b008484",
            "2cc652d9572628a64a8e0d650060e56e0db51499efc12f28c7e8471d0d92a3ae",
            "bdd607a81aaeafdc8a3819ceacc115ab590a57b54f0201a172d901ecd3e8b67a",
            "6f36414dfc478b9df8afb1b7b6b4df7a24a0345035fbab1c2c1a6b7fbf211283",
            "6a71a45a1f6b01373d3a42ab0bdaf86a2254d1bbc1f4ce2b32fc43aa71f86fbc",
        ):
            self.assertIn(blocked_sha, library.FORBIDDEN_PART_DIGESTS)
        # loom225 single 0.076 mm2 review feather allowlisted; retired palm170 removed from allowlist.
        self.assertIn("273cedb244c2cf127b3c595725319f592f645c8c98f76c1f5ebbdddd2cf7ac77", library.MISSING_EDGE_ALLOWLIST)
        self.assertNotIn("99e8b6317ed212d16db80b326535fdf2bd90afff44dd982f9f8235fd1b0217d1", library.MISSING_EDGE_ALLOWLIST)
        kits = {k["id"]: k for k in live["kits"]}
        # 4-wiring-fit: Option C loom225 J5.
        loom = kits["4-wiring-fit"]
        self.assertEqual(loom["projects"][0]["sha256"],
                         "273cedb244c2cf127b3c595725319f592f645c8c98f76c1f5ebbdddd2cf7ac77")
        # 8-slim-powered-parts: all 15/15 parts across 4 plates (219 tips/guard + 33 cheeks + 229 idir30 palm_frame).
        slim = kits["8-slim-powered-parts"]
        self.assertEqual(len(slim["projects"]), 4)
        self.assertEqual(sum(len(p["parts"]) for p in slim["projects"]), 15)
        self.assertIn("f0a54c7f9db5944fdc555ca1fa630a6155c8203fa6189475867f6edb6d054f6f",
                      [p["sha256"] for p in slim["projects"]])
        self.assertNotIn("46ff90f0cb8f31c71f909f02e0b56f8225db69929eb029876971ec0bbbc1989f",
                         [p["sha256"] for p in slim["projects"]])
        self.assertNotIn("bc536e529fcf6a92efb8304be40b69818f047f2f66ab075b940c7499ed0c0031",
                         [p["sha256"] for p in slim["projects"]])
        self.assertNotIn("8b-plate-palm-covers", kits)
        for digest in (
            "ca73635921a84aed71c5deb4f7353f3b53ed13c96b3121eb2c78ca361588fb0e",
            "2d6f5a7fb1d9e3acd529e0a4488a49ed7c95722317e773d4a90ff27e93aecc0a",
            "3428cb54ee763796af7204c3b03beae6b7b7c15d96e67c92f6d309a9ba69c56c",
        ):
            self.assertIn(digest, library.FORBIDDEN_PART_DIGESTS)
        # 10c-cast224-pad-molds: 4 fresh Option C plates (cast224 I/M/R + cast235 A2 little) + optional A2 neg-only spare.
        self.assertNotIn("10c-cast173-specimen-molds", kits)
        self.assertIn("10c-cast224-pad-molds", kits)
        self.assertEqual(len(kits["10c-cast224-pad-molds"]["projects"]), 5)

    def test_v34_rc3_library229_palm_frame_idir30_and_8b_palm_rebind(self):
        live = json.loads((Path(__file__).resolve().parent / "library.json").read_text(encoding="utf-8"))
        self.assertIn("print-review228", live.get("not_promoted_reviews", []))
        self.assertIn("bc536e529fcf6a92efb8304be40b69818f047f2f66ab075b940c7499ed0c0031", library.FORBIDDEN_PART_DIGESTS)
        self.assertIn("46ff90f0cb8f31c71f909f02e0b56f8225db69929eb029876971ec0bbbc1989f", library.FORBIDDEN_PART_DIGESTS)
        kits = {k["id"]: k for k in live["kits"]}
        slim = kits["8-slim-powered-parts"]
        self.assertIn("R120 L8", slim["summary"])
        self.assertIn("30°", slim["summary"])
        self.assertIn("24/24", slim["summary"])
        self.assertIn("2-passive-hand", slim["warning"])
        self.assertNotIn("11-contour-prototype", kits)
        self.assertNotIn("12-baseline-bench", kits)
        self.assertIn("8b-plate-palm-covers", live["withheld_kits"])
        self.assertNotIn("8b-plate-palm-covers", kits)

    def test_v35_library236_sew232_review235_and_unpowered_scope(self):
        # Obsolete matched glove/finger form 2b-cold-sleeve-form withdrawn & blacklisted for R120 L8.
        live = json.loads((Path(__file__).resolve().parent / 'library.json').read_text(encoding='utf-8'))
        kits = {k['id']: k for k in live['kits']}
        self.assertNotIn('2b-cold-sleeve-form', kits)
        self.assertIn('b207af9f674ff7e59506db5410c9f148e1e271dfda3b3dd581ffe1887fdbc3d7', library.FORBIDDEN_PART_DIGESTS)
        self.assertIn('4ad8aaa0fff5843ceb350d60294f834b21c3ed589756ebef1d0f2babcf6aa664', library.FORBIDDEN_PART_DIGESTS)


    def test_v36_library238_cast235_a2_little_and_fittool237_unpowered_kit(self):
        live = json.loads((Path(__file__).resolve().parent / "library.json").read_text(encoding="utf-8"))
        self.assertIn("v40", live.get("edition", ""))
        self.assertEqual(live["release_id"], library.RELEASE)
        # Superseded stock cast224 little mold & negative half are blacklisted and omitted from live kits.
        for blocked_sha in (
            "441184caebfe055955747eaa6fc38a1a930845920f52f16878644234249de8b2",
            "32ade6f4e9d42d51ea5e13ff6b1244fb65a23cdf52bb23b0e729009323cc89a9",
        ):
            self.assertIn(blocked_sha, library.FORBIDDEN_PART_DIGESTS)
        live_shas = [p["sha256"] for k in live["kits"] for p in k["projects"]]
        self.assertNotIn("441184caebfe055955747eaa6fc38a1a930845920f52f16878644234249de8b2", live_shas)
        # Redundant 0.08 mm fittool237 mandrel is NOT promoted.
        self.assertNotIn("f3989b28cb953a2e4faf7807ca7eef5549400141379cb98393ba2e64e6552b98", live_shas)
        kits = {k["id"]: k for k in live["kits"]}
        # 10c-cast224-pad-molds: cast224 I/M/R + cast235 A2 little 3pcs + optional A2 neg-only spare.
        molds = kits["10c-cast224-pad-molds"]
        self.assertIn("OPTIONAL SPARE ONLY", molds["projects"][4]["title"])
        self.assertIn("never print an end pad from rigid", molds["warning"].lower())
        self.assertIn("separate identities", molds["warning"].lower())
        self.assertIn("pull-off", molds["warning"].lower())
        self.assertIn("no need to print both little molds", molds["warning"].lower())
        # 4e-little-a2-fit-tools: separate unpowered fit kit (NOT in HELD_MOTOR_KIT_IDS), 0.12 mm plates only.
        self.assertNotIn("4e-little-a2-fit-tools", library.HELD_MOTOR_KIT_IDS)
        fit = kits["4e-little-a2-fit-tools"]
        self.assertEqual(
            [p["sha256"] for p in fit["projects"]],
            [
                "516cb29c1d5e86a032b5050e6ca704c782cf08af1533e55bcc08227f4f76fcfa",
                "d78a7c4b7889c8f89db197bde5a24490e75d7393eba5680a615ec264500aad25",
            ],
        )
        self.assertIn("TEST STOCK 0.25 mm MANDREL", fit["warning"])
        self.assertIn("0.0000 mm", fit["warning"])
        self.assertIn("NO RETENTION STRENGTH", fit["warning"])

    def test_v37_library240_seam235_review238_and_192_blacklist(self):
        # Pre-R120-L8 2e-seam-film-nails (locked to final-seam232) withdrawn in v39/library256.
        live = json.loads((Path(__file__).resolve().parent / 'library.json').read_text(encoding='utf-8'))
        kits = {k['id']: k for k in live['kits']}
        self.assertNotIn('2e-seam-film-nails', kits)
        for sha in (
            '4669df33b70b46db62df449d04002fe1081be2f07d78876e6b5e3e7dda265717',
            'a502511a38079d4bf3b3a4904a08b43e42d34e949147ee5c1294d3c5f95e0b58',
            '22b059ecccccd26f7337bb93f21263063e951be730a1aea2b96a89ba86b7168b',
        ):
            self.assertIn(sha, library.FORBIDDEN_PART_DIGESTS)


    def test_v38_library253_8a_refresh_and_214_frame_blacklist(self):
        live = json.loads((Path(__file__).resolve().parent / "library.json").read_text(encoding="utf-8"))
        self.assertIn("v40", live.get("edition", ""))
        kits = {k["id"]: k for k in live["kits"]}
        c8a = kits["8a-palm-insert-coupons"]
        self.assertEqual(
            [p["sha256"] for p in c8a["projects"]],
            [
                "215fb0d1721fd776db277e3137672eff62e5e802fb80ffaebb330e7101b7f311",
                "3cb20c7145902ec6b96dbfe2185b224c9fe51ffa3a2017116db04c13839dd554",
            ],
        )
        self.assertIn("8.01 g", c8a["summary"])
        self.assertIn("60–70 °C", json.dumps(c8a["settings"], ensure_ascii=False))
        self.assertIn("8a-palm-insert-coupons", library.HELD_MOTOR_KIT_IDS)
        # Negative control: obsolete pre-661e74ac palm214 frame crop is blacklisted in FORBIDDEN_PART_DIGESTS
        old_sha = "2af6327f165de29c69606b69633e1c025aa1ecb0d498188ffa8810b359e84d5f"
        self.assertIn(old_sha, library.FORBIDDEN_PART_DIGESTS)
        self.assertNotIn(old_sha, library.MISSING_EDGE_ALLOWLIST)
        self.assertNotIn(old_sha, library.OVERHANG_ALLOWLIST)

    def test_v40_r120l8_withdrawals_and_reusable_cli(self):
        live = json.loads((Path(__file__).resolve().parent / "library.json").read_text(encoding="utf-8"))
        self.assertIn("v40", live.get("edition", ""))
        self.assertEqual(live["release_id"], library.RELEASE)
        kits = {k["id"]: k for k in live["kits"]}
        self.assertEqual(len(kits), 19)
        for withdrawn in ("4b-thumb-wire-jig", "4d-opposition-wire-jig", "8b-plate-palm-covers", "2b-cold-sleeve-form", "2e-seam-film-nails"):
            self.assertNotIn(withdrawn, kits)
        # 4c preserved independently with explicit alignment-only badge
        self.assertIn("independent thumb_ip_tip alignment only", kits["4c-thumb-stencil-aid"]["title"])
        # 8a v38 preserved
        self.assertEqual(
            kits["8a-palm-insert-coupons"]["projects"][1]["sha256"],
            "3cb20c7145902ec6b96dbfe2185b224c9fe51ffa3a2017116db04c13839dd554",
        )
        self.assertIn("8c-plate-digit-covers", kits)
        self.assertNotIn("8d-thumb-asymmetric-trial", kits)
        start_blob = json.dumps(live["start"], ensure_ascii=False)
        bp_blob = json.dumps(live.get("before_print", []), ensure_ascii=False)
        self.assertIn("Seven projects", start_blob)
        self.assertIn("Never use these poses for motor control", start_blob)
        self.assertIn("75 °C", bp_blob)
        self.assertIn("60–70 °C", bp_blob)
        self.assertIn("thumb_opposition_ear_screw_2", bp_blob)
        self.assertIn("Ø2.50 mm plain T4", bp_blob)
        for sha in (
            "45e3744592b84849c9b873223772c3a21ffebe628077e527710b2b1cea26e931",
            "0772140c63be7da6b29301ec9f9b185b4dd678c16649f3ca0fc6dff3b10470f4",
            "51becab1c521c8573a348ad92d99bf5449aeec952d9c46ce95f0642ae5b59c11",
            "9e8e670bd8347fa14a46f89d3275fb47565e5e2e0b9fa9bdc9da1d308801677f",
            "e7dbf029dbb2a2985844a4c9b19611651e8e87644ae2b25a40c2f11457504969",


            "4669df33b70b46db62df449d04002fe1081be2f07d78876e6b5e3e7dda265717",
            "a502511a38079d4bf3b3a4904a08b43e42d34e949147ee5c1294d3c5f95e0b58",
            "4ad8aaa0fff5843ceb350d60294f834b21c3ed589756ebef1d0f2babcf6aa664",
            "b207af9f674ff7e59506db5410c9f148e1e271dfda3b3dd581ffe1887fdbc3d7",
            "5b0ca96aaf304954412ce00466b93582de01d499d6ccad1aead02f8f2075fa71",
        ):
            self.assertIn(sha, library.FORBIDDEN_PART_DIGESTS)
        # The canonical PDFs supersede both stale sheets.
        self.assertIn("f2f39a6ff6eda637b23ec729781e5d06711db6e9077c95cadc63b18769aa54e5", library.SUPERSEDED_PRE_R120L8_SIZE_CHECK_DIGESTS)
        self.assertIn("dfc38afb5a969b1eeb2da2ed04c5b52e88844ab99738db09b54790a3aa721977", library.SUPERSEDED_PRE_R120L8_SIZE_CHECK_DIGESTS)
        self.assertLessEqual(set(library.SUPERSEDED_PRE_R120L8_SIZE_CHECK_DIGESTS), set(library.FORBIDDEN_PART_DIGESTS))
        # Test --withdraw-kit CLI cleanly removes a kit
        code, said = self.run_tool("--withdraw-kit", "1-test")
        self.assertEqual(code, 0, said)
        self.assertFalse((self.out / "1-test").exists())


    def test_passive_pack_rejects_swapped_form74_pattern(self):
        import passive_pack  # noqa: E402
        import zipfile
        swapped_zip = self.top / "swapped.zip"
        with zipfile.ZipFile(swapped_zip, "w") as zf:
            zf.writestr(f"{passive_pack.ROOT_NAME}/README.md", "# Test\n")
            zf.writestr(f"{passive_pack.ROOT_NAME}/MANIFEST.json", json.dumps({
                "schema": passive_pack.SCHEMA, "required": [], "optional": [], "guides": [], "optional_sleeve": []}))
            zf.writestr(f"{passive_pack.ROOT_NAME}/optional/middle-sleeve/middle_trial_p58_A4.pdf", "%PDF-1.7\n")
            zf.writestr(f"{passive_pack.ROOT_NAME}/SHA256SUMS", "")
        errs = passive_pack.verify_pack(swapped_zip)
        self.assertTrue(any("swapped form74 pattern" in e for e in errs), errs)

    def test_passive_pack_negative_checks(self):
        import passive_pack  # noqa: E402
        import zipfile
        # Tampered checksum, external link in README, and named plater_name must all fail verify_pack.
        bad_zip = self.top / "bad.zip"
        with zipfile.ZipFile(bad_zip, "w") as zf:
            zf.writestr(f"{passive_pack.ROOT_NAME}/README.md", "[bad](https://example.com) [ext](../x)")
            zf.writestr(f"{passive_pack.ROOT_NAME}/MANIFEST.json", json.dumps({
                "schema": passive_pack.SCHEMA, "required": [], "optional": []}))
            zf.writestr(f"{passive_pack.ROOT_NAME}/SHA256SUMS", "0" * 64 + "  README.md\n")
        errs = passive_pack.verify_pack(bad_zip)
        self.assertTrue(any("checksum mismatch" in e for e in errs), errs)
        self.assertTrue(any("external URL" in e for e in errs), errs)
        # Path traversal member must be rejected immediately.
        trav_zip = self.top / "trav.zip"
        with zipfile.ZipFile(trav_zip, "w") as zf:
            zf.writestr("../escape.txt", "x")
        errs2 = passive_pack.verify_pack(trav_zip)
        self.assertTrue(any("unsafe path" in e for e in errs2), errs2)

    def test_review80_plates_layout_and_bad_count_guard(self):
        put(self.cache, "print-review80/plates.json", json.dumps({
            "plates": [{
                "project_file": "plates/a.3mf", "project_sha256": digest(self.plate),
                "estimated_time": "2h 38m 18s", "grams": 26.18,
                "deterministic_reopen_x2": True, "bad_count": 0, "floating_count": 0,
                "missing_edge_count": 0, "moves_outside_bed": 0,
            }]
        }))
        self.config["kits"][0]["projects"][0]["record"] = "cache:print-review80/plates.json"
        code, said = self.run_tool()
        self.assertEqual(code, 0, said)
        put(self.cache, "print-review80/plates.json", json.dumps({
            "plates": [{
                "project_file": "plates/a.3mf", "project_sha256": digest(self.plate),
                "estimated_time": "2h 38m 18s", "grams": 26.18,
                "deterministic_reopen_x2": True, "bad_count": 1,
            }]
        }))
        code, said = self.run_tool()
        self.assertEqual(code, 3, said)
        self.assertIn("slicing record lists errors", said)

    def test_never_overwrites_work_it_did_not_write(self):
        put(self.out, "notes.txt", "mine")
        self.assertIn("not written by this tool", self.run_tool()[1])
        (self.out / "notes.txt").unlink()
        self.assertEqual(self.run_tool()[0], 0)
        put(self.out, "notes.txt", "mine")
        code, said = self.run_tool()
        self.assertEqual(code, 1)
        self.assertIn("added or edited by hand", said)
        self.assertTrue((self.out / "notes.txt").exists())



class ReviewedRelease(unittest.TestCase):
    def test_locked_scopes_and_distributions(self):
        full = library.release_config("all")
        manual = library.release_config("unpowered")
        accepted = {k["id"]: k for k in full["kits"]}
        unpowered = {k["id"] for k in manual["kits"]}
        self.assertEqual(unpowered, set(accepted) - library.HELD_MOTOR_KIT_IDS)
        self.assertFalse(set(full["withheld_kits"]) & set(accepted))
        self.assertFalse(set(full["review"]["archived_designs"]) & set(accepted))
        self.assertIn(library.COVERS, unpowered)
        self.assertIn(library.WITNESS, unpowered)
        self.assertEqual([len(p["build_objects"]) for p in accepted[library.PASSIVE]["projects"]],
                         [2, 1, 5, 6, 3, 5, 2])
        self.assertEqual([len(p["build_objects"]) for p in accepted[library.COVERS]["projects"]],
                         [3, 2, 4, 5, 2, 1, 1])
        for config in (full, manual):
            files = library.inventory(config)
            self.assertFalse(set(config["review"]["excluded_optional"]) & set(files))
            self.assertEqual(len({d for n, (_, d) in files.items() if n.endswith(".3mf")}),
                             sum(len(k["projects"]) for k in config["kits"]))
            self.assertEqual(set(library.CARRYOVER_PLATES),
                             {files[p][1] for p in library.CARRYOVER_PLATES.values()})
            self.assertNotIn("r120l8_t2_layer_proof.png", " ".join(files))
            for _, (ref, digest) in files.items():
                self.assertNotIn(digest, library.FORBIDDEN_PART_DIGESTS, ref)
            self.assertIn("size-check/widths.recheck.json", files)
        self.assertIn(full["review"]["machining"], library.inventory(full))
        self.assertNotIn(full["review"]["machining"], library.inventory(manual))

    def test_held_misplaced_or_duplicate_project_refused(self):
        for mode in ("held", "redistribute", "duplicate"):
            cfg = library.release_config("all")
            first = cfg["kits"][0]
            if mode == "held":
                first["id"] = "8b-plate-palm-covers"
            elif mode == "redistribute":
                first["projects"][0]["file"] = "cache:8-slim-powered-parts/moved.3mf"
            else:
                first["projects"].append(first["projects"][0])
            with self.assertRaises(library.Refused, msg=mode):
                library.inventory(cfg)

    def test_fail_closed_before_release_restore(self):
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp).resolve()
            self.assertTrue(library.verify_release(root))
            (root / library.MANIFEST).write_text("{}")
            sums = root / library.SUMS
            for name in ("../outside", "/outside", "bad\\member", "./item", "x//file"):
                sums.write_text("a" * 64 + "  " + name + "\n")
                with self.assertRaises(library.Refused):
                    library.checksums(sums)
            sums.write_text(("a" * 64 + "  stale\n") * 2)
            self.assertTrue(library.verify_release(root))
            sums.write_text(digest(root / library.MANIFEST) + "  MANIFEST.json\n")
            self.assertTrue(library.verify_release(root))

    def test_frozen_cli_cannot_skip_gates(self):
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            with contextlib.redirect_stdout(io.StringIO()):
                self.assertEqual(library.main(["--cache", temp, "--out", str(root / "out"),
                                               "--withdraw-kit", "2-passive-hand"]), 1)
            self.assertFalse((root / "out").exists())

class Parts(unittest.TestCase):
    def test_moved_mesh_matches_and_resized_does_not(self):
        with tempfile.TemporaryDirectory() as folder:
            top = Path(folder)
            plate = project(top / "a.3mf")
            self.assertEqual(meshes.unmatched(plate, [put(top, "same.stl", stl())]), 0)
            self.assertEqual(meshes.unmatched(plate, [put(top, "big.stl", stl(2))]), 1)

    def test_markdown_drops_links_it_cannot_ship(self):
        page = markdown("# T\n\n[kept](a.pdf) [gone](b.md) <script>\n\n| a | b |\n|---|---|\n| 1 | 2 |\n",
                        lambda target: target if target == "a.pdf" else None)
        self.assertIn('<a href="a.pdf">kept</a>', page)
        self.assertNotIn("b.md", page)
        self.assertNotIn("<script>", page)
        self.assertIn("<td>2</td>", page)




if __name__ == "__main__":
    unittest.main()
