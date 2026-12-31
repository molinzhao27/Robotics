"""Plate-only admission controls. Run directly with BARE PLATE PROJECT --report FILE.

The integration cases use the real production pair and a real native file.
Byte-level admission and the semantic delta tests are exercised separately.
"""
import argparse
import copy
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
import zipfile
from xml.etree import ElementTree as ET

if __package__:
    from . import hand20_freecad as core, plate_static as plate
else:
    import hand20_freecad as core
    import plate_static as plate


def options(*exports, **kw):
    return SimpleNamespace(**({"exports": exports, "mode": "static", "interim": False} | kw))


class TestPlateStatic(unittest.TestCase):
    def test_exclusive_arguments(self):
        for opts in ({"mode": "pose"}, {"interim": True}, {"profile_json": "p"}, {"waypoints_json": "w"},
                     {"inventory_json": "i"}, {"allowlist_json": "a"}):
            with self.subTest(options=opts), self.assertRaisesRegex(SystemExit, "Plate static"):
                core.PlateStaticPair(options("bare", "plate", **opts))
        for args in ((), ("plate",), ("bare", "plate", "extra")):
            with self.subTest(args=args), self.assertRaisesRegex(SystemExit, "bare and Plate"):
                core.PlateStaticPair(options(*args))

    def test_classification(self):
        self.assertEqual(core.classify({"group": "mechanical"}, "mechanical"), ("skin_mechanical", "skin"))
        self.assertEqual(core.classify({"group": "palm", "process": "buy"}, "mechanical"), ("mechanism", "real"))
        self.assertEqual(core.classify({"group": "mechanical", "process": "cast"}, "working"), ("mechanism", "real"))
        self.assertNotIn("mechanical", core.BASE_VARIANTS)


def run_controls(bare_dir, plate_dir, native):
    refused = {}

    def reject(name, reason, operation):
        try:
            operation()
        except SystemExit as e:
            if reason not in str(e):
                raise AssertionError(f"{name} rejected for a different reason: {e}") from e
            refused[name] = reason
            return
        raise AssertionError(f"{name} was accepted")

    pair = core.PlateStaticPair(options(bare_dir, plate_dir))
    (source,) = core.load(pair)
    root, full, rows = source
    bare = json.loads((bare_dir / "manifest.json").read_bytes())
    a, b = plate.validate_delta(bare, full)
    if root != plate_dir.resolve() or rows != full["parts"] or len(rows) != 443:
        raise AssertionError("wrong STEP source")
    plate.validate_native(native, b)
    reject("ordinary_combination", "palm_guard_1_screw differs from the mechanism export",
           lambda: core.load([bare_dir, plate_dir]))
    reject("ordinary_standalone", "give one mechanism", lambda: core.load([plate_dir]))
    reject("missing_bare", "supply bare and Plate", lambda: core.PlateStaticPair(options(plate_dir)))
    reject("extra_skin", "supply bare and Plate", lambda: core.PlateStaticPair(options(bare_dir, plate_dir, plate_dir)))
    reject("reversed_pair", "bare manifest SHA256 mismatch", lambda: core.PlateStaticPair(options(plate_dir, bare_dir)))
    for key, value, message in [
        ("mode", "pose", "static, complete exports only"), ("interim", True, "static, complete exports only"),
        *[(k, "unused.json", "no motion inputs accepted")
          for k in ["profile_json", "waypoints_json", "allowlist_json", "inventory_json"]]
    ]:
        reject(key, message, lambda: core.PlateStaticPair(options(bare_dir, plate_dir, **{key: value})))
    reject("direct_pose_build", "cannot be articulated", lambda: core.build(SimpleNamespace(exports=pair, mode="pose")))
    reject("direct_interim", "complete production exports", lambda: core.load(pair, interim=True))

    def delta(name, reason, edit):
        modified = copy.deepcopy(full)
        by_name = {r["name"]: r for r in modified["parts"]}
        edit(modified, by_name)
        reject(name, reason, lambda: plate.validate_delta(bare, modified))

    first = "palm_guard_1_screw"
    delta("missing_swap", "exactly four guard", lambda d, r: r[first].update(a[first]))
    delta("duplicate_guard", "duplicate mechanical IDs", lambda d, r: r[first].update(name="palm_guard_2_screw"))
    delta("renamed_shield", "wrong Plate additions", lambda d, r: r["plate_shield"].update(name="other_shield"))
    delta("wrong_cup_link", "cover attachment", lambda d, r: r["plate_ring_dip_cup"].update(link="middle_dip"))
    delta("extra_cuff_substitution", "exactly four guard",
          lambda d, r: r["palm_cuff_1_screw"].update(sku=plate.PLATE_SKU))
    delta("guard_wrong_sku", "specified ISO 14581 M2x8", lambda d, r: r[first].update(sku="ISO 14581 M2x9"))
    delta("guard_wrong_metadata", "specified ISO 14581 M2x8", lambda d, r: r[first]["meta"].update(grip_mm=1.9))
    delta("guard_moved", "unexpected fields changed", lambda d, r: r[first]["world_from_stl"][0].__setitem__(3, 1.0))
    delta("guard_shortened", "length mismatch", lambda d, r: r[first]["bounds_mm"][1].__setitem__(2, 11.1))
    delta("guard_off_axis", "axis, head", lambda d, r: r[first]["center_mm"].__setitem__(1, 3.4))
    delta("guard_wrong_volume", "added shank volume", lambda d, r: r[first].update(volume_mm3=26))
    delta("changed_frame", "world_from_body", lambda d, r: d["world_from_body"]["ring_dip"][0].__setitem__(3, 99))
    delta("changed_joint", "joint_degrees", lambda d, r: d["joint_degrees"].update(ring_dip=1))
    delta("diagnostic", "incomplete mechanical", lambda d, r: d.update(diagnostic=True))
    delta("wrong_skeleton", "identity or pose", lambda d, r: d.update(skeleton_sha256="0" * 64))

    with tempfile.TemporaryDirectory() as folder:
        trial = Path(folder)
        manifest = trial / "manifest.json"
        true_bytes = (plate_dir / "manifest.json").read_bytes()
        manifest.write_bytes(true_bytes + b" ")
        reject("stale_manifest", "Plate manifest SHA256 mismatch",
               lambda: core.PlateStaticPair(options(bare_dir, trial)))
        manifest.write_bytes(true_bytes)
        (trial / "assembly.step").write_bytes((bare_dir / "assembly.step").read_bytes())
        reject("bare_step_for_plate", "Plate STEP SHA256 mismatch",
               lambda: core.PlateStaticPair(options(bare_dir, trial)))
        mesh = trial / b[first]["stl"]
        mesh.parent.mkdir()
        mesh.write_bytes((bare_dir / a[first]["stl"]).read_bytes())
        reject("short_mesh_for_long_screw", "differs from manifest stl_sha256",
               lambda: core._check_stl_path(trial, b[first], verify_hash=True))
        reject("escaping_mesh_path", "unsafe or unexpected STL path",
               lambda: core._check_stl_path(trial, dict(b[first], stl="../bad.stl"), verify_hash=True))
        with zipfile.ZipFile(native) as project:
            original = project.read("Document.xml")

        def tamper(name, reason, edit):
            doc = ET.fromstring(original)
            edit(doc)
            victim = trial / "modified.FCStd"
            with zipfile.ZipFile(victim, "w") as fake:
                fake.writestr("Document.xml", ET.tostring(doc))
            reject(name, reason, lambda: plate.validate_native(victim, b))

        obj = f"ObjectData/Object[@name='{first}']/Properties/Property"
        tamper("short_sku_in_project", "changed SKU",
               lambda doc: doc.find(obj + "[@name='SKU']/String").set("value", plate.BARE_SKU))
        tamper("forged_grip_in_project", "changed Notes",
               lambda doc: doc.find(obj + "[@name='Notes']/String").set("value", '{"grip_mm":1.9}'))
        tamper("external_master", "internal link",
               lambda doc: doc.find(obj + "[@name='LinkedObject']/XLink").set("file", "external.FCStd"))
        tamper("articulation", "expected static objects",
               lambda doc: doc.find("Objects/Object[@name='README']").set("type", "App::VarSet"))
        tamper("live_expression", "expected static objects",
               lambda doc: ET.SubElement(doc.find("ObjectData/Object"), "Expression", expression="JointPose.ring_dip"))

        def duplicate(doc):
            ET.SubElement(doc.find("Objects"), "Object", type="Part::Feature", name="bare_guard_copy")
            ET.SubElement(doc.find("ObjectData"), "Object", name="bare_guard_copy")

        tamper("extra_untracked_geometry", "unexpected geometry", duplicate)
    return {
        "project_sha256": plate.sha256(native), "bare_manifest_sha256": plate.BARE_MANIFEST,
        "bare_step_sha256": plate.BARE_STEP, "plate_manifest_sha256": plate.PLATE_MANIFEST,
        "plate_step_sha256": plate.PLATE_STEP, "geometry_source": "mechanical/assembly.step",
        "bare_meshes_verified": len(a), "plate_meshes_verified": len(b),
        "identical_rows": sum(a[n] == b[n] for n in a),
        "changed_rows": {n: {k: [a[n][k], b[n][k]] for k in sorted(plate.GUARD_DELTA)} for n in plate.GUARDS},
        "added_rows_by_link": dict(sorted(plate.COVERS.items())),
        "rejected_count": len(refused), "rejected_controls_expected_reason": refused,
        "scope": "Native metadata tests mutate copies of the real Document.xml. Geometry controls use FreeCAD separately.",
    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bare", type=Path)
    parser.add_argument("plate", type=Path)
    parser.add_argument("project", type=Path)
    parser.add_argument("--report", type=Path, required=True)
    args = parser.parse_args()
    tests = unittest.defaultTestLoader.loadTestsFromTestCase(TestPlateStatic)
    if not unittest.TextTestRunner().run(tests).wasSuccessful():
        raise SystemExit(1)
    report = run_controls(args.bare, args.plate, args.project)
    args.report.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
    print(f"Rejected {report['rejected_count']} controls")
