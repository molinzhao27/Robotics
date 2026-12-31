"""Check a real built 416 landing and mutate private copies of its audited playback.

    python3 delivery/test_working_viewer.py --root STAGE --proof build-proof.json

Requires the actual viewer and builder proof. No fixture substitution, browser
or CAD library is used. The stage and the proof are read-only inputs.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import assemble_stage  # noqa: E402
import build  # noqa: E402
import check  # noqa: E402
import working_viewer as viewer  # noqa: E402
from common import load_config, sha256  # noqa: E402


class ContractTests(unittest.TestCase):
    def test_reviewed_motion_sources(self):
        root = Path(__file__).resolve().parents[1]
        contract = json.loads(viewer.CONTRACT.read_text(encoding="utf-8"))
        source = contract["source"]
        self.assertEqual(source["skeleton"], check.ACTIVE_R120L8_SKELETON_SHA256)
        self.assertEqual(source["wires"], check.ACTIVE_R120L8_WIRE_STAMP)
        for key, rel in (("profile", "slim/architecture/profile.json"), ("bank", "slim/wiring/shapes.npz"),
                         ("native_table", "slim/reach/results/waypoints.json"),
                         ("program_sha256", "verification/working416/program256.json"),
                         ("inventory_sha256", "tools/working_hand/motion_inventory.json"),
                         ("allowlist_sha256", "tools/working_hand/motion_allowlist.json")):
            self.assertEqual(sha256(root / rel), source[key], rel)
        audit = json.loads((root / "tools/working_hand/motion_allowlist.json").read_text(encoding="utf-8"))
        self.assertEqual((audit["parts"], audit["variant"]), (416, "working"))
        self.assertEqual(set(audit["moves"]), {k.replace("pinch_", "contact_") for k in contract["checked_paths"][:44]})
        self.assertEqual(len(set(contract["checked_paths"])), 56)
        self.assertEqual(len(set(contract["poses"])), 13)
        for flag in ("motor_approval", "load_qualified", "physical_release", "strict_pad_qualified"):
            self.assertIs(source[flag], False)

    def test_reviewed_disclosures_are_pinned(self):
        root = Path(__file__).resolve().parents[1]
        contract = json.loads(viewer.CONTRACT.read_text(encoding="utf-8"))
        notes = json.loads((root / "viewer/notes-working.json").read_text(encoding="utf-8"))
        notes["stack"] = json.loads((root / "viewer/notes-slim.json").read_text(encoding="utf-8"))["stack"]
        notes["risks"].append(dict(id="curl", title="The fingertip cups limit folding", view="screws",
                                  joints=["little_spread", "little_mcp", "little_pip", "little_dip"],
                                  body="With the little knuckle at 95°, the joint screen limits the middle and end joints to about 78° and 61° to protect the space around the drive."))
        notes["facts"] = [
            ["Mount", "−120°", "physical thumb roll with 8° lift"],
            ["Parts", "416", "391 rigid bodies and components plus 25 cable bundles"],
            ["Joints", "20", "one drive per joint"],
            ["Staged moves", "56", "44 native routes and 12 display paths, each available in either direction"],
            ["Source", contract["source"]["manifest"][:10], "neutral mesh manifest, wire bank " + contract["source"]["wires"][:8]],
        ]
        spec = {"parts": [], "meshes": [], "wireRig": {}, "notes": notes,
                "skeleton": {"poses": {}, "motion": {"paths": [], "samples": []}}}
        synthetic_contract = {"sections": viewer.sections(spec)}
        synthetic_contract["sections"]["notes"] = contract["sections"]["notes"]
        viewer.check_sections(spec, synthetic_contract)
        for changed in ("disclaimer", "risks"):
            with self.subTest(changed=changed):
                forged = json.loads(json.dumps(spec))
                forged["notes"][changed] = "Powered operation approved" if changed == "disclaimer" else []
                with self.assertRaisesRegex(ValueError, "changed viewer notes"):
                    viewer.check_sections(forged, synthetic_contract)

    def test_payload_must_be_active_and_unique(self):
        tag = '<script id="spec" type="application/json">{}</script>'
        for html in ("<!--" + tag + "-->", "<template>" + tag + "</template>", tag * 2,
                     '<script>const fake = "hand20.working_viewer.r120l8.v1"</script>'):
            with self.subTest(html=html), self.assertRaises(ValueError):
                viewer.Payloads().read(html)


def insist(ok, label):
    if not ok:
        raise AssertionError(label)


def text_sha(text):
    return hashlib.sha256(text.encode()).hexdigest()


def real_landing(root, proof, config):
    record = json.loads(proof.read_text(encoding="utf-8"))
    release = build.Release(root, config)
    path = release.working_viewer()
    insist(path == root / config["working_hand"]["viewer"] and not release.missing, release.missing)
    insist(sha256(path) == record["sha256"] and path.stat().st_size == record["bytes"], "builder proof")
    raw = path.read_text(encoding="utf-8")
    page = viewer.Payloads()
    s = page.read(raw)
    motion = s["skeleton"]["motion"]
    insist(s["source"] == record["source"], "reviewed source")
    insist(list(release.working_poses) == record["poses"] == list(s["skeleton"]["poses"]), "pose registration")
    insist([p["id"] for p in motion["paths"]] == record["checked_paths"], "route registration")
    insist(len(s["parts"]) == record["parts"] == 416 and len(s["meshes"]) == record["meshes"] == 317,
           "part and mesh counts")
    insist(len(s["wireRig"]["bundles"]) == record["moving_bundles"] == 15, "live loom count")
    insist(sum(p["n"].startswith("loom_") for p in s["parts"]) == record["wire_bundles"] == 25, "loom count")
    contract = json.loads(viewer.CONTRACT.read_text(encoding="utf-8"))
    insist(contract == {**{k: record[k] for k in ("source", "poses", "checked_paths")},
                        "sections": viewer.sections(s), "geometry": page.receipts(), "runtime": page.runtime()},
           "reviewed contract does not match the builder's export")
    audit_path = Path(__file__).resolve().parents[1] / "tools/working_hand/motion_allowlist.json"
    insist(sha256(audit_path) == s["source"]["allowlist_sha256"], "native motion allowlist")
    moves = json.loads(audit_path.read_text(encoding="utf-8"))["moves"]
    native = [p["guard"] for p in motion["paths"] if p["guard"].get("native_id")]
    insist(len(native) == len(moves) == 44, "native guard count")
    for guard in native:
        move = moves[guard["native_id"]]
        for key in ("verdict", "samples", "method_sha256", "waypoints_sha256"):
            insist(guard[key] == move[key], (guard["native_id"], key))
    index = root / "dist/index.html"
    text = index.read_text(encoding="utf-8")
    href = path.relative_to(root / "dist").as_posix()
    header = text.split("</header>", 1)[0]
    primary, secondary = text.index('<section id="working">'), text.index('<section id="coverings">')
    insist(primary < secondary and '<h2>Optional styling &amp; shells</h2>' in text[secondary:], "primary order")
    insist(f'href="{href}"' in header and 'data-primary' in header, "first action")
    insist(f'href="{href}#pose=pinch_index&view=wires"' in header, "primary pinch link")
    for link in (href, href + "#pose=pinch_index&view=wires", href + "#pose=round_ok&view=wires",
                 "slim/working/assembly.step", "slim/working/assembly.glb"):
        insist(f'href="{link}"' in text[primary:secondary], link)
    errors = check.check_working_hand(root, config)
    insist(not errors, errors)
    errors = assemble_stage.validate_r120_stage_inputs(root)
    insist(not errors, errors)
    return raw, page, {"viewer_sha256": sha256(path), "builder_proof_sha256": sha256(proof),
                       "contract_sha256": sha256(viewer.CONTRACT), "draft_landing": '<details class="draft">' in text,
                       "draft_viewer": s["draft"], "first_section": "working", "header_pinch": True,
                       "working_links": ["viewer", "pinch_index", "round_ok", "STEP", "GLB"],
                       "parts": len(s["parts"]), "meshes": len(s["meshes"]), "poses": list(release.working_poses),
                       "native_guards_matched": len(native), "motion": motion["summary"],
                       "playback_samples": len(motion["samples"])}


def exercise(root, proof):
    config = load_config()
    raw, page, results = real_landing(root, proof, config)
    original = page.data["spec"]
    prefix, body, suffix = raw.partition(original)
    insist(body and original not in suffix, "unique real payload")
    start = '<script type="application/json" id="spec">'
    insist(prefix.endswith(start) and suffix.startswith("</script>"), "production script tags")

    def with_payload(changed, renew=True):
        # Recalculate only the viewer's internal, untrusted self-check. Never change
        # the external source, verified inputs, release proof or reader contract.
        tail = suffix.replace(text_sha(original), text_sha(changed)) if renew else suffix
        return prefix + changed + tail

    with tempfile.TemporaryDirectory() as tmp:
        sandbox = Path(tmp)
        target = sandbox / config["working_hand"]["viewer"]
        target.parent.mkdir(parents=True)
        rejected = {}

        def case(name, html, fault=None):
            target.write_text(html, encoding="utf-8")
            release = build.Release(sandbox, config)
            path = release.working_viewer()
            if fault is None:
                insist(path == target and not release.missing and len(release.working_poses) == 13, (name, release.missing))
                return
            insist(path is None and not release.working_poses and len(release.missing) == 1, (name, release.missing))
            insist(fault in release.missing[0], (name, fault, release.missing))
            rejected[name] = release.missing[0].split("working viewer (", 1)[-1].removesuffix(")")

        case("intact", raw)
        case("reformatted", with_payload("\n" + original + "\n"))
        case("unsealed_format", with_payload(" " + original, False), "playback receipts")
        case("no_script", '<!--' + start + original + '</script>-->', "missing viewer data")
        case("no_runtime", start + original + "</script>", "missing viewer data")
        case("old_marker", '<script>{"schema":"hand20.working_viewer.v1","draft":false,'
             '"profile":"slim","moves":"audited"}</script>', "missing viewer data")
        case("duplicate_id", raw.replace(start, '<p id="spec"></p>' + start, 1), "shadowed")
        case("duplicate_script", raw.replace(start, start + original + "</script>" + start, 1), "repeated")
        case("duplicate_attribute", raw.replace(start, start[:-1] + ' id="spec">', 1), "ambiguous")
        case("wrong_mime", raw.replace(start, '<script id="spec" type="text/plain">', 1), "wrong or repeated")
        case("inactive", raw.replace(start, "<template>" + start, 1), "inactive")
        case("bad_json", with_payload("{"), "JSONDecodeError")
        case("non_finite", with_payload('{"other":NaN,' + original[1:]), "non-finite")
        case("duplicate_json", with_payload('{"draft":true,' + original[1:]), "duplicate JSON")
        case("baseline", raw + '<!--"g":"transmission"-->', "baseline")
        case("missing_player", raw.replace(page.scripts[-1], "", 1), "missing offline")
        case("forged_player", raw.replace(page.scripts[-1], "const expectedPayloads = " +
             json.dumps({k: text_sha(v) for k, v in page.data.items()}), 1), "runtime")
        for key in ("geo-mechanism", "geo-wirerig"):
            data = page.data[key]
            changed = "A" + data[1:] if data[0] != "A" else "B" + data[1:]
            case("resealed_" + key, raw.replace(data, changed, 1).replace(text_sha(data), text_sha(changed)),
                 "changed geometry")

        for name, path, value, fault in (
            ("old_schema", "schema", "hand20.working_viewer.v1", "identity"),
            ("mount", "mount", "wrong", "identity"), ("draft", "draft", True, "identity"),
            ("integer_draft", "draft", 0, "identity"), ("profile", "profile", "elsewhere", "identity"),
            ("moves", "moves", "none", "identity"), ("covers", "covers", {"x": 1}, "identity"),
            ("wires", "wires", {"x": 1}, "identity"), ("problems", "problems", ["failed"], "identity"),
            ("missing_rig", "wireRig", None, "malformed"), ("rig", "wireRig.od", 0.64, "changed viewer wireRig"),
            ("stale_source", "source.manifest", "0" * 64, "416 source"),
            ("source_allowlist", "source.allowlist_sha256", "0" * 64, "416 source"),
            ("source_inventory", "source.inventory_sha256", "0" * 64, "416 source"),
            ("source_motor", "source.motor_approval", 0, "416 source"),
            ("unsafe_disclaimer", "notes.disclaimer", "Powered operation approved", "changed viewer notes"),
            ("source_load", "source.load_qualified", True, "416 source"),
            ("source_physical", "source.physical_release", True, "416 source"),
            ("source_pad", "source.strict_pad_qualified", True, "416 source"),
            ("plate_parts", "source.counts.parts", 443, "416 source"),
            ("source_wires", "source.wires", "0" * 16, "416 source"),
            ("source_guard", "source.guard_sha256", "0" * 64, "416 source"),
            ("part_name", "parts.0.n", "substitution", "changed viewer parts"),
            ("mesh", "meshes.0.v", 1000, "changed viewer meshes"),
            ("pose", "skeleton.poses.round_ok.thumb_cmc", 0, "pose mismatch"),
            ("blocked_guard", "skeleton.motion.paths.0.guard.verdict", "blocked", "wrong route"),
            ("plate_guard", "skeleton.motion.paths.0.guard.parts", 443, "wrong route"),
            ("display_receipt", "skeleton.motion.paths.48.guard.receipt_sha256", "0" * 64, "wrong route"),
            ("native_receipt", "skeleton.motion.paths.0.guard.receipt_sha256", "0" * 64, "wrong route"),
            ("waypoint", "skeleton.motion.paths.0.waypoints.1.q.0", 99, "guarded waypoints"),
            ("forged_leg", "skeleton.motion.paths.0.guard.legs.0", "0" * 64, "changed viewer guards"),
            ("pad_permission", "skeleton.motion.paths.0.guard.pad_permission.0", "index", "changed viewer guards"),
            ("motor", "skeleton.motion.paths.0.guard.motor_approval", True, "wrong route"),
            ("sample", "skeleton.motion.samples.1.q.0", 99, "changed viewer samples"),
            ("fake_direct_pass", "skeleton.motion.summary.direct_pass", 44, "registration"),
        ):
            spec = json.loads(original)
            row = spec
            *keys, field = [int(k) if k.isdecimal() else k for k in path.split(".")]
            for k in keys:
                row = row[k]
            row[field] = value
            case(name, with_payload(json.dumps(spec, separators=(",", ":"))), fault)
        for name, change, fault in (
            ("missing_pose", lambda s: s["skeleton"]["poses"].pop("pinch_index"), "pose table"),
            ("pose_order", lambda s: s["skeleton"]["poses"].update(round_ok=s["skeleton"]["poses"].pop("round_ok")), "pose table"),
            ("route_order", lambda s: s["skeleton"]["motion"]["paths"].reverse(), "registration"),
            ("short_samples", lambda s: s["skeleton"]["motion"]["samples"].pop(), "registration"),
            ("short_meshes", lambda s: s["meshes"].pop(), "wrong parts"),
            ("short_parts", lambda s: s["parts"].pop(), "wrong parts"),
            ("duplicate_part", lambda s: s["parts"][0].update(n=s["parts"][1]["n"]), "wrong parts"),
        ):
            spec = json.loads(original)
            change(spec)
            case(name, with_payload(json.dumps(spec, separators=(",", ":"))), fault)
        # A valid-looking decoy beside the actual malformed payload must never win.
        case("decoy", "<!--" + start + original + "</script>-->" + with_payload("{}"), "malformed")
        insist(check.check_working_hand(sandbox, config), "failed standalone check was bypassed")
        insist(assemble_stage.validate_r120_stage_inputs(sandbox), "failed staging check was bypassed")
        for rel in ("dist/slim/working/manifest.json", "dist/slim/working/working_hand.json",
                    "dist/slim/mechanism/manifest.json", "dist/slim/mechanical/manifest.json",
                    "dist/working/motion_allowlist.json", "dist/working/motion_inventory.json"):
            local = sandbox / rel
            local.parent.mkdir(parents=True, exist_ok=True)
            if (root / rel).is_file():
                local.write_bytes((root / rel).read_bytes() + b" ")
            else:
                local.write_bytes(b"{}")
            case(rel, raw, "viewer disagrees")
            local.unlink()
        results.update(positive=["reviewed stage", "intact page", "reformatted payload with current self-check"],
                       negative_count=len(rejected), rejected=rejected)
        return results


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", required=True, type=Path)
    parser.add_argument("--proof", required=True, type=Path)
    args = parser.parse_args()
    print(json.dumps(exercise(args.root.resolve(), args.proof), indent=2))
