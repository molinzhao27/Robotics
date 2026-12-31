"""The 416-part working hand in the rig tools. Needs no Blender and no export.

  HAND20_PROJECT=<HAND20_SRC> python -m pytest tools/rig/tests/test_working416.py

The manifests here are made from the committed pin, so they hold its names and hashes but no geometry.
Set HAND20_WORKING_EXPORT, HAND20_BARE_EXPORT or HAND20_PLATE_EXPORT to test real exports as well.
"""
from __future__ import annotations

import copy
import json
import os
import subprocess
import sys
import types
from pathlib import Path

import pytest

RIG_DIR = Path(__file__).resolve().parents[1]
for folder in (RIG_DIR, RIG_DIR / "tests", RIG_DIR / "cinema"):
    if str(folder) not in sys.path:
        sys.path.insert(0, str(folder))

import guard_bridge  # noqa: E402
import guard_contract  # noqa: E402
import hand  # noqa: E402
import staged_motion  # noqa: E402

LOOP = [("open", "pinch_index"), ("pinch_index", "open"), ("open", "fist"), ("fist", "open")]
CUPS = {f"plate_{f}_dip_cup" for f in ("index", "middle", "ring", "little")}


@pytest.fixture(scope="module")
def proj():
    val = os.environ.get("HAND20_PROJECT")
    if not val:
        pytest.skip("set HAND20_PROJECT to a HAND20 source tree")
    return Path(val)


@pytest.fixture(scope="module")
def reader(proj):
    """The guard as stock Blender sees it, without CadQuery."""
    _, reach, G = guard_bridge._load_guard(proj)
    return guard_bridge._BlenderWorkingGuard(proj, G, reach)


@pytest.fixture(scope="module")
def pin(reader):
    return reader.pinned()


@pytest.fixture(scope="module")
def manifest(pin):
    parts = [dict(name=name, link=link, group=group, pose_mode=mode, meta={"role": role} if role else {},
                  stl_sha256=sha, process=process, material=material, sku=sku)
             for name, (link, group, mode, role, sha, process, material, sku) in pin["parts"].items()]
    return dict(schema=hand.SCHEMA, variant="working", pose="neutral", diagnostic=False, errors=[],
                skeleton_sha256=pin["skeleton_sha256"], motion=dict(inherits_motion_pins=False), parts=parts)


@pytest.fixture
def blender_guard(monkeypatch, reader):
    """Send every call through the reader. The made-up manifest is not whole enough for the real identity check."""
    P, reach, G = guard_bridge._load_guard(reader.root)
    monkeypatch.setattr(guard_bridge, "_load_working_guard", lambda root=None: (P, reach, G, reader))


@pytest.fixture(scope="module")
def plan(proj):
    return staged_motion.build_staged_motion(proj, LOOP, guard="working")


def test_pinned_hand_is_accepted_and_claims_only_itself(proj, pin, manifest, blender_guard):
    got = guard_bridge.verify_export_against_inventory(manifest, proj, manifest_sha256=pin["manifest_sha256"])
    assert got["export_parts"] == got["pinned_parts"] == 416
    assert got["qualification_boundary"] == "working_hand_416_audited_geometry"
    assert (got["working_assured"], got["plate_assured"], got["motor_approval"]) == (True, False, False)


def _drop_cup(m):
    m["parts"] = [p for p in m["parts"] if p["name"] != "plate_little_dip_cup"]


def _change(field, value):
    return lambda m: next(p for p in m["parts"] if p["name"] == "plate_little_dip_cup").update({field: value})


@pytest.mark.parametrize("spoil, why", [
    (_drop_cup, "part mismatch"),
    (lambda m: m["parts"].append(dict(m["parts"][0], name="plate_index_dip_nail")), "part mismatch"),
    (lambda m: m["parts"].append(dict(m["parts"][0])), "repeats a part name"),
    (_change("stl_sha256", "0" * 64), "differs from pinned 416"),       # for example a trimmed little cup
    (_change("material", "PETG"), "differs from pinned 416"),
    (_change("link", "ring_dip"), "differs from pinned 416"),
    (lambda m: m.update(sources_sha256={"a": "b"}), "sources_sha256"),
    (lambda m: m.update(motion=dict(inherits_motion_pins=True)), "inherits_motion_pins"),
    (lambda m: m.update(pose="hero"), "neutral"),
    (lambda m: m.update(skeleton_sha256="0" * 64), "does not match active profile"),
    (lambda m: m.update(variant="mechanical"), "Plate inventory"),      # 416 parts are no Plate hand either
])
def test_any_other_hand_is_refused(proj, pin, manifest, blender_guard, spoil, why):
    bad = copy.deepcopy(manifest)
    spoil(bad)
    with pytest.raises(ValueError, match=why):
        guard_bridge.verify_export_against_inventory(bad, proj, manifest_sha256=pin["manifest_sha256"])


@pytest.mark.parametrize("digest", [None, "0" * 64])
def test_needs_the_one_audited_manifest(proj, manifest, blender_guard, digest):
    with pytest.raises(ValueError, match="not the pinned one"):
        guard_bridge.verify_export_against_inventory(manifest, proj, manifest_sha256=digest)


def test_bare_companion_pin_is_not_for_this_hand(proj, pin, manifest, tmp_path):
    with pytest.raises(ValueError, match="bare companion"):
        guard_bridge.verify_export_against_inventory(
            manifest, proj, bare_inventory=tmp_path / "x.json", manifest_sha256=pin["manifest_sha256"])


def test_reader_and_real_guard_agree(reader):
    pytest.importorskip("cadquery")
    from tools.working_hand import core, motion as real

    assert reader.pinned() == real.pinned()
    listed = real.allowlist()
    assert reader.allowlist() == listed
    assert reader._method_sha(listed["scene_sha256"], real.pinned()) == listed["method_sha256"]
    assert set(core.CUPS) == CUPS
    for name in listed["moves"]:
        for ends in (name.split(">"), name.split(">")[::-1]):
            assert reader.staged_move(*ends) == real.staged_move(*ends)


@pytest.mark.parametrize("field, value, why", [
    ("schema", "hand20.motion_allowlist.v1", "not a working-hand motion allowlist"),
    ("variant", "mechanical", "not a working-hand motion allowlist"),
    ("inventory_sha256", "0" * 64, "another export"),
    ("scene_sha256", "0" * 64, "another method"),
    ("method_sha256", "0" * 64, "another method"),
])
def test_reader_refuses_a_changed_list(reader, monkeypatch, tmp_path, field, value, why):
    data = json.loads(reader.allow_path.read_text())
    (tmp_path / "list.json").write_text(json.dumps(dict(data, **{field: value})))
    monkeypatch.setattr(reader, "allow_path", tmp_path / "list.json")
    with pytest.raises(ValueError, match=why):
        reader.allowlist()


def test_reader_refuses_a_missing_or_foreign_pin(reader, monkeypatch, tmp_path):
    data = json.loads(reader.inv_path.read_text())
    monkeypatch.setattr(reader, "inv_path", tmp_path / "pin.json")
    with pytest.raises(ValueError, match="has no pin.json"):
        reader.pinned()
    stale = dict(data, working_files_sha256={k: "0" * 64 for k in data["working_files_sha256"]})
    for bad, why in ((dict(data, variant="mechanical"), "not a working-hand"),
                     (dict(data, skeleton_sha256="0" * 64), "another skeleton"), (stale, "source files changed")):
        reader.inv_path.write_text(json.dumps(bad))
        with pytest.raises(ValueError, match=why):
            reader.pinned()


IMPORT_WITHOUT = """
import sys
class Block:
    def find_spec(self, name, path=None, target=None):
        if name == {module!r}:
            raise ModuleNotFoundError(name, name=name)
sys.meta_path.insert(0, Block())
sys.path.insert(0, {rig!r})
import guard_bridge
print(type(guard_bridge.load_named_guard("working", {proj!r})[3]).__name__)
"""


def test_only_a_missing_outside_package_selects_the_reader(proj):
    def run(module):
        code = IMPORT_WITHOUT.format(module=module, rig=str(RIG_DIR), proj=str(proj))
        return subprocess.run([sys.executable, "-B", "-c", code], capture_output=True, text=True, timeout=60)
    assert run("cadquery").stdout.strip() == "_BlenderWorkingGuard"
    broken = run("slim.mechanical_digits")
    assert broken.returncode and "mechanical_digits" in broken.stderr and not broken.stdout


def test_default_clip_and_which_list_it_names(proj, pin, plan):
    assert plan["guard"] == "working" and plan["inventory_sha256"] == guard_bridge._sha(pin)
    assert plan["all_transitions_working_clear"] and not plan["all_transitions_plate_clear"]
    assert not plan["motor_approval"] and plan["fps"] == 30
    assert round(plan["seconds"] * plan["fps"]) == 380
    for guard in (None, "working"):
        got = guard_bridge.verify_motion_plan(plan, proj, guard=guard)
        assert got["ok"] and got["guard"] == "working"


def test_plans_do_not_cross_between_hands(proj, plan):
    with pytest.raises(ValueError, match="this hand needs 'plate'"):
        guard_bridge.verify_motion_plan(plan, proj, guard="plate")
    if guard_contract.live_refusal(proj):
        pytest.skip("the Plate audit does not fit this checkout")
    plate = staged_motion.build_staged_motion(proj, LOOP)
    assert plate["guard"] == "plate" and plate["all_transitions_plate_clear"]
    assert guard_bridge.verify_motion_plan(plate, proj)["guard"] == "plate"
    with pytest.raises(ValueError, match="this hand needs 'working'"):
        guard_bridge.verify_motion_plan(plate, proj, guard="working")
    # A plan from before the guard was named is a Plate plan, and its inventory hash still stops it here.
    plate.pop("guard")
    assert guard_bridge.verify_motion_plan(plate, proj)["guard"] == "plate"
    with pytest.raises(ValueError, match="inventory_sha256"):
        guard_bridge.verify_motion_plan(plate, proj, guard="working")


def test_changed_or_unnamed_waypoints_are_refused(proj, plan):
    bad = copy.deepcopy(plan)
    bad["moves"][0]["deg"]["index_mcp"] += 0.5
    with pytest.raises(ValueError, match="tampered/stale"):
        guard_bridge.verify_motion_plan(bad, proj)
    loose = dict(plan, moves=[{k: v for k, v in m.items() if k != "path_id"} for m in plan["moves"]])
    with pytest.raises(ValueError, match="missing explicit staged"):
        guard_bridge.verify_motion_plan(loose, proj, guard="working")


def test_an_unknown_guard_is_never_taken_for_plate(proj, plan):
    for call in (lambda: guard_bridge.resolve_clip_transition("open", "fist", project_root=proj, guard="bare"),
                 lambda: guard_bridge.verify_motion_plan(plan, proj, guard="bare"),
                 lambda: guard_bridge.verify_motion_plan(dict(plan, guard="bare"), proj),
                 lambda: staged_motion.build_staged_motion(proj, LOOP, guard="bare")):
        with pytest.raises(ValueError, match="guard must be one of"):
            call()


def test_only_the_working_hand_gets_a_white_thumb_pad(monkeypatch, manifest):
    for name, attrs in (("bpy", ()), ("mathutils", ("Matrix", "Vector"))):
        fake = types.ModuleType(name)
        for attr in attrs:
            setattr(fake, attr, object)
        monkeypatch.setitem(sys.modules, name, fake)
    monkeypatch.delitem(sys.modules, "cinema_look", raising=False)
    import cinema_look

    class Part(dict):
        name = ""

    def finish(name, working):
        row = next(p for p in manifest["parts"] if p["name"] == name)
        part = Part(cad_group=row["group"], cad_material=row["material"], cad_role=row["meta"].get("role", ""))
        part.name = name
        return cinema_look.classify_object(part, working)
    assert finish("thumb_ip_pad", False) == "thumb_pad_graphite"
    assert finish("thumb_ip_pad", True) == "cast_contact_white"
    assert {finish(cup, True) for cup in CUPS} == {"cast_contact_white"}
    monkeypatch.delitem(sys.modules, "cinema_look")


@pytest.mark.parametrize("key, count, boundary", [
    ("HAND20_WORKING_EXPORT", 416, "working_hand_416_audited_geometry"),
    ("HAND20_BARE_EXPORT", 412, None),
    ("HAND20_PLATE_EXPORT", 443, "plate_audited_geometry"),
])
def test_real_exports(proj, tmp_path, key, count, boundary):
    if not os.environ.get(key):
        pytest.skip(f"set {key}")
    export = Path(os.environ[key])
    H = hand.load(export)
    bare = None
    if boundary is None:
        bare, boundary = tmp_path / "bare.json", "bare_pinned_visual_not_plate_assured"
        guard_bridge.pin_bare_inventory(export, bare, proj)
    got = guard_bridge.verify_export_against_inventory(
        H.manifest, proj, bare_inventory=bare, manifest_sha256=H.manifest_sha256)
    assert got["export_parts"] == len(H.meshes) == count and got["qualification_boundary"] == boundary
