"""Fail-closed checks of the exposed working hand on a small stand-in pair of parents, then the four real cups.

    python -m pytest tools/working_hand -k "not live"    # seconds
"""
from collections import Counter
from copy import deepcopy
import csv
from dataclasses import replace
from hashlib import sha256
import json
import struct
from types import SimpleNamespace

import manifold3d
import numpy as np
import pytest

from handcad.core import place
from handcad.export import _bom
from handcad.export_mesh import _triangles
from slim import links, mechanical_digits, profile
from slim.architecture import motion_guard, motion_sources
from slim.simulation.audit import classify_contact_part
from tools.tip_study.core import BARE_GUARD_SCREW_SPEC, GUARD_SCREW_IDS, PLATE_GUARD_SCREW_SPEC
from tools.working_hand import core
from tools.working_hand.__main__ import main

CUP, SCREW, LOOM = "plate_index_dip_cup", "palm_guard_1_screw", "loom_index_dip"


# ---- a stand-in pair in the real export format ---------------------------------
def _glb(names):
    tree = json.dumps({"nodes": [{"name": n, "mesh": i} for i, n in enumerate(names)]}).encode()
    tree += b" " * (-len(tree) % 4)
    return b"glTF" + struct.pack("<II", 2, 20 + len(tree)) + struct.pack("<I", len(tree)) + b"JSON" + tree


def _row(name, link, pose, process="print", material="PETG", group="palm", mode="rigid", **meta):
    # Wires have another shape at each pose, everything else does not.
    raw = f"{name} {pose if mode == 'posed_world' else ''} {meta.get('sku', '')}".encode()
    return dict(name=name, link=link, body=link, group=group, kind=group, process=process, material=material, color="#111111",
                pose_mode=mode, meta=meta, solids=1, quantity=1, sku=meta.get("sku"), builder="stand-in", printable=process == "print",
                volume_mm3=10.0 + len(name), center_mm=[0.0, 1.0, 2.0], bounds_mm=[[0.0] * 3, [1.0] * 3], triangles=4,
                stl_volume_relative_error=0.0, stl=f"{'stl' if process == 'print' else 'reference'}/{name}.stl",
                stl_sha256=sha256(raw).hexdigest(), body_from_stl=np.eye(4).tolist(),
                world_from_stl=profile.frames(pose)[link].tolist(), raw=raw.decode())


def _screws(pose, spec):
    keep = {k: spec[k] for k in ("sku", "grip_mm", "replaces") if k in spec}
    return [_row(n, "palm", pose, "buy", "Steel", **keep) for n in GUARD_SCREW_IDS]


def _write(root, variant, pose, rows, **head):
    """A complete export directory with these rows."""
    for sub in ("stl", "reference"):
        (root / sub).mkdir(parents=True, exist_ok=True)
    rows = sorted(deepcopy(rows), key=lambda r: r["name"])
    for r in rows:
        (root / r["stl"]).write_text(r.pop("raw"))
    m = {**core._head(variant, pose), "versions": {"cadquery": "x"}, "step_readback": {"solids": len(rows)},
         "parts": rows, **head}
    (root / "assembly.glb").write_bytes(_glb([r["name"] for r in rows]))
    (root / "assembly.step").write_text("stand-in")
    _bom(root, rows)
    (root / "manifest.json").write_text(json.dumps(m))
    return SimpleNamespace(root=root, m=m)


def _save(export):
    (export.root / "manifest.json").write_text(json.dumps(export.m))


def _digest(export):
    return sha256((export.root / "manifest.json").read_bytes()).hexdigest()


@pytest.fixture(params=core.POSES)
def pair(request, tmp_path, monkeypatch):
    pose = request.param
    shared = [_row("palm_guard", "palm", pose), _row(LOOM, "index_pip", pose, "reference", "four loose insulated wires", mode="posed_world"),
              _row(core.THUMB_PAD, "thumb_ip", pose, "cast", "Polyurethane elastomer, nominal Shore A 40", "thumb")]
    cups = [_row(n, j, pose, mechanical_digits.CUP_PROCESS, mechanical_digits.CUP_MATERIAL, "mechanical", joint=j) for n, j in core.CUPS.items()]
    rows = SimpleNamespace(bare=[*shared, *_screws(pose, BARE_GUARD_SCREW_SPEC)], cups=cups,
                           cover=[_row("plate_index_dip_nail", "index_dip", pose, group="mechanical")])
    plate_rows = [*shared, *_screws(pose, PLATE_GUARD_SCREW_SPEC), *cups, *rows.cover]
    monkeypatch.setattr(core, "PART_IDS", {"mechanism": core.part_ids(rows.bare), "mechanical": core.part_ids(plate_rows)})
    out = SimpleNamespace(pose=pose, rows=rows, tmp=tmp_path)
    out.bare = _write(tmp_path / "bare", "mechanism", pose, rows.bare)
    out.plate = _write(tmp_path / "plate", "mechanical", pose, plate_rows, sources_sha256=motion_sources.table())
    out.load = lambda pose=pose: core.load_parents(out.bare.root, _digest(out.bare), out.plate.root, _digest(out.plate), pose)
    return out


@pytest.fixture
def hand(pair):
    """The working hand of that pair, with its proof files."""
    out = _write(pair.tmp / "hand", core.VARIANT, pair.pose, [*pair.rows.bare, *pair.rows.cups], motion=core.MOTION)
    out.parents, out.pair = pair.load(), pair
    out.row = lambda name: next(r for r in out.m["parts"] if r["name"] == name)

    def prove():
        _save(out)
        _bom(out.root, out.m["parts"])
        (out.root / "assembly.glb").write_bytes(_glb([r["name"] for r in out.m["parts"]]))
        return core.prove(out.root, out.parents)

    out.prove = prove
    return out


def refused(why):
    return pytest.raises(core.ProofError, match=why)


# ---- parents -----------------------------------------------------------------
MOTION_FILES = {"motion_inventory.json", "motion_allowlist.json"}         # the audit in motion.py writes these two


def _stored_hashes(folder):
    """What this folder may not hold: a JSON file besides the motion audit's own two, or a file hash in its code."""
    known = {v[1] for v in core.PART_IDS.values()}
    other = {str(f.relative_to(folder)) for f in folder.rglob("*.json")} - MOTION_FILES
    code = {n: set(core.re.findall(r"[0-9a-fA-F]{64}", (folder / n).read_text())) - (known if n == "core.py" else set())
            for n in ("core.py", "__main__.py", "motion.py")}
    return sorted(other) + [n for n, found in code.items() if found]


def test_no_export_hash_is_stored():
    """Only part names and links are fixed here. Every file hash comes from the caller's parents.

    The motion audit names its one export, but only in its two result files."""
    assert {k: v[0] for k, v in core.PART_IDS.items()} == {"mechanism": 412, "mechanical": 443}
    folder = core.Path(core.__file__).parent
    assert set(core.re.findall(r"[0-9a-f]{64}", (folder / "core.py").read_text())) == {v[1] for v in core.PART_IDS.values()}
    assert _stored_hashes(folder) == []


@pytest.mark.parametrize("name, text, found", [
    ("motion_inventory.json", "{}", []), ("motion_allowlist.json", "{}", []),
    ("manifest.json", "{}", ["manifest.json"]), ("motion_inventory_old.json", "{}", ["motion_inventory_old.json"]),
    ("old/motion_inventory.json", "{}", ["old/motion_inventory.json"]),
    *((n, f"PARENT = '{'0a' * 32}'", [n]) for n in ("core.py", "__main__.py", "motion.py"))])
def test_a_stored_export_hash_or_other_json_is_found(tmp_path, name, text, found):
    for n in ("core.py", "__main__.py", "motion.py"):
        (tmp_path / n).write_text((core.Path(core.__file__).parent / n).read_text())
    (tmp_path / name).parent.mkdir(exist_ok=True)
    with (tmp_path / name).open("a") as f:
        f.write(text)
    assert _stored_hashes(tmp_path) == found


def test_a_matched_pair_is_accepted(pair):
    parents = pair.load()
    assert set(parents.expected) == {*(r["name"] for r in pair.rows.bare), *core.CUPS}
    assert parents.expected[SCREW]["sku"] == "ISO 14581 M2x6"
    from slim.wiring.simulate import stamp
    assert parents.wire_stamp == stamp()


def test_a_wrong_or_partial_digest_is_refused(pair):
    good = _digest(pair.bare), _digest(pair.plate)
    for a, b, why in ((good[1], good[1], "bare parent: manifest.json does not"), (good[0], good[0], "Plate parent: manifest.json does not"),
                      (good[0][:16], good[1], "full SHA-256"), (good[0], "", "full SHA-256"), (good[0].upper(), good[1], "SHA-256")):
        with refused(why):
            core.load_parents(pair.bare.root, a, pair.plate.root, b, pair.pose)


def test_the_parents_cannot_change_places(pair):
    with refused("variant is not"):
        core.load_parents(pair.plate.root, _digest(pair.plate), pair.bare.root, _digest(pair.bare), pair.pose)


def test_another_pose_is_refused(pair):
    other = next(p for p in core.POSES if p != pair.pose)
    with refused("pose is not"):
        pair.load(other)
    with refused("not one of"):
        pair.load("fist")


def test_parents_at_two_poses_are_refused(pair, tmp_path):
    other = next(p for p in core.POSES if p != pair.pose)
    rows = [_row(r["name"], r["link"], other, r["process"], r["material"], r["group"], r["pose_mode"], **r["meta"]) for r in pair.rows.bare]
    pair.bare = _write(tmp_path / "other", "mechanism", other, rows)
    with refused("bare parent: pose is not"):
        pair.load()


@pytest.mark.parametrize("which, key, value", [
    ("bare", "diagnostic", True), ("bare", "errors", ["x"]), ("bare", "skeleton_sha256", "0" * 64), ("plate", "skeleton_sha256", "0" * 64),
    ("bare", "module", "drives"), ("plate", "modules", ["drives"]), ("bare", "joint_limits_degrees", {}), ("plate", "world_from_body", {}),
    ("bare", "step", None), ("bare", "step_readback", {"solids": 1}), ("plate", "variant", "mechanism"), ("bare", "profile_schema", "v0")])
def test_an_incomplete_or_stale_parent_is_refused(pair, which, key, value):
    export = getattr(pair, which)
    export.m[key] = value
    _save(export)
    with refused("parent: "):
        pair.load()


def test_parents_from_other_sources_are_refused(pair):
    """One edited builder, wire shape or profile makes the pair stale."""
    for name in ("slim/wiring/shapes.npz", "slim/palm.py", "slim/architecture/profile.json"):
        table = motion_sources.table()
        assert name in table
        pair.plate.m["sources_sha256"] = {**table, name: "0" * 64}
        _save(pair.plate)
        with refused(f"source files differ.*{name}"):
            pair.load()
    for none in (None, {}):
        pair.plate.m["sources_sha256"] = none
        _save(pair.plate)
        with refused("does not name its source files"):
            pair.load()


def test_stale_wires_are_refused(pair, monkeypatch):
    from slim.wiring import shapes

    def stale():
        raise RuntimeError("Wire shapes are stale")
    monkeypatch.setattr(shapes, "world", stale)
    with refused("stale"):
        pair.load()


def test_a_changed_parent_file_is_refused(pair):
    for export, name in ((pair.bare, f"reference/{core.THUMB_PAD}.stl"), (pair.plate, f"reference/{CUP}.stl"),
                         (pair.bare, "bom.json"), (pair.bare, "bom.csv"), (pair.plate, "assembly.glb")):
        path = export.root / name
        raw = path.read_bytes()
        path.write_bytes(raw.replace(b"palm_guard", b"palm_gone1") if b"palm_guard" in raw else raw + b"x")
        with refused("parent: "):
            pair.load()
        path.write_bytes(raw)
    (pair.bare.root / "assembly.step").unlink()
    with refused("no STEP"):
        pair.load()


def test_a_bare_parent_of_another_build_is_refused(pair, tmp_path):
    """The bare export names no source files, so every shared part has to match the Plate export."""
    rows = deepcopy(pair.rows.bare)
    loom = next(r for r in rows if r["name"] == LOOM)
    loom["raw"] += "older wires"
    loom["stl_sha256"] = sha256(loom["raw"].encode()).hexdigest()
    pair.bare = _write(tmp_path / "older", "mechanism", pair.pose, rows)
    with refused(f"different bare parts: {LOOM}"):
        pair.load()


def test_a_missing_or_renamed_parent_part_is_refused(pair, tmp_path):
    for i, change in enumerate(("drop", "rename", "move")):
        rows = deepcopy(pair.rows.bare)
        if change == "drop":
            rows.pop(0)
        else:
            rows[0]["name" if change == "rename" else "link"] = "palm_guard_b" if change == "rename" else "thumb_ip"
            rows[0]["stl"] = f"stl/{rows[0]['name']}.stl"
            rows[0]["world_from_stl"] = profile.frames(pair.pose)[rows[0]["link"]].tolist()
        pair.bare = _write(tmp_path / f"part{i}", "mechanism", pair.pose, rows)
        with refused("known parts and links"):
            pair.load()


def test_plate_screws_in_the_bare_parent_are_refused(pair, tmp_path):
    rows = [*(r for r in pair.rows.bare if r["name"] not in GUARD_SCREW_IDS), *_screws(pair.pose, PLATE_GUARD_SCREW_SPEC)]
    pair.bare = _write(tmp_path / "long", "mechanism", pair.pose, rows)
    with refused(f"{SCREW}: not the bare"):
        pair.load()


@pytest.mark.parametrize("process, material", [("print", "TPU 95A, soft warm white"), ("print", mechanical_digits.CUP_MATERIAL),
                                              ("cast", "TPU 95A, soft warm white"), ("cast", "Cast elastomer, nominal Shore A 60, soft warm white")])
def test_a_cup_of_another_material_is_refused(pair, process, material):
    """Also every Plate export from before the cups were declared as cast."""
    row = next(r for r in pair.plate.m["parts"] if r["name"] == CUP)
    row.update(process=process, material=material)
    _save(pair.plate)
    _bom(pair.plate.root, pair.plate.m["parts"])
    with refused(f"{CUP}: is {process}"):
        pair.load()


# ---- the written hand ----------------------------------------------------------
def test_proof_names_parents_contacts_and_open_motion(hand):
    proof = hand.prove()
    assert proof["proof"]["identical_to_bare"] == len(hand.pair.rows.bare) and proof["proof"]["identical_to_plate"] == 4
    assert proof["parents"]["bare_manifest_sha256"] == _digest(hand.pair.bare)
    assert proof["parents"]["plate_manifest_sha256"] == _digest(hand.pair.plate)
    assert set(proof["contacts"]) == {*core.CUPS, core.THUMB_PAD}
    assert all(c["process"] == "cast" and "elastomer" in c["material"] for c in proof["contacts"].values())
    assert proof["motion"]["inherits_motion_pins"] is False


@pytest.mark.parametrize("name", [*core.CUPS, core.THUMB_PAD, SCREW, LOOM])
def test_a_missing_part_is_refused(hand, name):
    hand.m["parts"].remove(hand.row(name))
    with refused(f"missing: {name}"):
        hand.prove()


def test_nails_panels_and_repeats_are_refused(hand):
    for extra in ("plate_index_dip_nail", "palm_guard"):
        row = dict(hand.row("palm_guard"), name=extra, stl=f"stl/{extra}.stl")
        (hand.root / row["stl"]).write_bytes((hand.root / "stl/palm_guard.stl").read_bytes())
        hand.m["parts"].append(row)
        hand.m["step_readback"]["solids"] += 1
        with refused("repeated" if extra == "palm_guard" else f"not allowed: {extra}"):
            hand.prove()
        hand.m["parts"].pop()
        hand.m["step_readback"]["solids"] -= 1


def test_swapped_cups_are_refused(hand):
    """Right names, right files on disk, each other's shape."""
    a, b = hand.row(CUP), hand.row("plate_ring_dip_cup")
    raw = [(hand.root / r["stl"]).read_bytes() for r in (a, b)]
    for r, data in ((a, raw[1]), (b, raw[0])):
        (hand.root / r["stl"]).write_bytes(data)
        r["stl_sha256"] = sha256(data).hexdigest()
    with refused(f"{CUP}: stl_sha256 differ"):
        hand.prove()


def test_the_longer_plate_screw_is_refused(hand):
    row = next(deepcopy(r) for r in hand.pair.plate.m["parts"] if r["name"] == SCREW)
    (hand.root / row["stl"]).write_bytes((hand.pair.plate.root / row["stl"]).read_bytes())
    hand.m["parts"][hand.m["parts"].index(hand.row(SCREW))] = row
    with refused(f"{SCREW}: .*sku"):
        hand.prove()


@pytest.mark.parametrize("key, value", [
    ("material", "TPU 95A, soft warm white"), ("process", "print"), ("link", "ring_dip"), ("meta", {}), ("quantity", 2), ("color", "#222222"),
    ("volume_mm3", 10.5), ("center_mm", [0.0, 1.0, 2.1]), ("sku", "X"), ("pose_mode", "posed_world"), ("printable", True)])
def test_altered_data_is_refused(hand, key, value):
    hand.row(CUP)[key] = value
    with refused(f"{CUP}: .*{key}"):
        hand.prove()


def test_a_changed_mesh_file_or_placement_is_refused(hand):
    path = hand.root / f"reference/{core.THUMB_PAD}.stl"
    raw = path.read_bytes()
    path.write_bytes(raw + b"x")
    with refused(f"{core.THUMB_PAD}: mesh file differs"):
        hand.prove()
    path.write_bytes(raw)
    hand.row(core.THUMB_PAD)["world_from_stl"][0][3] += 0.01
    with refused("not on its link frame"):
        hand.prove()


@pytest.mark.parametrize("key, value, why", [
    ("variant", "mechanism", "variant is not"), ("variant", "mechanical", "variant is not"), ("diagnostic", True, "diagnostic is not"),
    ("errors", ["x"], "errors is not"), ("skeleton_sha256", "0", "skeleton_sha256 is not"), ("step", None, "step is not"),
    ("step_readback", {"solids": 6}, "no STEP"), ("sources_sha256", {"a": "b"}, "Plate source table"), ("pose", "fist", "pose is not"),
    ("versions", {"cadquery": "y"}, "package versions"), ("motion", {**core.MOTION, "plate_curl_gap_mm": 0.55}, "motion policy"),
    ("motion", {**core.MOTION, "audited": True}, "motion policy"), ("motion", None, "motion policy")])
def test_a_wrong_header_is_refused(hand, key, value, why):
    hand.m[key] = value
    with refused(why):
        hand.prove()


def test_a_source_edit_during_the_build_is_refused(hand, monkeypatch):
    monkeypatch.setattr(motion_sources, "changed", lambda recorded: ["slim/palm.py"])
    with refused("source files differ.*slim/palm.py"):
        hand.prove()


def test_verify_covers_every_file(hand):
    proof = hand.prove()
    core._write_delta(hand.root / "bom_delta.csv", {r["name"]: r for r in hand.m["parts"]})
    with (hand.root / "bom_delta.csv").open() as stream:
        assert [(r["change"], r["name"], r["quantity"], r["process"]) for r in csv.DictReader(stream)] == [("add", n, "1", "cast") for n in core.CUPS]
    (hand.root / "working_hand.json").write_text(json.dumps(proof))
    (hand.root / "SHA256SUMS").write_text(core._sums(hand.root))
    assert core.verify(hand.root, hand.parents) == proof
    args = [f"--{k}={v}" for k, e in (("bare", hand.pair.bare), ("plate", hand.pair.plate)) for k, v in ((k, e.root), (f"{k}-sha256", _digest(e)))]
    main(["verify", str(hand.root), f"--pose={hand.pair.pose}", *args])
    with pytest.raises(SystemExit) as stop:
        main(["verify", str(hand.root), f"--pose={hand.pair.pose}", *args[:-1], f"--plate-sha256={'0' * 64}"])
    assert stop.value.code == 1
    (hand.root / "assembly.step").write_text("changed")
    with refused("SHA256SUMS"):
        core.verify(hand.root, hand.parents)


# ---- pose, motion and composition ----------------------------------------------
def test_the_plate_curl_rule_applies(monkeypatch):
    assert core.MOTION["plate_curl_gap_mm"] >= 2.2 and not core.MOTION["audited"]
    for pose in core.POSES:
        core.check_pose(pose)
    monkeypatch.setattr(motion_guard, "PLATE_CURL_GAP", 60.0)
    with refused("Plate cover needs"):
        core.check_pose("neutral")


def test_motion_guard_refuses_this_hand(monkeypatch, tmp_path):
    """Even with a current Plate pin, neither the name nor the missing source table gets through."""
    pytest.importorskip("fcl")
    monkeypatch.setattr(motion_guard, "pinned", lambda: {"mesh_allowance_mm": {}, "parts": {}, "sources_sha256": {"a": "b"}})
    for variant, why in ((core.VARIANT, "variant"), ("mechanical", "source files")):
        (tmp_path / "manifest.json").write_text(json.dumps({**core._head(core.VARIANT, "neutral"), "parts": [], "variant": variant}))
        with pytest.raises(motion_guard.SceneError, match=why):
            motion_guard.Guard(tmp_path)


def test_subsets_and_other_variants_are_refused():
    assert core._Assembly.selection() == core.MODULES
    for bad in ((core.VARIANT, ["drives"]), ("mechanical", None), ("mechanism", None)):
        with pytest.raises(ValueError):
            core._Assembly.selection(*bad)


def test_an_occupied_directory_is_refused(tmp_path):
    (tmp_path / "keep.txt").write_text("mine")
    with refused("empty"):
        core.build(tmp_path, None)
    assert (tmp_path / "keep.txt").read_text() == "mine"


# ---- the four real cups ------------------------------------------------------
def _solid(shape):
    mesh = _triangles(shape.copy(mesh=False), 0.01, 0.1)
    solid = manifold3d.Manifold(manifold3d.Mesh64(vert_properties=np.asarray(mesh.vertices, float),
                                                  tri_verts=np.asarray(mesh.faces, np.uint64)))
    assert solid.status() == manifold3d.Error.NoError and solid.volume() > 0
    return solid


@pytest.fixture(scope="module")
def cups():
    return core.cups()


def test_live_cups_are_cast_and_told_apart(cups):
    from handcad.assembly import Component

    assert Counter((p.process, p.material) for p in cups) == {(mechanical_digits.CUP_PROCESS, mechanical_digits.CUP_MATERIAL): 4}
    assert all(classify_contact_part(p.name, p.material) == "soft_elastomer_pad" and "bed" not in p.meta for p in cups)
    want = {p.name: dict(link=p.link, group=p.group, process=p.process, material=p.material, color=p.color, meta=p.meta,
                         pose_mode="rigid", volume_mm3=float(p.shape.Volume(1e-6))) for p in cups}
    fitted = [Component(p, False) for p in cups]
    assert not core.check_parts(fitted, want)
    assert "missing" in core.check_parts(fitted[1:], want)[0]
    a, b, *rest = fitted                                # the right names on each other's shapes
    swapped = [Component(replace(a.part, shape=b.part.shape), False), Component(replace(b.part, shape=a.part.shape), False)]
    assert len(core.check_parts([*swapped, *rest], want)) == 2
    old = Component(replace(a.part, material="TPU 95A, soft warm white", process="print"), False)
    assert "process, material" in core.check_parts([old, b, *rest], want)[0]


def test_live_cups_sit_on_their_own_core(cups):
    """No overlap with the printed core, a gap inside the 0.15 slip, and a bead that holds against a straight pull."""
    for part, digit in zip(cups, profile.FINGERS):
        cup = _solid(place(part.shape, np.linalg.inv(profile.drive_frame(part.link))))
        hard = _solid(links._tip(profile.lengths(digit)[2]))
        assert (cup ^ hard).volume() < 0.01, digit
        assert 0.0 < cup.min_gap(hard, 1.0) <= 0.15, digit
        assert (cup.translate((0, 0.7, 0)) ^ hard).volume() > 1.0, f"{digit}: nothing holds the cup"
        assert (cup.translate((0, 14.0, 0)) ^ hard).volume() < 0.01, f"{digit}: the cup does not come off"
