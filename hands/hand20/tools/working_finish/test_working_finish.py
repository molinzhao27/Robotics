"""Tests of the relieved little cup. The first half needs no export. The rest needs

    HAND20_WORKING_EXPORT=STOCK416 HAND20_FINISHED_EXPORT=OUT python -m pytest -q tools/working_finish
"""
from copy import deepcopy
import json
import os
from pathlib import Path
import shutil

import cadquery as cq
import numpy as np
import pytest

from handcad.core import place
from handcad.export_mesh import write_glb, write_stl
from handcad.export_step import write_step
from slim import profile as P
from slim.architecture import motion_guard as G
from tools.working_finish import core, cup, glb_bytes, motion, step_text

STOCK, OUT = (os.environ.get(k) for k in ("HAND20_WORKING_EXPORT", "HAND20_FINISHED_EXPORT"))
live = pytest.mark.skipif(not STOCK, reason="needs the stock 416 export")
finished = pytest.mark.skipif(not (STOCK and OUT), reason="needs the stock and the finished export")
TITLE = "toy", "toy_finished"


# ---- a toy assembly of three blocks -------------------------------------------------
def _rows(shapes, root):
    rows = []
    for name, s in shapes.items():
        row = dict(name=name, color="#E6E5E0", solids=1, volume_mm3=s.Volume(), center_mm=list(s.Center().toTuple()),
                   stl=f"{name}.stl", world_from_stl=np.eye(4).tolist())
        rows.append(row | write_stl(root / row["stl"], s, s.Volume(), False, np.eye(4)))
    return rows


@pytest.fixture(scope="module")
def toy(tmp_path_factory):
    root = tmp_path_factory.mktemp("toy")
    box = lambda x, h: cq.Workplane(origin=(x, 0, 0)).box(4, 4, h).val()      # noqa: E731
    stock = {"a": box(0, 4), "b": box(10, 4), "c": box(20, 4)}
    new = {"b_relief": cq.Workplane(origin=(10, 0, 0)).box(4, 4, 4).faces(">Z").hole(1).val()}
    out = {}
    for label, shapes, title in (("stock", stock, "toy"), ("new", new, "one")):
        made, rows = cq.Assembly(name=title), _rows(shapes, root)
        for r in rows:
            made.add(shapes[r["name"]], name=r["name"], color=cq.Color(r["color"]))
        write_step(root / f"{label}.step", made, rows)
        write_glb(root / f"{label}.glb", rows)
        out[label] = (root / f"{label}.step").read_bytes(), (root / f"{label}.glb").read_bytes(), rows
    return root, out


def test_step_swap_changes_one_part_only(toy):
    root, t = toy
    raw = step_text.replace(t["stock"][0], "b", "b_relief", t["new"][0], "b_relief", TITLE)
    report = step_text.untouched(t["stock"][0], raw, "b", "b_relief", TITLE)
    assert report["entities_renamed"] == 3 and report["entities_added"] > report["entities_removed"]
    (root / "swapped.step").write_bytes(raw)
    a, _, c = t["stock"][2]
    write_step(root / "swapped.step", core._OnDisk(), [a, t["new"][2][0], c])       # reads back in the kernel
    assert abs(cup.load(step_text.single(raw, "b_relief")).Volume() - t["new"][2][0]["volume_mm3"]) < 1e-6
    assert (root / "swapped.step").read_bytes() == raw


@pytest.mark.parametrize("change, why", [
    (lambda raw: raw.replace(b"PRODUCT('a','a'", b"PRODUCT('a','x'"), "outside the part changed"),
    (lambda raw: raw.replace(b"Open CASCADE STEP", b"Other STEP", 1), "header"),
    (lambda raw: raw.replace(b"ENDSEC;\nEND", b"#999999 = DIRECTION('',(0.,0.,1.));\nENDSEC;\nEND"), "added or lost")])
def test_any_other_step_change_is_found(toy, change, why):
    stock = toy[1]["stock"][0]
    raw = change(step_text.replace(stock, "b", "b_relief", toy[1]["new"][0], "b_relief", TITLE))
    with pytest.raises(step_text.StepError, match=why):
        step_text.untouched(stock, raw, "b", "b_relief", TITLE)


def test_a_moved_point_of_another_part_is_found(toy):
    stock = toy[1]["stock"][0]
    raw = step_text.replace(stock, "b", "b_relief", toy[1]["new"][0], "b_relief", TITLE)
    _, ents, _ = step_text.entities(raw)
    n = next(n for n in sorted(step_text.part(ents, "c")["geometry"]) if b" = CARTESIAN_POINT('',(" in ents[n])
    bad = raw.replace(ents[n], ents[n].replace(b"(", b"(0.5", 2).replace(b"(0.5'", b"('"), 1)
    assert bad != raw
    with pytest.raises(step_text.StepError):
        step_text.untouched(stock, bad, "b", "b_relief", TITLE)


def test_glb_swap_changes_one_mesh_only(toy):
    stock, new = toy[1]["stock"][1], toy[1]["new"][1]
    raw = glb_bytes.replace(stock, "b", "b_relief", new)
    assert glb_bytes.untouched(stock, raw, "b", "b_relief") == {"meshes_identical": 2, "meshes_replaced": 1}
    assert glb_bytes.contents(raw)["b_relief"][3] == glb_bytes.contents(new)["b_relief"][3]
    tree, data = glb_bytes.read(raw)
    broken = bytearray(data)
    broken[4] ^= 1                                                                  # one bit in mesh a
    with pytest.raises(glb_bytes.GlbError, match="other parts changed: a"):
        glb_bytes.untouched(stock, glb_bytes._write(tree, bytes(broken)), "b", "b_relief")
    tree["nodes"][2]["matrix"] = [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]
    with pytest.raises(glb_bytes.GlbError, match="other parts changed: c"):
        glb_bytes.untouched(stock, glb_bytes._write(tree, data), "b", "b_relief")
    with pytest.raises(glb_bytes.GlbError, match="nodes differ"):
        glb_bytes.untouched(stock, stock, "b", "b_relief")


# ---- the verdict on made-up numbers. Nothing here is a measurement ----------------------
def _made_up():
    fine = {"stock": {"state": "clear"}, "relieved": {"state": "clear"}, "near_gap_change_mm": {"min": 0., "max": 1.}}
    r = {"arcs": {j: {"others": deepcopy(fine)} for j in P.JOINTS}, "paths": {f"p{i}": deepcopy(fine) for i in range(44)},
         "pinch": {f"m{i}": {"goal_change_mm": .001, "goal": {"relieved_mm": .15}} for i in range(8)},
         "mounted": {"x": {"stock_mm": .1, "relieved_mm": .1}}, "exempt_pairs": 0}
    r["arcs"]["little_dip"]["own"] = deepcopy(fine)
    return r


def _state(where, **states):
    return lambda r: where(r).update({k: {"state": v} for k, v in states.items()})


@pytest.mark.parametrize("change, why", [
    (_state(lambda r: r["paths"]["p3"], relieved="blocked"), "path p3: relieved is blocked"),
    (_state(lambda r: r["paths"]["p3"], relieved="blocked", stock="blocked"), "path p3"),
    (_state(lambda r: r["paths"]["p3"], relieved="unproven"), "unproven"),
    (_state(lambda r: r["arcs"]["little_dip"]["own"], relieved="blocked", stock="blocked"), "arc little_dip, own"),
    (_state(lambda r: r["arcs"]["ring_spread"]["others"], relieved="blocked"), "arc ring_spread, others"),
    (_state(lambda r: r["arcs"]["ring_spread"]["others"], stock="blocked", relieved="unproven"),
     "arc ring_spread, others"),
    (lambda r: r["paths"]["p1"]["near_gap_change_mm"].update(min=-.05), "a gap shrank"),
    (lambda r: r["arcs"].pop("thumb_ip"), "not all twenty"), (lambda r: r["paths"].pop("p0"), "not all twenty"),
    (lambda r: r.update(exempt_pairs=1), "exempt"), (lambda r: r["pinch"].pop("m1"), "eight little pinches"),
    (lambda r: r["pinch"]["m1"].update(goal_change_mm=.1), "no longer meets"),
    (lambda r: r["pinch"]["m1"]["goal"].update(relieved_mm=0.), "no longer meets"),
    (lambda r: r["mounted"]["x"].update(relieved_mm=.05), "closer to the cup")])
def test_every_kind_of_miss_is_an_error(change, why):
    r = _made_up()
    assert motion.errors(r) == []
    change(r)
    assert any(why in e for e in motion.errors(r))


def test_an_arc_the_stock_hand_cannot_do_either_is_named_not_failed():
    r = _made_up()
    _state(lambda r: r["arcs"]["ring_spread"]["others"], stock="blocked", relieved="blocked")(r)
    assert motion.errors(r) == [] and motion.blocked_on_stock(r) == ["arc ring_spread, others"]


# ---- the real cup --------------------------------------------------------------------------
def test_r120_l8_rejects_a_different_manifest(tmp_path):
    assert core.STOCK_SHA256 == "270d2c5e621987aa3de8211b20be5b6f5e727e3a252e9521e6b09a69179d7f2d"
    (tmp_path / "manifest.json").write_text('{"variant": "working", "pose": "neutral"}')
    with pytest.raises(core.FinishError, match="not the stock 416"):
        core.load_stock(tmp_path, None)


def test_service_path_detects_contact_between_clear_samples():
    import trimesh
    from tools.working_finish import fit
    probe = trimesh.creation.box([.10] * 3)
    obstacle = probe.copy().apply_translation([.7, 0., 0.])
    area = np.array([[-1., -1., -1.], [3., 1., 1.]])
    path = np.array([2., 0., 0.])
    for t in (0., .5, 1.):
        assert fit.sweep(probe.copy().apply_translation(t * path), {"stop": obstacle}, area,
                         offset=np.zeros(3))["clear"]
    for mode in ({"offset": path}, {"finish": probe.copy().apply_translation(path)}):
        result = fit.sweep(probe, {"stop": obstacle}, area, **mode)
        assert not result["clear"] and .30 <= result["at_fraction"] <= .40
    obstacle.apply_translation([0., .15, 0.])
    result = fit.sweep(probe, {"stop": obstacle}, area, offset=path)
    assert result["clear"] and 0. < result["lower_bound_mm"] <= .05
    assert result["sampled_min_mm"] == pytest.approx(.05)


def test_opening_catches_a_face_that_folds_only_midway():
    import trimesh
    from tools.working_finish import fit
    tri = [[0, 1, 2]]
    start = trimesh.Trimesh([[0., 0., 0.], [1., 0., 0.], [0., 1., 0.]], tri, process=False)
    end = trimesh.Trimesh([[0., 0., 0.], [-2., 0., 0.], [0., -.5, 0.]], tri, process=False)
    # Both ends point in +Z. The projected area changes sign between 1/3 and 2/3.
    assert fit.min_area_ratio(start, end) == pytest.approx(-.125)


@live
def test_matching_manifest_alone_is_not_a_parent(tmp_path):
    for name in ("manifest.json", "working_hand.json"):
        shutil.copyfile(Path(STOCK) / name, tmp_path / name)
    (tmp_path / "assembly.step").write_bytes(b"ISO-10303-21;\nEND-ISO-10303-21;\n")
    with pytest.raises(core.FinishError, match="assembly.step is not from the selected"):
        core.removed_mesh(tmp_path)


@pytest.fixture(scope="module")
def real():
    row = core._rows(core.read(Path(STOCK) / "manifest.json"))[cup.STOCK]
    return core.stock_cup(Path(STOCK), row), np.array(row["world_from_stl"])


@live
def test_unmatched_bead_face_is_refused(real, monkeypatch):
    stock, T = real
    new, _ = cup.cut(stock, T)
    pair = cup._same_faces

    def lose_bead_face(left, right):
        a, b = pair(left, right)
        bead = next(f for f in left if cup.md.BEAD[0] - .01 <= cup._box(f)[0, 1]
                    and cup._box(f)[1, 1] <= cup.md.BEAD[-1] + .01)
        return [*a, bead], b

    monkeypatch.setattr(cup, "_same_faces", lose_bead_face)
    with pytest.raises(cup.CupError, match="bead"):
        cup.check(stock, new, T)


@live
def test_a_smaller_relief_is_not_a2(real):
    stock, T = real
    tool = cup.cutter(9.35)
    new, _ = cup.cut(stock, T, tool)
    assert cup.check(stock, new, T, tool, recipe=False)["removed_mm3"] < cup.REMOVED
    with pytest.raises(cup.CupError, match="mm3 are gone"):
        cup.check(stock, new, T)
    with pytest.raises(cup.CupError, match="not candidate A2"):
        cup.check(stock, new, T, tool)


@live
def test_a_cut_into_the_bead_is_refused(real):
    stock, T = real
    tool = cup.cutter(13.3)
    new, _ = cup.cut(stock, T, tool)
    with pytest.raises(cup.CupError, match="bead"):
        cup.check(stock, new, T, tool, recipe=False)


@live
@pytest.mark.parametrize("kind, why", [("stock", "0.000 mm3 are gone"), ("lump", "neither the stock cup nor the cutter"),
                                       ("mirrored", "gone|outer size|neither")])
def test_a_cup_that_is_not_cut_or_has_more_material_is_refused(real, monkeypatch, kind, why):
    stock, T = real
    if kind == "stock":
        new = stock
    elif kind == "lump":                             # found by its faces, also where a volume check would not see it
        monkeypatch.setattr(cup, "VOLUME_FIT", 10.)
        tip = max((p.toTuple() for p in place(stock, np.linalg.inv(T)).tessellate(.05)[0]), key=lambda p: p[1])
        lump = cq.Workplane(origin=tip).box(.5, .3, .3).val()
        new = cup.cut(stock, T)[0].fuse(place(lump, T)).Solids()[0]
    else:
        new, _ = cup.cut(stock, T, cup.cutter().mirror("YZ"))
    with pytest.raises(cup.CupError, match=why):
        cup.check(stock, new, T)


# ---- the finished export ----------------------------------------------------------------------
@finished
def test_readers_of_the_other_hands_refuse_it():
    from tools.working_hand import core as stock_core, motion as stock_motion
    m = core.read(Path(OUT) / "manifest.json")
    assert m["variant"] == core.VARIANT and m["motion"]["audited"] is False and "sources_sha256" not in m
    assert stock_motion.identity_errors(m)
    for reader in (stock_motion.Hand, G.Guard):
        with pytest.raises(G.SceneError):
            reader(OUT)
    assert m["variant"] != stock_core.VARIANT


class _Stub:
    sha256, wire_stamp = {"bare": "", "plate": ""}, ""


@finished
@pytest.mark.parametrize("change, why", [
    ("relabel", "stock mesh under a new name"), ("row", "other manifest rows changed: palm_frame"),
    ("mesh", "palm_frame: mesh differs"), ("variant", "own labels"), ("material", "changed link, placement, material"),
    ("lost", "differ by more than the little cup"), ("bom", "bom.csv does not follow")])
def test_a_changed_export_is_refused(tmp_path, monkeypatch, change, why):
    monkeypatch.setattr(core, "load_stock", lambda root, parents: core.read(Path(root) / "manifest.json"))
    root = tmp_path / "out"
    shutil.copytree(OUT, root, copy_function=os.link)                                # links, broken below before a write
    m = core.read(root / "manifest.json")
    rows = core._rows(m)
    if change == "relabel":
        rows[cup.RELIEVED]["stl_sha256"] = core._rows(core.read(Path(STOCK) / "manifest.json"))[cup.STOCK]["stl_sha256"]
    elif change == "row":
        rows["palm_frame"]["volume_mm3"] += 1
    elif change == "variant":
        m["variant"] = "working"
    elif change == "material":
        rows[cup.RELIEVED]["material"] = "TPU 95A"
    elif change == "lost":
        m["parts"].remove(rows["palm_frame"])
    else:
        path = root / (rows["palm_frame"]["stl"] if change == "mesh" else "bom.csv")
        raw = path.read_bytes()
        path.unlink()
        path.write_bytes(raw[:-1] + b"\1")
    (root / "manifest.json").unlink()
    (root / "manifest.json").write_text(json.dumps(m))
    with pytest.raises(core.FinishError, match=why):
        core.prove(root, Path(STOCK), _Stub)


@finished
def test_a_cup_that_grew_is_caught_by_the_motion_check():
    s = motion.Changed("416", Path(STOCK), Path(OUT))
    a, b = ([P.pose({"little_dip": v})[j] for j in P.JOINTS] for v in s.g.J["little_dip"].limits)
    own = s.hinge["little_dip"]
    kinds = ["loom_hinge" if x.loom or y.loom else "hinge" for x, y in own]
    good, change = s.leg(a, b, own, kinds)
    assert good["relieved"]["state"] == "clear" and change[0] >= -motion.NOISE and change[1] > 1.
    t = s.new.tris.reshape(-1, 3)
    T = P.frames()["little_dip"]
    s.new = s.g._rigid(G._Body(s.old.key, ["grown"], (t - .8 * T[:3, 1]).reshape(-1, 3, 3), np.zeros(len(t) // 3, int)))
    bad, change = s.leg(a, b, own, kinds)                                             # 0.8 mm towards the motor
    assert bad["relieved"]["state"] == "blocked" and change[0] < -motion.NOISE


@finished
def test_the_two_motion_results_belong_to_this_export(tmp_path):
    assert core.motion_proofs(Path(OUT)) == {h: {"arcs": 20, "paths": 44, "changed_pairs": 109} for h in ("416", "443")}
    (tmp_path / "proof").mkdir()
    for n in ("manifest.json", "finish.json", *motion.PROOFS.values()):
        shutil.copy(Path(OUT) / n, tmp_path / n)
    r = core.read(tmp_path / motion.PROOFS["443"])
    r["paths"]["rest>fist"]["relieved"]["state"] = "blocked"                          # still says passed
    (tmp_path / motion.PROOFS["443"]).write_text(json.dumps(r))
    with pytest.raises(core.FinishError, match="relieved is blocked"):
        core.motion_proofs(tmp_path)
    with (tmp_path / "manifest.json").open("a") as f:
        f.write("\n")
    with pytest.raises(core.FinishError, match="another export"):
        core.motion_proofs(tmp_path)


@finished
def test_native_holds_if_endpoint_permissions_or_hinges_are_changed(tmp_path, monkeypatch):
    source = motion._native("416")
    path = tmp_path / "motion_allowlist.json"
    monkeypatch.setattr(motion.stock_motion, "ALLOWLIST", path)
    for field, wrong in (("meets", [None, "little"]), ("method_sha256", "0" * 64),
                         ("waypoints_sha256", "1" * 64), ("verdict", "unproven")):
        changed = deepcopy(source)
        changed["moves"]["rest>fist"][field] = wrong
        path.write_text(json.dumps(changed))
        with pytest.raises(core.FinishError, match="native path"):
            motion._native("416")
    changed = deepcopy(source)
    changed["hinges"]["little_dip"]["state"] = "blocked"
    path.write_text(json.dumps(changed))
    with pytest.raises(core.FinishError, match="hinge audit"):
        motion._native("416")


@finished
def test_motion_count_cannot_hide_an_unrelated_program():
    r = core.read(Path(OUT) / motion.PROOFS["416"])
    for key, value in (("stock_list_method_sha256", "0" * 64), ("stock_list_sha256", "0" * 64),
                       ("stock_inventory_sha256", "0" * 64), ("program_files_sha256", {}),
                       ("wire_stamp", "0" * 16), ("changed_pairs", 108)):
        with pytest.raises(core.FinishError, match="native audit or cup coverage"):
            motion.check_provenance("416", {**r, key: value})
    broken = deepcopy(r)
    broken["paths"]["rest>fist"]["relieved"]["samples"] = 0
    with pytest.raises(core.FinishError, match="sweep of each leg"):
        motion.check_provenance("416", broken)
    broken = deepcopy(r)
    next(iter(broken["pinch"].values()))["waypoints"].pop()
    with pytest.raises(core.FinishError, match="little contact record"):
        motion.check_provenance("416", broken)
    r["paths"]["unrelated"] = r["paths"].pop("rest>fist")
    with pytest.raises(core.FinishError, match="native audit or cup coverage"):
        motion.check_provenance("416", r)
