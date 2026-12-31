"""Part files from real strict exports of small stand-in hands."""

import json
import shutil
import sys
from dataclasses import replace
from types import SimpleNamespace

import cadquery as cq
import numpy as np
import pytest

import build
from handcad import assembly, skeleton
from handcad.core import Part, place
from handcad.export import export
from slim import profile as slim
from slim.export import export as slim_export
from tools.part_steps import cad
from tools.part_steps.__main__ import main
from tools.part_steps.core import generate


def bracket():
    """A plate with one hole off both axes, so a wrong turn cannot hide."""
    plate = cq.Workplane().box(9, 12, 3).faces(">Z").workplane()
    return plate.center(2, 3).hole(2.2).val().translate((1, 2, 3))


def item(name, group, link="palm", process="print", shape=None, **meta):
    world = place(shape or bracket(), skeleton.frames()[link])
    return Part(name, link, world, "PETG", process, "#8855FF", group, meta)


def hand():
    parts = {m: [item(f"{m}_core", g)] for m, g in assembly.GROUPS.items() if m != "drives"}
    parts["thumb"] += [item("thumb_twin", "thumb", "thumb_ip", "machine", thread="M2"),
                       item("thumb_twin_b", "thumb", "thumb_mcp", "machine", thread="M2")]
    parts["electronics"] += [item("wire", "electronics", process="reference"),
                             item("board", "electronics", process="buy")]
    parts["organic"][0] = replace(parts["organic"][0], process="cast")
    parts["drives"] = [
        Part(f"drive_{j.name}_stator", j.parent,
             place(cq.Solid.makeBox(1, 2, 3), skeleton.drive_frame(j.name)),
             "steel", "buy", "#CCCCCC", "drive", {"joint": j.name})
        for j in skeleton.joints()
    ]
    return parts


def install(patch, parts):
    for module, items in parts.items():
        patch.setitem(sys.modules, f"handcad.{module}",
                      SimpleNamespace(build=lambda items=items: items))


@pytest.fixture(scope="module")
def released(tmp_path_factory):
    out = tmp_path_factory.mktemp("export")
    with pytest.MonkeyPatch.context() as patch:
        install(patch, hand())
        build.main(["--variant", "all", "--final", "--out", str(out)])
        yield out


def test_every_variant_is_written_once(released, tmp_path):
    args = ["--profile", "baseline", "--export", str(released), "--out", str(tmp_path)]
    main([*args, "--variant", "all", "--label", "fabrication"])
    files = {p.relative_to(tmp_path / "baseline").as_posix() for p in tmp_path.rglob("*.step")}
    mechanism = {"fingers_core", "thumb_core", "thumb_twin", "thumb_twin_b", "palm_core",
                 "transmission_core", "electronics_core"}
    assert files == {f"mechanism/{n}.step" for n in mechanism} | {
        f"{s}/{s}_core.step" for s in assembly.SKINS}
    data = json.loads((tmp_path / "baseline/mechanism/manifest.json").read_text())
    assert data["complete"] and data["label"] == "fabrication" and data["shared_parts"] == {}
    assert data["excluded"]["reference"]["names"] == ["wire"]
    assert len(data["excluded"]["buy"]["names"]) == 21
    rows = {r["name"]: r for r in data["parts"]}
    twin = rows["thumb_twin"]
    assert {"thread_not_modelled", "nominal_size_no_tolerances"} <= set(twin["flags"])
    assert rows["thumb_twin_b"]["same_shape_as"] == "thumb_twin"
    assert np.allclose(twin["bbox_link_mm"], [[-3.5, -4, 1.5], [5.5, 8, 4.5]], atol=1e-6)
    path = tmp_path / "baseline/mechanism" / twin["file"]
    assert "FABRICATION CANDIDATE" in path.read_text()[:400]
    assert "COLOUR_RGB('',0.5333" in path.read_text()
    world = cad.moved(cad.read_part(path, "thumb_twin"), twin["world_from_step"])
    assembled = cad.read_assembly(released / "mechanism/assembly.step")["thumb_twin"]
    cad.Measured(world).compare(cad.Measured(assembled))
    cover = json.loads((tmp_path / "baseline/organic/manifest.json").read_text())
    assert set(cover["shared_parts"]) == mechanism
    for link in cover["shared_parts"].values():
        assert (tmp_path / "baseline/organic" / link).is_file()
    assert "no_mould_or_draft" in cover["parts"][0]["flags"]


def test_rerun_replaces_only_untouched_output(released, tmp_path):
    generate("baseline", released, tmp_path)
    first = (tmp_path / "baseline/mechanism/thumb_twin.step").read_bytes()
    generate("baseline", released, tmp_path)
    edited = tmp_path / "baseline/mechanism/thumb_twin.step"
    assert edited.read_bytes() == first
    edited.write_bytes(first + b"\n")
    with pytest.raises(ValueError, match="was edited"):
        generate("baseline", released, tmp_path)
    edited.write_bytes(first)
    (tmp_path / "baseline/mechanism/notes.txt").write_text("keep")
    with pytest.raises(ValueError, match="another file"):
        generate("baseline", released, tmp_path)
    assert not list((tmp_path / "baseline").glob(".parts-*"))


@pytest.mark.parametrize(
    "change, message",
    [
        ({"diagnostic": True}, "diagnostic"),
        ({"errors": ["x"]}, "has errors"),
        ({"pose": "fist"}, "not neutral"),
        ({"joint_degrees": {"thumb_ip": 5.0}}, "not neutral"),
        ({"profile": "slim"}, "not a baseline export"),
        ({"variant": "organic"}, "not the mechanism"),
        ({"skeleton_sha256": "0"}, "stale skeleton"),
        ({"modules": ["thumb"]}, "use --partial"),
    ],
)
def test_wrong_exports_are_refused(released, tmp_path, change, message):
    folder = shutil.copytree(released / "mechanism", tmp_path / "x/mechanism")
    path = folder / "manifest.json"
    path.write_text(json.dumps({**json.loads(path.read_text()), **change}))
    with pytest.raises(ValueError, match=message):
        generate("baseline", tmp_path / "x", tmp_path / "out")
    assert not list(tmp_path.rglob("out/baseline/mechanism*"))


def test_mixed_files_are_refused(released, tmp_path):
    folder = shutil.copytree(released / "mechanism", tmp_path / "mechanism")
    (folder / "stl/thumb_core.stl").write_bytes((folder / "stl/palm_core.stl").read_bytes())
    path = folder / "manifest.json"
    data = json.loads(path.read_text())
    row = next(r for r in data["parts"] if r["name"] == "thumb_core")
    row["volume_mm3"] += 0.01
    path.write_text(json.dumps(data))
    with pytest.raises(ValueError, match="thumb_core: assembly.step, STL and manifest disagree"):
        generate("baseline", tmp_path, tmp_path / "out")


def test_changed_source_makes_an_export_stale(released, tmp_path, monkeypatch):
    core = item("palm_core", "palm")
    turned = replace(core, shape=core.shape.rotate((1, 2, 3), (1, 2, 4), 180))
    for new, message in (
        ([turned], "palm_core: volume_mm3 off by .* face_mm"),
        ([replace(core, material="PA12")], "palm_core: material changed"),
        ([core, item("palm_extra", "palm")], "parts changed: .*palm_extra"),
    ):
        install(monkeypatch, {"palm": new})
        with pytest.raises(ValueError, match=f"stale mechanism export.*{message}"):
            generate("baseline", released, tmp_path)
    assert not list(tmp_path.rglob("*.step"))


def test_partial_slim_export_stays_apart(tmp_path, monkeypatch):
    part = slim.Part("board_tray", "palm", bracket(), "PETG", "print", "#8855FF", "electronics")
    monkeypatch.setitem(sys.modules, "slim.electronics", SimpleNamespace(build=lambda: [part]))
    slim_export(tmp_path / "x", modules="electronics")
    with pytest.raises(ValueError, match="cannot be labelled fabrication"):
        generate("slim", tmp_path / "x", tmp_path, partial=True, label="fabrication")
    data, = generate("slim", tmp_path / "x", tmp_path, partial=True)
    assert not data["complete"] and data["modules"] == ["electronics"]
    assert (tmp_path / "slim/mechanism-partial/board_tray.step").is_file()
    assert not (tmp_path / "slim/mechanism").exists()
    # A posed export of the same part has valid files but the wrong placement rules.
    export(tmp_path / "y", modules="electronics", pose="fist")
    with pytest.raises(SystemExit) as stop:
        main(["--profile", "baseline", "--partial", "--export", str(tmp_path / "y"),
              "--out", str(tmp_path)])
    assert stop.value.code == 1


def test_compound_part_is_one_product(tmp_path):
    pair = cq.Compound.makeCompound([bracket(), bracket().translate((0, 30, 0))])
    nested = cq.Compound.makeCompound([pair])
    cad.write_part(tmp_path / "pair.step", nested, "pair", "#102030", "test")
    assert cad.Measured(cad.read_part(tmp_path / "pair.step", "pair")).solids == 2


def test_trimmed_bspline_loft_uses_surface_bounds(tmp_path, monkeypatch):
    # A curved loft cut flat at z=0 can overshoot BRepBndLib.AddOptimal via BSpline poles.
    loft = (
        cq.Workplane("XY")
        .ellipse(8, 5)
        .workplane(offset=6).ellipse(11, 7)
        .workplane(offset=6).ellipse(7, 4)
        .loft()
        .cut(cq.Workplane("XY").box(40, 40, 10).translate((0, 0, -4)))
        .val()
    )
    part = slim.Part("curved_skin", "palm", loft, "knit", "textile", "#F0F0EC", "electronics")
    monkeypatch.setitem(sys.modules, "slim.electronics", SimpleNamespace(build=lambda: [part]))
    slim_export(tmp_path / "exp", modules="electronics")
    data, = generate("slim", tmp_path / "exp", tmp_path / "out", partial=True)
    assert data["parts"][0]["name"] == "curved_skin"
    assert "no_flat_pattern" in data["parts"][0]["flags"]
