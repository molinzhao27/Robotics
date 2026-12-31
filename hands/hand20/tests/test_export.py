"""Round-trip real B-reps through every file format, with small isolated builders."""

import csv
import hashlib
import json
import sys
from types import SimpleNamespace

import cadquery as cq
import numpy as np
import pytest
import trimesh

from handcad import assembly, skeleton
from handcad.core import Part, place
from handcad.export import export


def sample(name="thumb_bracket", group="thumb", process="print", link="thumb_mcp"):
    blank = cq.Workplane().box(4, 7, 8).faces(">Z").workplane().hole(2.1).val()
    local = blank.translate((1, 2, 3))
    if process == "reference":
        local = cq.Compound.makeCompound([local, local.translate((0, 10, 0))])
    return Part(
        name,
        link,
        place(local, skeleton.frames()[link]),
        "nylon",
        process,
        "#8855FF",
        group,
        {"sku": "bracket", "source": "sample"},
    )


def builder(monkeypatch, module, parts):
    monkeypatch.setitem(sys.modules, f"handcad.{module}", SimpleNamespace(build=lambda: parts))


def test_round_trip_and_placement(tmp_path, monkeypatch):
    parts = [sample("thumb_ref", process="reference", link="thumb_ip"), sample()]
    builder(monkeypatch, "thumb", parts)
    out = tmp_path / "parts"
    export(out, modules="thumb", pose="pinch")
    data = json.loads((out / "manifest.json").read_text())
    assert data["errors"] == [] and not data["diagnostic"]
    assert data["step_readback"]["solids"] == 3
    assert [r["name"] for r in data["parts"]] == ["thumb_bracket", "thumb_ref"]
    row = data["parts"][0]
    assert row["stl"] == "stl/thumb_bracket.stl"
    assert data["parts"][1]["stl"] == "reference/thumb_ref.stl"
    mesh = trimesh.load_mesh(out / row["stl"])
    assert mesh.is_volume and np.allclose(mesh.extents, [4, 7, 8])
    mesh.apply_transform(row["world_from_stl"])
    expected = parts[1].posed("pinch").shape.Center().toTuple()
    assert np.allclose(mesh.center_mass, expected, atol=1e-4)
    assert np.allclose(mesh.bounds, row["bounds_mm"])
    assert np.allclose(row["body_from_stl"], np.eye(4))
    scene = trimesh.load_scene(out / data["glb"])
    matrix, geometry = scene.graph[row["name"]]
    visual = scene.geometry[geometry].apply_transform(matrix)
    x, y, z = expected
    assert np.allclose(visual.center_mass * 1000, [x, z, -y], atol=1e-4)
    assert json.loads((out / "bom.json").read_text())["by_sku"] == {"bracket": 1}
    assert len(list(csv.DictReader((out / "bom.csv").read_text().splitlines()))) == 2
    assert hashlib.sha256((out / row["stl"]).read_bytes()).hexdigest() == row["stl_sha256"]

    # Posing does not change printable geometry. Rebuilding removes obsolete files.
    builder(monkeypatch, "thumb", [parts[1]])
    neutral = export(out, modules=["thumb"])
    assert neutral["parts"][0]["stl_sha256"] == row["stl_sha256"]
    assert not (out / data["parts"][1]["stl"]).exists()


def test_strict_failure_preserves_output(tmp_path, monkeypatch):
    builder(monkeypatch, "thumb", [sample()])
    export(tmp_path, modules="thumb")
    previous = (tmp_path / "manifest.json").read_bytes()
    builder(monkeypatch, "palm", [])
    with pytest.raises(ValueError, match="palm"):
        export(tmp_path, modules=["thumb", "palm"])
    assert previous == (tmp_path / "manifest.json").read_bytes()
    report = export(tmp_path, modules=["thumb", "palm"], diagnostic=True)
    assert report["diagnostic"] and "palm" in report["errors"][0]
    (tmp_path / "user-file").write_text("preserve")
    with pytest.raises(ValueError, match="other files"):
        export(tmp_path, modules="thumb")


def test_builder_guards(tmp_path, monkeypatch):
    with pytest.raises(ValueError, match="unique modules"):
        assembly.collect("balanced", ["balanced", "organic"])
    builder(monkeypatch, "thumb", [sample(), sample()])
    with pytest.raises(ValueError, match="duplicate"):
        assembly.collect(modules="thumb")
    builder(monkeypatch, "drives", [sample("drive_stub", "drive", "buy")])
    with pytest.raises(ValueError, match="20 purchased drives"):
        export(tmp_path, modules="drives")
    with pytest.raises(ValueError, match="unknown link"):
        Part("bad", "unattached", cq.Solid.makeBox(1, 2, 3), "metal", "buy", "#000000", "drive")


def test_one_cover_and_shared_mechanism(monkeypatch):
    cache = {}
    builder(monkeypatch, "thumb", [sample()])
    for cover in assembly.SKINS:
        builder(monkeypatch, cover, [sample(cover, cover)])
        parts = assembly.collect(cover, ["thumb", cover], cache=cache)
        assert {p.group for p in parts} == {"thumb", cover}
        assert next(p for p in parts if p.group == "thumb") is cache["thumb"][0]
        assert set(cache) == {"thumb"}


def test_cli_four_standalone_exports(tmp_path, monkeypatch):
    import build

    box = cq.Solid.makeBox(1, 3, 2)
    for module, group in assembly.GROUPS.items():
        if module == "drives":
            parts = [
                Part(
                    f"drive_{j.name}_stator",
                    j.parent,
                    place(box, skeleton.drive_frame(j.name)),
                    "steel",
                    "buy",
                    "#CCDDFF",
                    group,
                    {"joint": j.name, "sku": "actuator"},
                )
                for j in skeleton.joints()
            ]
        else:
            parts = [
                Part(f"{module}_sample", "palm", box.copy(), "plastic", "print", "#FFFAFF", group)
            ]
        builder(monkeypatch, module, parts)
    build.main(["--variant", "all", "--out", str(tmp_path), "--final"])
    for variant in assembly.VARIANTS:
        root = tmp_path / variant
        manifest = json.loads((root / "manifest.json").read_text())
        names = {p["name"] for p in manifest["parts"]}
        assert len(names) == (25 if variant == "mechanism" else 26)
        assert {s for s in assembly.SKINS if f"{s}_sample" in names} == (
            set() if variant == "mechanism" else {variant}
        )
        assert json.loads((root / "bom.json").read_text())["by_sku"] == {"actuator": 20}
        assert all((root / p["stl"]).exists() for p in manifest["parts"])


def test_invalid_print_is_not_published(tmp_path, monkeypatch):
    from dataclasses import replace

    multi = replace(sample("split", process="reference"), process="print")
    builder(monkeypatch, "thumb", [sample(), multi])
    with pytest.raises(ValueError, match="split: expected one printable solid"):
        export(tmp_path, modules="thumb")
    assert not list(tmp_path.iterdir())
    data = export(tmp_path, modules="thumb", diagnostic=True)
    assert len(data["parts"]) == 1 and "split" in data["errors"][0]
    assert not (tmp_path / "stl/split.stl").exists()

    crossed = cq.Workplane().polyline([(0, 0), (1, 1), (1, 0), (0, 1)]).close().extrude(1)
    builder(monkeypatch, "thumb", [replace(sample(), shape=crossed)])
    with pytest.raises(ValueError, match="thumb_bracket: invalid CAD Wire: .*SelfIntersectingWire"):
        export(tmp_path, modules="thumb")


@pytest.mark.parametrize("variant", ["organic", "balanced"])
def test_deployed_cover_and_rigid_link_share_one_pose(tmp_path, monkeypatch, variant):
    import build

    link = "thumb_mcp"
    thumb = sample()
    builder(monkeypatch, "thumb", [thumb])
    calls = []

    def solve(pose="neutral"):
        calls.append(pose)
        # Change both the dimensions and position on a moving link. A static
        # palm attachment would hide an accidental second rigid transform.
        length = 8 if pose == "neutral" else 13
        box = cq.Solid.makeBox(2, length, 4)
        skin = place(box, skeleton.frames(pose)[link])
        return [Part("skin", link, skin, "silicone", "cast", "#FDFCFB", variant)]

    module = SimpleNamespace(build=solve)
    if variant == "balanced":
        module.POSED_WORLD = True
    monkeypatch.setitem(sys.modules, f"handcad.{variant}", module)
    modules = ["thumb", variant]
    neutral = assembly.collect(variant, variant)[0]
    assert neutral.shape.Volume() == pytest.approx(2 * 8 * 4)
    posed = {p.name: p for p in assembly.build(variant, "pinch", modules)}
    frame = skeleton.frames("pinch")[link]
    center = (frame @ [1, 6.5, 2, 1])[:3]
    assert np.allclose(posed["skin"].shape.Center().toTuple(), center)
    assert np.allclose(
        posed[thumb.name].shape.Center().toTuple(), thumb.posed("pinch").shape.Center().toTuple()
    )
    build.main(
        [
            "--variant",
            variant,
            "--module",
            "thumb",
            "--module",
            variant,
            "--pose",
            "pinch",
            "--out",
            str(tmp_path),
        ]
    )
    assert calls == ["neutral", "pinch", "pinch"]
    data = json.loads((tmp_path / "manifest.json").read_text())
    rows = {r["name"]: r for r in data["parts"]}
    assert rows[thumb.name]["pose_mode"] == "rigid"
    row = rows["skin"]
    assert row["pose_mode"] == "posed_world"
    assert np.allclose(row["world_from_stl"], frame)
    assert np.allclose(row["center_mm"], center)
    mesh = trimesh.load_mesh(tmp_path / row["stl"])
    assert np.allclose(mesh.extents, [2, 13, 4])
    assert np.allclose(mesh.apply_transform(frame).center_mass, center)
    loaded = cq.Assembly.importStep(str(tmp_path / data["step"]))
    actual = {name.split("/")[-1]: shape.moved(loc) for shape, name, loc, _ in loaded}
    assert np.allclose(actual["skin"].Center().toTuple(), center)


def test_rigid_skin_default_and_failed_cover_has_no_neutral_fallback(tmp_path, monkeypatch):
    rigid = sample("plate", "mechanical")
    builder(monkeypatch, "mechanical", [rigid])
    plate = assembly.build("mechanical", "rest", "mechanical")[0]
    assert np.allclose(plate.shape.Center().toTuple(), rigid.posed("rest").shape.Center().toTuple())

    builder(monkeypatch, "thumb", [sample()])
    calls = []

    def solve(pose="neutral"):
        calls.append(pose)
        if pose != "neutral":
            raise ValueError("skin could not be deployed")
        return [sample("pearl", "organic")]

    module = SimpleNamespace(build=solve)
    monkeypatch.setitem(sys.modules, "handcad.organic", module)
    modules = ["thumb", "organic"]
    with pytest.raises(ValueError, match="skin could not be deployed"):
        export(tmp_path, "organic", modules, "pinch")
    assert not list(tmp_path.iterdir())
    report = export(tmp_path, "organic", modules, "pinch", diagnostic=True)
    assert "skin could not be deployed" in report["errors"][0]
    assert [p["group"] for p in report["parts"]] == ["thumb"]
    module.SUPPORTED_POSES = ("neutral", "rest")
    with pytest.raises(ValueError, match="unsupported cover pose"):
        assembly.build("organic", "fist", "organic")
    assert calls == ["pinch", "pinch"]
