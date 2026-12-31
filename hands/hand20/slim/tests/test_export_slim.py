"""Slim exports on small stand-in builders, with real J1506 and screw shapes."""

import json
import sys
from dataclasses import replace
from types import SimpleNamespace

import cadquery as cq
import numpy as np
import pytest
import trimesh

from handcad import export as shared
from handcad import skeleton as baseline
from handcad.core import Part as BaselinePart
from handcad.core import place
from slim import assembly, build, drives, profile
from slim.architecture import stack
from slim.export import SLIM, export

BENT = {"middle_spread": 3.0, "middle_mcp": 40.0, "middle_pip": 55.0, "thumb_cmc": 20.0}


def sample(name, group, link="palm", process="print", shape=None):
    local = shape or cq.Workplane().box(4, 7, 8).faces(">Z").workplane().hole(2.1).val()
    local = local.translate((1, 2, 3))
    return profile.Part(
        name, link, place(local, profile.frames()[link]), "nylon", process, "#8855FF", group
    )


def screws(joint, kind, link, group):
    shapes = stack.rotor_screws() if kind == "rotor" else stack.ear_screws()
    frame = profile.drive_frame(joint)
    return [
        profile.Part(f"{joint}_{kind}_screw_{i}", link, place(s, frame), "steel", "buy",
                     "#222222", group, {"joint": joint, "sku": kind})
        for i, s in enumerate(shapes, 1)
    ]


def stand_ins():
    """One complete set of builders that satisfies the Slim hardware rules."""
    out = {m: [sample(f"{m}_sample", g)] for m, g in assembly.GROUPS.items() if m != "drives"}
    for j in profile.joints():
        module, group = ("thumb", "thumb") if j.digit == "thumb" else ("fingers", "finger")
        out[module] += screws(j.name, "rotor", j.child, group)
        base = j.parent == "palm"
        out["palm" if base else module] += screws(
            j.name, "ear", j.parent, "palm" if base else group
        )
    return out


def install(monkeypatch, parts):
    for module, items in parts.items():
        fake = SimpleNamespace(build=lambda items=items: items)
        monkeypatch.setitem(sys.modules, f"slim.{module}", fake)


def test_cli_exports_every_variant(tmp_path, monkeypatch):
    install(monkeypatch, stand_ins())
    build.main(["--variant", "all", "--final", "--out", str(tmp_path)])
    for variant in assembly.VARIANTS:
        root = tmp_path / variant
        data = json.loads((root / "manifest.json").read_text())
        assert (data["schema"], data["profile"], data["errors"]) == (shared.SCHEMA, "slim", [])
        assert "transmission" not in data["modules"]
        names = {r["name"] for r in data["parts"]}
        # Sixty drive records, 180 screws, a sample per module.
        assert len(names) == 60 + 180 + (4 if variant == "mechanism" else 5)
        assert {s for s in assembly.SKINS if f"{s}_sample" in names} == {variant} - {"mechanism"}
        assert json.loads((root / "bom.json").read_text())["by_sku"] == {
            drives.SKU: 20, "rotor": 100, "ear": 80
        }
        builders = {r["name"]: r["builder"] for r in data["parts"]}
        assert builders["drive_index_mcp_rotor"] == "slim.drives.build"
        assert builders["fingers_sample"] == "slim.fingers.build"


def test_pose_uses_slim_frames_in_every_file(tmp_path, monkeypatch):
    part = sample("tip", "finger", "middle_pip")
    install(monkeypatch, {"fingers": [part]})
    # Skip the hardware rules, this test is only about placement.
    project = replace(SLIM, check=None)
    shared.export(tmp_path, modules="fingers", pose=BENT, project=project)
    data = json.loads((tmp_path / "manifest.json").read_text())
    row = data["parts"][0]
    frame = profile.frames(BENT)["middle_pip"]
    assert not np.allclose(frame, baseline.frames(BENT)["middle_pip"], atol=1)
    assert np.allclose(row["world_from_stl"], frame)
    local = place(part.shape, np.linalg.inv(profile.frames()["middle_pip"])).Center()
    want = (frame @ [*local.toTuple(), 1])[:3]
    mesh = trimesh.load_mesh(tmp_path / row["stl"]).apply_transform(row["world_from_stl"])
    assert np.allclose(mesh.center_mass, want, atol=1e-3)
    shape, _, location, _ = next(iter(cq.Assembly.importStep(str(tmp_path / data["step"]))))
    assert np.allclose(shape.moved(location).Center().toTuple(), want, atol=1e-4)
    matrix, geometry = (scene := trimesh.load_scene(tmp_path / data["glb"])).graph["tip"]
    x, y, z = want
    visual = scene.geometry[geometry].apply_transform(matrix)
    assert np.allclose(visual.center_mass * 1000, [x, z, -y], atol=1e-3)
    built = assembly.build(pose=BENT, modules="fingers")[0]
    assert np.allclose(built.shape.Center().toTuple(), want)


def errors(parts, modules):
    return assembly.check([assembly.Component(p, False) for p in parts], modules)


def test_station_check_finds_wrong_missing_and_long_hardware():
    good = [p for items in stand_ins().values() for p in items] + drives.build()
    assert errors(good, assembly.MECHANISM) == []
    by_name = {p.name: p for p in good}

    def fault(name, **changes):
        parts = {**by_name, name: replace(by_name[name], **changes)}
        return errors(parts.values(), assembly.MECHANISM)

    del (short := dict(by_name))["thumb_ip_rotor_screw_4"]
    assert errors(short.values(), assembly.MECHANISM) == ["missing thumb_ip_rotor_screw_4"]
    motor = "drive_ring_mcp_stator"
    wide = place(drives.local_shapes()["stator"], baseline.drive_frame("ring_mcp"))
    assert "off its Slim station" in fault(motor, shape=wide)[0]
    flip = np.diag([-1.0, -1.0, 1.0, 1.0])
    reversed_motor = place(
        drives.local_shapes()["stator"], profile.drive_frame("ring_mcp") @ flip
    )
    assert "off its Slim station" in fault(motor, shape=reversed_motor)[0]
    assert "link ring_spread" in fault(motor, link="ring_mcp")[0]
    long = stack._screw(5.0, stack.FRONT - stack.CBORE_DEPTH, True)
    y, z = stack.ROTOR_YZ[0]
    long = place(long.translate((0, y, z)), profile.drive_frame("index_dip"))
    assert "2.000 mm off" in fault("index_dip_rotor_screw_1", shape=long)[0]


def test_strict_build_rejects_baseline_parts_and_incomplete_hands(tmp_path, monkeypatch):
    parts = stand_ins()
    install(monkeypatch, parts)
    p = parts["palm"][0]
    old = BaselinePart(p.name, p.link, p.shape, p.material, p.process, p.color, p.group)
    install(monkeypatch, {"palm": [old]})
    with pytest.raises(ValueError, match="expected slim.profile.Part"):
        export(tmp_path / "a", modules="palm")
    install(monkeypatch, {"palm": parts["palm"][:-1]})
    with pytest.raises(ValueError, match="missing thumb_opposition_ear_screw_4"):
        export(tmp_path / "a", modules="palm")
    assert not (tmp_path / "a").exists()
    monkeypatch.setitem(sys.modules, "slim.palm", None)
    with pytest.raises(SystemExit) as stop:
        build.main(["--final", "--out", str(tmp_path / "a")])
    assert stop.value.code == 1 and not (tmp_path / "a").exists()


def test_infeasible_spread_is_refused_not_adjusted(tmp_path):
    with pytest.raises(ValueError, match="convergence"):
        export(tmp_path / "a", modules="drives", pose={"index_spread": 2.0, "middle_spread": -7.0})
    with pytest.raises(ValueError, match="outside"):
        export(tmp_path / "a", modules="drives", pose={"index_mcp": 120.0})


def test_posed_cover_is_placed_once(monkeypatch):
    def solve(pose="neutral"):
        box = cq.Solid.makeBox(2, 8 if pose == "neutral" else 13, 4)
        skin = place(box, profile.frames(pose)["middle_pip"])
        return [profile.Part("skin", "middle_pip", skin, "silicone", "cast", "#FFFFFF", "organic")]

    monkeypatch.setitem(sys.modules, "slim.organic", SimpleNamespace(build=solve))
    skin = assembly.build("organic", BENT, "organic")[0]
    want = (profile.frames(BENT)["middle_pip"] @ [1, 6.5, 2, 1])[:3]
    assert np.allclose(skin.shape.Center().toTuple(), want)


def test_posed_world_mechanism_rebuilds_per_pose_not_cached_rigid(monkeypatch):
    calls = []

    def solve(pose="neutral"):
        calls.append(pose)
        length = 8 if pose == "neutral" else 15
        box = cq.Solid.makeBox(2, length, 4)
        wire = place(box, profile.frames(pose)["middle_pip"])
        return [profile.Part("wire", "middle_pip", wire, "wire", "reference", "#1D5F63", "electronics")]

    monkeypatch.setitem(
        sys.modules, "slim.electronics", SimpleNamespace(POSED_WORLD=True, build=solve)
    )
    cache = {}
    neutral_src = assembly.components("mechanism", "neutral", "electronics", cache=cache)
    bent_src = assembly.components("mechanism", BENT, "electronics", cache=cache)
    bent_again = assembly.components("mechanism", BENT, "electronics", cache=cache)
    assert len(calls) == 2 and calls[0] == "neutral" and calls[1] == BENT
    assert neutral_src[0].posed_world is True and bent_src[0].posed_world is True
    assert bent_again[0].posed_world is True
    want = (profile.frames(BENT)["middle_pip"] @ [1, 7.5, 2, 1])[:3]
    assert np.allclose(bent_src[0].world_part(BENT).shape.Center().toTuple(), want)
    assert np.allclose(bent_again[0].world_part(BENT).shape.Center().toTuple(), want)


def test_designs_never_overwrite_each_other(tmp_path, monkeypatch):
    install(monkeypatch, {"electronics": [sample("board", "electronics")]})
    export(tmp_path, modules="electronics")
    export(tmp_path, modules="electronics")
    with pytest.raises(ValueError, match="dedicated empty export directory"):
        shared.export(tmp_path, modules="drives")
