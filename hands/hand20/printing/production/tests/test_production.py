"""No test starts Anycubic Slicer Next. CLI regression tests stub process launches."""

import json
import runpy
import subprocess
import sys
from pathlib import Path
from types import SimpleNamespace
from zipfile import ZipFile

import numpy as np
import pytest
import trimesh

HERE = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(HERE.parent), str(HERE)]

import geometry
import kobra
import plan
import produce
import toolpaths
from production import preflight

KIT = HERE.parent / "kit"
GRAPHITE = "#23282B"


@pytest.fixture(autouse=True)
def no_real_slicer(monkeypatch, tmp_path):
    monkeypatch.setattr(kobra, "APP", tmp_path / "absent.app/Contents")


def zipped(path, plate_name):
    """Static project fixture holding only the metadata that triggers the crash."""
    xml = f'<config><plate><metadata key="plater_name" value="{plate_name}"/></plate></config>'
    with ZipFile(path, "w") as out:
        out.writestr("Metadata/model_settings.config", xml)
    return path


def export(folder, *parts):
    """Write a strict export from (name, material, colour, mesh) rows."""
    (folder / "stl").mkdir(parents=True)
    rows = []
    for name, material, color, mesh in parts:
        path = folder / f"stl/{name}.stl"
        mesh.export(path)
        rows.append(
            dict(name=name, material=material, color=color, printable=True, process="print")
            | dict(stl=f"stl/{name}.stl", stl_sha256=kobra.sha(path), volume_mm3=float(mesh.volume))
        )
    data = dict(schema="hand20.export.v1", units="mm", diagnostic=False, errors=[], parts=rows)
    (folder / "manifest.json").write_text(json.dumps(data))
    return folder


def options(folder, out, slicing):
    recipes = HERE / "recipes.json"
    return SimpleNamespace(export=folder, out=out, slice=slicing, only=None, recipes=recipes, trial_material=[])


# Slicer crash regressions


@pytest.mark.parametrize("name, bad", [("", False), ("01_small", True), (" ", True)])
def test_preflight_rejects_any_plate_name(tmp_path, name, bad):
    project = zipped(tmp_path / "a.3mf", name)
    assert bool(preflight.plate_names(project)) is bad
    assert preflight.scan([tmp_path]) == int(bad)
    if bad:
        with pytest.raises(ValueError, match="crash the slicer"):
            preflight.require(project)


@pytest.mark.parametrize("failure", [139, -11, "timeout"])
@pytest.mark.parametrize("batch", ["production", "plan"])
def test_batch_stops_after_first_abnormal_exit(tmp_path, monkeypatch, batch, failure):
    launches = []

    def failed_launch(cmd, *, cwd, timeout, **kwargs):
        launches.append(cmd)
        assert timeout == 240
        # A partial result must never turn a process failure into a success.
        (cwd / "plate_1.gcode").touch()
        if failure == "timeout":
            raise subprocess.TimeoutExpired(cmd, timeout)
        return SimpleNamespace(returncode=failure, stdout="", stderr="")

    preset = tmp_path / "preset.json"
    preset.write_text("{}")
    (tmp_path / "config").mkdir()
    config = tmp_path / "config/printer.json"
    config.write_text(json.dumps({"slicer_cli": {"proven_structural_process_overrides": {}}}))
    monkeypatch.setattr(kobra.subprocess, "run", failed_launch)
    monkeypatch.setattr(kobra, "profiles", lambda *_: ([preset] * 3, {}, {}))
    monkeypatch.setattr(produce, "CONFIG", config)
    monkeypatch.setattr(produce, "idle", lambda: None)
    monkeypatch.setattr(plan, "ROOT", tmp_path)
    mesh = SimpleNamespace(export=lambda target: Path(target).touch())
    monkeypatch.setattr(plan.trimesh.util, "concatenate", lambda _: mesh)
    items = [SimpleNamespace(info={"name": title, "trial_substitution": False}, mesh=mesh)
             for title in ("a_tip", "palm_frame")]
    monkeypatch.setattr(geometry, "shelves", lambda parts: [([p], None) for p in parts])
    out = tmp_path / "out"
    args = options(tmp_path, out, True)
    if batch == "production":
        groups = {("small", "PETG", GRAPHITE, "PETG", "none"): items}
        monkeypatch.setattr(produce, "load", lambda *_: ({"plates": []}, groups))
        result = produce.produce(args)
    else:
        groups = {("hand", "PETG", GRAPHITE, False, "PETG"): items}
        monkeypatch.setattr(plan, "inputs", lambda *_: ({"plates": []}, groups, None))
        args.kit, args.down, args.flex, args.stock_first_width = None, [], False, False
        result = plan.plan(args)
    assert result == 1 and len(launches) == 1
    report = json.loads((out / "manifest.json").read_text())
    first, second = [p["slice"]["errors"][0] for p in report["plates"]]
    assert ("timed out" if failure == "timeout" else f"slicer exit {failure}") in first
    assert "not attempted" in second
    assert report["status"] == "failed" and not list(out.glob("*.3mf"))


@pytest.mark.parametrize("contents", ["named", "duplicate", "invalid ZIP", "invalid XML"])
def test_preflight_blocks_launch(tmp_path, monkeypatch, contents):
    project = tmp_path / "a.3MF"
    if contents in ("named", "duplicate"):
        zipped(project, " ")
        if contents == "duplicate":
            with ZipFile(project, "a") as out, pytest.warns(UserWarning, match="Duplicate name"):
                out.writestr(preflight.SETTINGS, "<config/>")
    elif contents == "invalid ZIP":
        project.write_text("not an archive")
    else:
        with ZipFile(project, "w") as out:
            out.writestr(preflight.SETTINGS, "<config>")
    monkeypatch.setattr(kobra.subprocess, "run", lambda *_, **__: pytest.fail("unexpected slicer launch"))
    expected = "crash the slicer" if contents in ("named", "duplicate") else "cannot check plate names"
    with pytest.raises(ValueError, match=expected):
        kobra.run(tmp_path, [project.name])


def test_preflight_allows_unnamed_project(tmp_path, monkeypatch):
    project = zipped(tmp_path / "a.3mf", "")

    def launch(cmd, *, cwd, timeout, **kwargs):
        assert cmd[-1] == str(project)
        assert timeout == 240
        (cwd / "plate_1.gcode").touch()
        return SimpleNamespace(returncode=0, stdout="", stderr="")

    monkeypatch.setattr(kobra.subprocess, "run", launch)
    assert kobra.run(tmp_path / "run", [project])[0].name == "plate_1.gcode"


def test_named_project_is_blocked_on_reopen(tmp_path, monkeypatch):
    monkeypatch.setattr(kobra, "first", lambda *_: ({}, {}))
    monkeypatch.setattr(kobra, "clean", lambda _, project: zipped(project, "renamed"))
    monkeypatch.setattr(kobra.subprocess, "run", lambda *_, **__: pytest.fail("unexpected slicer launch"))
    dest = tmp_path / "result.3mf"
    with pytest.raises(ValueError, match="crash the slicer"):
        kobra.slice_plate([], "PETG", {}, False, dest)
    assert not dest.exists()


def test_named_project_is_blocked_in_probe(tmp_path, monkeypatch):
    source = HERE.parents[1] / "prototype/probe.py"
    script = tmp_path / source.name
    script.write_text(source.read_text())
    plates = tmp_path / "plates"
    plates.mkdir()
    project = zipped(plates / "joint.3mf", "renamed")
    receipt = {"project_sha256": kobra.sha(project)}
    (plates / "joint.json").write_text(json.dumps(receipt))
    monkeypatch.setattr(sys, "path", sys.path.copy())
    monkeypatch.setattr(kobra.subprocess, "run", lambda *_, **__: pytest.fail("unexpected slicer launch"))
    with pytest.raises(ValueError, match="crash the slicer"):
        runpy.run_path(str(script), run_name="__main__")
    assert not (plates / "probe.json").exists()


def test_open_slicer_blocks_launch(monkeypatch):
    monkeypatch.setattr(produce.subprocess, "run", lambda *_, **__: SimpleNamespace(returncode=0))
    with pytest.raises(RuntimeError, match="already running"):
        produce.idle()


# Saved projects


def saved(tmp_path, change=None):
    """Colour a real kit project, then optionally edit one member."""
    project = tmp_path / "p.3mf"
    produce.tint(KIT / "02_fixture_PETG_sample.3mf", project, GRAPHITE)
    if change:
        member, old, new = change
        with ZipFile(project) as source:
            data = {n: source.read(n) for n in source.namelist()}
        assert old in data[member]
        data[member] = data[member].replace(old, new, 1)
        with ZipFile(project, "w") as out:
            for name, content in data.items():
                out.writestr(name, content)
    return project


def kit_items():
    """Bed bounds come from the kit receipt, triangle counts from the project itself."""
    rows = json.loads((KIT / "manifest.json").read_text())["plates"]
    items = []
    with ZipFile(KIT / "02_fixture_PETG_sample.3mf") as archive:
        members = archive.namelist()
        for row in next(p for p in rows if p["label"].startswith("02_"))["parts"]:
            member = next(m for m in members if row["name"] in m)
            faces = range(archive.read(member).count(b"<triangle "))
            bounds = np.array(row["bed_bounds_mm"])
            items.append(SimpleNamespace(info=row, mesh=SimpleNamespace(bounds=bounds, faces=faces)))
    return items


def test_saved_project_faults(tmp_path):
    settings, project = "Metadata/model_settings.config", "Metadata/project_settings.config"

    def faults(change=None, color=GRAPHITE):
        return produce.verify(saved(tmp_path, change), kit_items(), "PETG", color)

    assert faults() == []
    assert "colour" in faults(color="#FFFFFF")[0]
    assert "plate name" in faults((settings, b'plater_name" value="', b'plater_name" value="x'))[0]
    assert "spool 2" in faults((settings, b'key="extruder" value="1"', b'key="extruder" value="2"'))[0]
    assert "path" in faults((project, b"{", b'{"note": "/Users/someone/part.stl",'))[0]
    moved = kit_items()
    moved[0].mesh.bounds = moved[0].mesh.bounds + 0.5
    assert "bed position" in produce.verify(saved(tmp_path), moved, "PETG", GRAPHITE)[0]


# Grouping


def test_materials_and_supports_never_share_a_plate(tmp_path):
    cube = trimesh.creation.box((10, 10, 5))
    folder = export(
        tmp_path / "in",
        ("a_tip", "PETG", GRAPHITE, cube),
        ("palm_frame", "PETG", GRAPHITE, cube.copy()),
        ("skin_a", "TPU 95A", "#F1F0ED", cube.copy()),
    )
    assert produce.produce(options(folder, tmp_path / "out", False)) == 0
    report = json.loads((tmp_path / "out/manifest.json").read_text())
    got = [(p["set"], p["filament"], p["support"], p["parts"][0]["orientation"]) for p in report["plates"]]
    assert got == [
        ("small", "PETG", "none", "recipe"),
        ("palm", "PETG", "part", "recipe"),
        ("unassigned", "TPU 95A", "none", "automatic, needs review"),
    ]
    assert report["status"] == "geometry_only" and not report["physical_print_tested"]


def test_ambiguous_recipe_is_refused():
    with pytest.raises(ValueError, match="matched by"):
        produce.recipe("a", [{"name": "x", "match": ["a"]}, {"name": "y", "match": ["*"]}])


# Toolpath audit on synthetic beads


def plate_with_bore():
    """A 12 x 8 x 4 block with a vertical and a horizontal hole of 2.4."""
    block = trimesh.creation.box((12, 8, 4))
    block.apply_translation((6, 4, 2))
    down = trimesh.creation.cylinder(1.2, 9, sections=64)
    down.apply_translation((9, 4, 2))
    across = trimesh.creation.cylinder(1.2, 20, sections=64)
    across.apply_transform(trimesh.geometry.align_vectors([0, 0, 1], [0, 1, 0]))
    across.apply_translation((3, 4, 2))
    mesh = trimesh.boolean.difference([block, down, across], engine="manifold")
    return SimpleNamespace(info={"name": "part"}, mesh=mesh)


def beads_for(item, skip=(), shift=()):
    """Fill every section exactly with fine beads, optionally leaving layers out."""
    solid = toolpaths.manifold(item.mesh)
    layers = []
    for i in range(25):
        height = 0.16
        layer = toolpaths.Layer(round((i + 1) * height, 3), height)
        shape = toolpaths.section(solid, layer.z - height / 2).buffer(-0.1)
        if i in skip:
            shape = shape.intersection(toolpaths.box(1, -1, 13, 9))
        y = 0.1
        while y < 8:
            cut = shape.intersection(toolpaths.LineString([(-1, y), (13, y)]))
            for line in toolpaths.shapely.get_parts(cut):
                if line.length > 0.01:
                    layer.model["part"].append((0.2, list(line.coords)))
            y += 0.1
        if i in shift:
            layer.model["part"].append((0.2, [(20, 4), (21, 4)]))
        layers.append(layer)
    return layers


def verdict(item, layers):
    info = {"orientation": "recipe", "poor_contact": False, "contact_mm2": 90}
    seen = toolpaths.audit(item, layers)
    return seen, *produce.judge(info, seen, "none", "PETG")


def test_sound_part_passes_and_holes_are_measured():
    seen, stop, _ = verdict(item := plate_with_bore(), beads_for(item))
    assert stop == [] and seen["bodies"] == 1
    assert seen["vertical_holes"][0]["clear_mm"] == pytest.approx(2.4, abs=0.1)
    bore = seen["horizontal_bores"][0]
    assert bore["axis"] == "y" and bore["cad_mm"] == pytest.approx(2.4, abs=0.02)
    assert 2.0 < bore["slicer_clear_mm"] < 2.4


def test_dropped_wall_blocks_and_a_floating_bead_blocks():
    item = plate_with_bore()
    assert any("uncovered" in s for s in verdict(item, beads_for(item, skip=(8, 9, 10)))[1])
    stop = verdict(item, beads_for(item, shift=(12,)))[1]
    assert any("start in air" in s for s in stop) and any("separate bodies" in s for s in stop)


def test_closed_hole_and_support_in_bore_block():
    item, wide = plate_with_bore(), (2.6, [(9, 3.9), (9, 4.1)])
    layers = beads_for(item)
    layers[5].model["part"].append(wide)
    layers[12].support.append((0.6, [(3, 0), (3, 8)]))
    stop = verdict(item, layers)[1]
    assert any("holes closed" in s for s in stop) and any("support enters" in s for s in stop)


def test_reader_rejects_unlabelled_and_absolute_extrusion(tmp_path):
    code = tmp_path / "a.txt"
    code.write_text("M83\n;Z:0.2\n;HEIGHT:0.2\n;TYPE:Outer wall\nG1 X5 Y5 E1\n")
    with pytest.raises(ValueError, match="unlabelled"):
        toolpaths.read(code, {"part"})
    code.write_text("M82\n;Z:0.2\n;TYPE:Brim\nG1 X5 Y5 E1\n")
    with pytest.raises(ValueError, match="M83"):
        toolpaths.read(code, {"part"})


def test_parent_planner_still_supplies_the_geometry():
    assert geometry.FIRST == 0.2 and geometry.LAYER == 0.16
