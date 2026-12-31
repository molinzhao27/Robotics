"""Slim and baseline recipes. Process launches are stubbed, so no slicer can start.

Set HAND20_SLIM_EXPORT to a real strict Slim export to also check its actual meshes.
"""

import json
import os
import sys
from pathlib import Path
from types import SimpleNamespace
from zipfile import ZipFile

import pytest
import trimesh

HERE = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(HERE.parent), str(HERE)]

import kobra
import produce

GRAPHITE = "#23282B"
UP_Y, UP_X = {"print_up_local": [0, 1, 0]}, {"print_up_local": [-1, 0, 0]}
FINGERS = ("index", "middle", "ring", "little")
# Every printable part of the s0.2 neutral mechanism, with the direction its CAD states.
SLIM = (
    {"thumb_ip_tip": UP_Y}
    | {f"{f}_dip_tip": UP_Y for f in FINGERS}
    | {f"{f}_{j}_cheek": UP_X for f in FINGERS for j in ("mcp", "pip")}
    | {"palm_frame": {"print_face": "-Z"}, "palm_guard": {"print_face": "+Z"}}
)
BASELINE = (
    {"thumb_ip_tip": {}}
    | {f"{f}_dip_tip": {} for f in FINGERS}
    | {f"{f}_mcp_bridge": {} for f in FINGERS[:3]}
    | {"palm_frame": {}, "palm_guard": {}}
)
FACES = {"-x": [-1, 0, 0], "+x": [1, 0, 0], "-y": [0, -1, 0], "-z": [0, 0, -1], "+z": [0, 0, 1]}


@pytest.fixture(autouse=True)
def launches(monkeypatch, tmp_path):
    """Record every process request and answer as a crashed slicer would."""
    seen = []

    def crashed(cmd, **_):
        seen.append(cmd)
        return SimpleNamespace(returncode=-11, stdout="", stderr="")

    monkeypatch.setattr(kobra, "APP", tmp_path / "absent.app/Contents")
    monkeypatch.setattr(kobra.subprocess, "run", crashed)
    return seen


def export(folder, parts, profile):
    (folder / "stl").mkdir(parents=True)
    rows = []
    for name, meta in parts.items():
        path = folder / f"stl/{name}.stl"
        mesh = trimesh.creation.box((12, 10, 8))
        mesh.export(path)
        rows.append(
            dict(name=name, material="PETG", color=GRAPHITE, printable=True, process="print", meta=meta)
            | dict(stl=f"stl/{name}.stl", stl_sha256=kobra.sha(path), volume_mm3=float(mesh.volume))
        )
    data = dict(schema="hand20.export.v1", units="mm", diagnostic=False, errors=[], parts=rows)
    if profile:
        data["profile"] = profile
    (folder / "manifest.json").write_text(json.dumps(data))
    return folder


def run(folder, out, *, slicing=False, recipes=None):
    args = SimpleNamespace(
        export=folder, out=out, slice=slicing, only=None, recipes=recipes, trial_material=[]
    )
    code = produce.produce(args)
    return code, json.loads((out / "manifest.json").read_text())


def layout(report):
    """Map each part to (set, bed face, support)."""
    names = {tuple(v): k for k, v in FACES.items()}
    return {
        part["name"]: (p["set"], names[tuple(int(round(v)) for v in part["down_in_stl"])], p["support"])
        for p in report["plates"]
        for part in p["parts"]
    }


def expect_slim(report):
    got = layout(report)
    assert got.keys() == SLIM.keys()
    for name, plan in got.items():
        want = {"palm_frame": ("palm", "-z", "part"), "palm_guard": ("flats", "+z", "none")}.get(name)
        want = want or (("tips", "-y", "none") if name.endswith("_tip") else ("flats", "+x", "none"))
        assert plan == want, name
    assert all(i["orientation"] == "recipe" for p in report["plates"] for i in p["parts"])
    for plate in report["plates"]:
        extra = {"support_on_build_plate_only": "0"} if plate["set"] == "palm" else {}
        on = str(int(bool(extra)))
        assert plate["changes"] == {"initial_layer_line_width": "0.42", "enable_support": on} | extra


def test_slim_profile_picks_slim_recipes(tmp_path, launches):
    code, report = run(export(tmp_path / "in", SLIM, "slim"), tmp_path / "out")
    assert code == 0 and report["recipes"] == "recipes-slim.json" and report["profile"] == "slim"
    assert [p["set"] for p in report["plates"]] == ["tips", "flats", "palm"]
    expect_slim(report)
    assert launches == [] and not report["physical_print_tested"]


def test_baseline_layout_is_unchanged(tmp_path):
    code, report = run(export(tmp_path / "in", BASELINE, None), tmp_path / "out")
    assert code == 0 and report["recipes"] == "recipes.json"
    got = layout(report)
    assert got.pop("palm_frame") == ("palm", "-y", "part")
    assert len(got) == 9 and set(got.values()) == {("small", "-z", "none")}


def test_thumb_tip_entry_comes_before_other_tips():
    sets = json.loads((HERE / "recipes-slim.json").read_text())["sets"]
    first = next(s for s in sets if any("tip" in m for m in s["match"]))
    assert (first["match"], first["down"], first["support"]) == (["thumb_ip_tip"], "-y", "none")


@pytest.mark.parametrize(
    "parts, profile, book", [(SLIM, "slim", "recipes.json"), (BASELINE, None, "recipes-slim.json")]
)
def test_recipes_from_the_other_hand_are_refused(tmp_path, parts, profile, book):
    folder = export(tmp_path / "in", parts, profile)
    with pytest.raises(ValueError, match="used on export"):
        run(folder, tmp_path / "out", recipes=HERE / book)


def test_unknown_profile_is_refused(tmp_path):
    with pytest.raises(ValueError, match="no recipes"):
        run(export(tmp_path / "in", BASELINE, "slender"), tmp_path / "out")


@pytest.mark.parametrize(
    "meta, message",
    [
        ({"print_up_local": [0, 0, 1]}, "the CAD says -z"),
        ({"print_up_local": [0, 1, 0], "print_face": "+Z"}, "unclear"),
        ({"print_up_local": [0, 1, 1]}, "unclear"),
    ],
)
def test_recipe_must_agree_with_the_cad(tmp_path, meta, message):
    folder = export(tmp_path / "in", SLIM | {"thumb_ip_tip": meta}, "slim")
    with pytest.raises(ValueError, match=message):
        run(folder, tmp_path / "out")


def test_new_part_uses_the_cad_direction_but_needs_review(tmp_path):
    folder = export(tmp_path / "in", {"cover_a": {"print_face": "+Z"}, "cover_b": {}}, "slim")
    parts = {i["name"]: i for p in run(folder, tmp_path / "out")[1]["plates"] for i in p["parts"]}
    assert parts["cover_a"]["down_in_stl"][2] == pytest.approx(1)
    assert parts["cover_a"]["orientation"] == "from the CAD, needs review"
    assert parts["cover_b"]["orientation"] == "automatic, needs review"


def test_slim_batch_stops_after_first_crash(tmp_path, monkeypatch, launches):
    preset = tmp_path / "preset.json"
    preset.write_text("{}")
    config = tmp_path / "printer.json"
    config.write_text(json.dumps({"slicer_cli": {"proven_structural_process_overrides": {}}}))
    monkeypatch.setattr(kobra, "profiles", lambda *_: ([preset] * 3, {}, {}))
    monkeypatch.setattr(produce, "CONFIG", config)
    monkeypatch.setattr(produce, "idle", lambda: None)
    out = tmp_path / "out"
    code, report = run(export(tmp_path / "in", SLIM, "slim"), out, slicing=True)
    errors = [p["slice"]["errors"][0] for p in report["plates"]]
    assert code == 1 and report["status"] == "failed" and len(launches) == 1
    assert "slicer exit -11" in errors[0] and all("not attempted" in e for e in errors[1:]) and len(errors) == 3
    assert not list(out.glob("*.3mf"))


def test_colouring_never_names_the_plate(tmp_path):
    settings = "Metadata/model_settings.config"
    target = tmp_path / "p.3mf"
    produce.tint(HERE.parent / "kit/01_ladder_PETG_sample.3mf", target, GRAPHITE)
    with ZipFile(target) as saved:
        assert b'key="plater_name" value=""' in saved.read(settings)


@pytest.mark.skipif("HAND20_SLIM_EXPORT" not in os.environ, reason="needs a real Slim export")
def test_real_slim_export(tmp_path, launches):
    code, report = run(Path(os.environ["HAND20_SLIM_EXPORT"]), tmp_path / "out")
    assert code == 0 and launches == []
    expect_slim(report)
    for plate in report["plates"]:
        for part in plate["parts"]:
            # The frame stands on supports. Everything else rests flat and never starts in air.
            if part["name"] != "palm_frame":
                assert not part["poor_contact"] and not part["island_starts"], part["name"]
