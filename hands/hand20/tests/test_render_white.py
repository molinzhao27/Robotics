"""The Slim structural coating follows the role map and the cast cup's satin surface."""

import importlib
import os
import sys
from pathlib import Path
from types import ModuleType

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "render"), str(ROOT)]
import finishes  # noqa: E402
import release  # noqa: E402
import views  # noqa: E402
from tools.white_finish.role_map import ALL_WARM_WHITE, STRUCTURAL_WARM_WHITE  # noqa: E402


def part(name="palm_frame", group="palm", material="PETG", process="print", **changes):
    row = dict(name=name, group=group, material=material, process=process, link="palm",
               color="#E6E5E0", meta={"finish": "Warm white. Mask mating faces."})
    return {**row, **changes}


@pytest.mark.parametrize("name", sorted(STRUCTURAL_WARM_WHITE))
def test_coating_is_a_white_finish_over_the_real_substrate(name):
    group = "palm" if name.startswith("palm_") else "thumb" if name.startswith("thumb_") else "finger"
    if name.endswith(("_frame", "_guard", "_tip", "_cheek")):
        row = part(name, group)
    elif name.endswith(("_spread_yoke", "_mcp_link")) or name == "thumb_cmc_yoke":
        row = part(name, group, "17-4PH H900 stainless steel", "machine")
    else:
        row = part(name, group, "7075-T6 aluminium", "machine")
    key = finishes.classify(row)
    assert key == "warm_white" and key in finishes.WHITES
    assert finishes.agrees(key, row["material"])
    assert finishes.own_colour(row, key) == "#E6E5E0"
    assert not finishes.recoloured(row, key) and views.helped(row, key) is None


@pytest.mark.parametrize("row", [
    part("wrist_interposer", "electronics", "FR-4", "buy"),
    part("palm_frame", "electronics", "FR-4", "buy"),
    part("palm_frame", "electronics"),
    part("palm_frame", "palm", "FR-4", "print"),
    part("palm_guard_1_screw", "palm", "17-4PH H900 stainless steel", "machine"),
    part("palm_board_insulator_1", "palm", "PET sheet", "machine"),
    part("palm_index_spread_seat_insert", "palm", "Brass", "buy"),
    part("palm_guard.001"), part("palm_new_guard"), part("palm_frame", "thumb"),
    part(process="buy"), part(meta={}), part(meta={"finish": "Graphite"}),
    part(color="#23282B"), part(color="#F0F0ED"),
    part("wrist_interposer", "electronics", "FR-4", "buy", meta={"render": "warm_white"}),
])
def test_no_colour_name_or_metadata_shortcuts(row):
    assert finishes.classify(row) != "warm_white"


def test_no_relaxation_of_bom_checks_or_overrides():
    for material in ("FR-4", "PET sheet", "Brass", "SUSXM7 stainless steel", "PETG PCB", "Cast elastomer"):
        assert not finishes.agrees("warm_white", material)
    assert finishes.classify(part(meta={"finish": "Warm white.", "render": "paint"})) == "paint"
    assert finishes.classify(part("wrist_interposer", "electronics", "FR-4", "buy")) == "board"
    assert finishes.classify(part("drive_index_mcp_stator", "drive", "SUS304", "buy",
                                  meta={"role": "stator", "finish": "Warm white."})) == "nickel"


def test_actual_library_matches_cast_cup_and_keeps_bom_keys(monkeypatch):
    # Stop at the node builder. Run the real pick, cache, colour and shader factory paths.
    for name in ("bpy", "bmesh", "mathutils"):
        monkeypatch.setitem(sys.modules, name, ModuleType(name))
    sys.modules["mathutils"].Matrix = sys.modules["mathutils"].Vector = object
    for name in ("cad", "materials"):
        monkeypatch.setitem(sys.modules, name, None)
        del sys.modules[name]
    materials = importlib.import_module("materials")
    monkeypatch.setattr(materials, "satin", lambda label, *args, **kw: (args, kw))
    library = materials.Library()
    cup = part("plate_index_dip_cup", "mechanical", "Cast elastomer, nominal Shore A 40", "cast", meta={})
    pad = part("thumb_ip_pad", "thumb", "Polyurethane elastomer, nominal Shore A 40", "cast", meta={})
    key, surface = library.pick(cup, None)
    assert key == "elastomer" and surface[0][0] == "#E6E5E0"
    assert library.pick(pad, None) == ("urethane", surface)
    assert library.pick(part(), None) == ("warm_white", surface)
    link = part("index_pip_link", "finger", "7075-T6 aluminium", "machine")
    assert library.pick(link, None)[1] is library.pick(part(), None)[1]
    assert library.pick({**pad, "color": "#F1F0EC"}, None)[1][0][0] == "#F1F0EC"
    assert not library.unmapped
    key, _ = library.pick(part("unowned_white_part"), None)
    assert key.startswith("cad ") and set(library.unmapped) == {"unowned_white_part"}


@pytest.mark.parametrize("directory", list(filter(None, os.getenv("HAND20_FINISH_EXPORTS", "").split(os.pathsep))))
def test_production_export(directory):
    """Set HAND20_FINISH_EXPORTS to the path-separated active release directories."""
    export = release.load(directory)
    assert not export.incomplete
    rows = export.manifest["parts"]
    keys = {r["name"]: finishes.classify(r) for r in rows}
    assert len(rows) == len(keys) == len(export.meshes)
    assert {n for n, k in keys.items() if k == "warm_white"} == STRUCTURAL_WARM_WHITE
    for r in rows:
        name = r["name"]
        key = keys[name]
        assert key in finishes.KEYS and finishes.agrees(key, r["material"]), name
        if name in ALL_WARM_WHITE:
            assert key in finishes.WHITES and finishes.own_colour(r, key) == "#E6E5E0", name
    if export.variant in ("mechanical", "working"):
        assert ALL_WARM_WHITE <= keys.keys()
