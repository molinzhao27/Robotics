"""Material-only tests for the rig builder and the cinema override, without Blender."""

import importlib.util
import sys
from pathlib import Path
from types import ModuleType

import pytest


@pytest.fixture
def looks(monkeypatch):
    for name in ("bpy", "mathutils"):
        monkeypatch.setitem(sys.modules, name, ModuleType(name))
    sys.modules["mathutils"].Matrix = sys.modules["mathutils"].Vector = object

    def load(path):
        src = Path(__file__).resolve().parents[1] / path
        spec = importlib.util.spec_from_file_location(src.stem, src)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        return module

    return load("finishes.py"), load("cinema/cinema_look.py")


class Mesh(dict):
    """Only the CAD fields persisted by the rig builder are available when reopened."""

    def __init__(self, row):
        super().__init__(cad_group=row["group"], cad_process=row["process"], cad_material=row["material"],
                         cad_role=row["meta"].get("role", ""))
        self.name = row["name"]


def part(name, group, material, process):
    return dict(name=name, group=group, material=material, process=process,
                color="#E6E5E0", meta={"finish": "Warm white. Mask mating faces."})


def test_working_rig_uses_one_fingertip_material_in_both_passes(looks, monkeypatch):
    rig, cinema = looks
    rows = [
        part("plate_index_dip_cup", "mechanical", "Cast elastomer, nominal Shore A 40", "cast"),
        part("thumb_ip_pad", "thumb", "Polyurethane elastomer, nominal Shore A 40", "cast"),
        part("index_spread_yoke", "finger", "17-4PH H900 stainless steel", "machine"),
        part("thumb_ip_blade", "thumb", "7075-T6 aluminium", "machine"),
        part("middle_mcp_cheek", "finger", "PETG", "print"),
        part("palm_frame", "palm", "PETG", "print"),
    ]
    for row in rows[:2]:
        row["meta"].clear()
    assert {rig.classify(r) for r in rows} == {"warm_white"}
    assert {cinema.classify_object(Mesh(r), working=True) for r in rows} == {"cast_contact_white"}
    monkeypatch.setattr(rig, "satin", lambda name, code, *args, **kw: code)
    monkeypatch.setattr(cinema, "satin_graphite", lambda name, code, *args, **kw: code)
    assert rig.FINISHES["warm_white"]() == cinema.MOTION81_FINISHES["cast_contact_white"]() == "#E6E5E0"


def test_graphite_look_and_uncoated_rig_are_preserved(looks):
    rig, cinema = looks
    row = part("index_mcp_link", "finger", "17-4PH H900 stainless steel", "machine")
    assert rig.classify({**row, "meta": {}, "color": "#23282B"}) == "oxide"
    assert cinema.classify_object(Mesh(row), working=False) == "steel_17_4ph"
    pad = part("thumb_ip_pad", "thumb", "Polyurethane elastomer, nominal Shore A 40", "cast")
    assert cinema.classify_object(Mesh(pad), working=False) == "thumb_pad_graphite"


@pytest.mark.parametrize("row", [
    part("wrist_interposer", "electronics", "FR-4", "buy"),
    part("palm_frame", "electronics", "PETG", "print"),
    part("palm_frame", "palm", "FR-4", "print"),
    part("palm_frame", "palm", "PETG", "buy"),
    part("palm_guard_1_screw", "palm", "Steel", "buy"),
    part("palm_board_insulator_1", "palm", "PET sheet", "machine"),
    part("thumb_ip_tip.001", "thumb", "PETG", "print"),
    part("extra_pad", "thumb", "Polyurethane elastomer", "cast"),
    part("plate_aux_cup", "mechanical", "Cast elastomer", "cast"),
    part("plate_index_dip_cup", "mechanical", "TPU 95A", "print"),
    part("drive_index_mcp_rotor", "drive", "SUS304 output", "buy"),
    part("loom_index_dip", "electronics", "four loose insulated wires", "reference"),
])
def test_non_targets_never_get_the_fingertip_finish(looks, row):
    rig, cinema = looks
    assert rig.classify(row) != "warm_white"
    assert cinema.classify_object(Mesh(row), working=True) != "cast_contact_white"
