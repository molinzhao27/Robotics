"""Confirm that the emitted files match the parts lists, print plans and simulation."""

import csv
import hashlib
import json
from collections import Counter
from xml.etree import ElementTree as ET
from zipfile import ZipFile

import numpy as np
import pytest
import trimesh

from cad.dynamics import bodies
from cad.plates import LAYOUTS, place
from cad.pod_check import inspect as check_pod
from cad.stacks import inspect as measure_stacks
from cad.verify import Check
from deskarm.geometry import EXAMPLE, PROFILE, REACHING, ROOT, frames


@pytest.fixture(scope="module")
def meshes():
    return {p.stem: trimesh.load_mesh(p) for p in (ROOT / "print/stl").glob("*.stl")}


@pytest.fixture(scope="module")
def parts():
    with (ROOT / "print/parts.csv").open() as stream:
        return {row["part"]: row for row in csv.DictReader(stream)}


def test_fabrication_record(meshes, parts):
    masses = json.loads((ROOT / "sim/slice.json").read_text())["grams_per_part"]
    assert set(meshes) == set(parts) == set(masses)
    for k, m in meshes.items():
        assert m.is_volume and m.body_count == 1 and abs(m.bounds[0, 2]) < 0.001, k
        assert float(parts[k]["solid_cm3_each"]) == pytest.approx(m.volume * 0.001, abs=0.001)
        assert masses[k] > 0
        if k.startswith(("06_upper_", "07_forearm_", "20_block")):
            expected = "White PLA"
        elif k.startswith(("32_", "33_", "34_", "35_")):
            expected = "Black PETG"
        elif k.startswith(("38_", "39_", "40_", "41_")):
            expected = "TPU 95A"
        else:
            expected = "Black PLA"
        assert parts[k]["render_color"] == expected, k


def test_step_solids():
    from cad.part_steps import check_parts

    check_parts(ROOT)


def test_white_channels(meshes, parts):
    for prefix, length in (("06_upper", 191), ("07_forearm", 239)):
        for side in "LR":
            name = f"{prefix}_{side}"
            assert int(parts[name]["quantity"]) == 1
            np.testing.assert_allclose(meshes[name].extents, [length, 32.6, 13], atol=0.01)
        assert abs(meshes[prefix + "_L"].volume - meshes[prefix + "_R"].volume) < 0.5
    with (ROOT / "print/hardware.csv").open() as stream:
        hardware = {row["item"]: row["quantity"] for row in csv.DictReader(stream)}
    # One actuator per joint and three additional passive discs, four screws per disc.
    assert {k: int(v) for k, v in hardware.items() if k.startswith(("M2 ", "M3 x"))} == {
        "M2 x 6 low head": 9 * 4,
        "M3 x 10 low button": 6 + 4 + 4 + 4,
        "M3 x 25 low button": 4 + 4 + 2,
        "M3 x 25 low button (pod)": 2,
    }
    assert int(hardware["Servo case mounting screws"]) == 5 * 4
    names = Counter(i["name"] for i in Check().info)
    assert (
        int(hardware["M3 hex nuts"])
        == sum(names[k] for k in ("saddle_nut", "pad_nut", "jack_nut"))
        == 8
    )
    assert (
        int(hardware["M3 flat washers"])
        == sum(
            names[k] for k in ("saddle_washer", "pad_head_washer", "pad_lock_washer", "jack_washer")
        )
        == 10
    )
    assert not any("M8" in k or k in {"Load washer", "Non-slip sheet 1.5 mm"} for k in hardware)
    for item in ("38_round_tip_TPU", "39_upper_liner", "40_lower_liner", "41_lace"):
        assert hardware[item] == parts[item]["quantity"]
    assert names["pad_stud"] == names["35_wheel"] == 2


def test_screw_seats_and_thread_depths():
    # All nine metal discs, the frame, the saddle and the two optional pod screws.
    assert measure_stacks() == {(2, 6): 36, (3, 10): 18, (3, 25): 12}


def test_captive_board():
    check_pod()


def test_builds(meshes, parts):
    materials = {
        "01_petg_saddle": "Black PETG",
        "00_petg_adjusters": "Black PETG",
        "01_tpu_liners": "TPU 95A",
        "04_tpu_tips": "TPU 95A",
        "06_white_channels": "White PLA",
        "07_white_practice": "White PLA",
    }
    regular = {p.stem for p in (ROOT / "print/plates").glob("*.3mf")}
    alternate = {p.stem for p in (ROOT / "print/alternate").glob("*.3mf")}
    assert alternate == {"04_claw_only"}
    assert regular.isdisjoint(alternate)
    assert regular | alternate == set(LAYOUTS)
    counts = Counter()
    for plate, layout in LAYOUTS.items():
        dest = "alternate" if plate in alternate else "plates"
        file = ROOT / "print" / dest / (plate + ".3mf")
        with ZipFile(file) as archive:
            assert archive.testzip() is None
            model = ET.fromstring(archive.read("3D/3dmodel.model"))
        assert model.get("unit") == "millimeter"
        ref = {}
        for node in model.findall("{*}resources/{*}object"):
            name = node.get("name")
            ref[node.get("id")] = name
            assert len(node.findall(".//{*}triangle")) == len(meshes[name].faces)
            assert len(node.findall(".//{*}vertex")) == len(meshes[name].vertices)
        entries = model.findall("{*}build/{*}item")
        plan = place(layout, meshes)
        assert len(entries) == len(plan)
        expected = materials.get(plate, "Black PLA")
        assert {parts[n]["render_color"] for n, _, _ in plan} == {expected}
        for entry, (name, x, y) in zip(entries, plan):
            assert name == ref[entry.get("objectid")]
            v = np.fromstring(entry.get("transform"), sep=" ")
            np.testing.assert_allclose(v, np.r_[np.eye(3).ravel(), x, y, 0], atol=1e-4)
            if dest == "plates":
                counts[name] += 1
    assert counts == {name: int(row["quantity"]) for name, row in parts.items()}


def test_assembly_coordinates():
    scene = trimesh.load_scene(ROOT / "assembly/Deskarm-Talon.glb")
    items = json.loads((ROOT / "sim/parts.json").read_text())
    assert len(scene.geometry) == len(items)
    pos = frames(EXAMPLE)
    rotate = trimesh.transformations.rotation_matrix(-np.pi / 2, [1, 0, 0])
    for record, m in zip(items, scene.geometry.values()):
        expected = trimesh.load_mesh(ROOT / record["file"])
        expected.apply_transform(rotate @ pos[record["body"]] @ record["pose"])
        np.testing.assert_allclose(m.bounds * 1e3, expected.bounds, atol=0.001)
        assert len(m.faces) == len(expected.faces)


def test_assembly_and_claw(parts):
    ck = Check()
    assert ck.overlaps(EXAMPLE, static=True) == {}
    assert ck.overlaps(PROFILE) == {}
    assert ck.overlaps(REACHING) == {}
    assert "turret/04_turntable" in ck.names
    assert not any("shell_heads" in n or "spacer" in n or "05_shoulder" in n for n in ck.names)
    # The two TPU sleeves have separate seated meshes in the assembly.
    installed = Counter(
        p["name"]
        for p in ck.info
        if p["file"].startswith("print/stl/") or p["name"] == "38_round_tip_TPU"
    )
    assert installed.total() == 33
    assert installed == {
        name: int(row["quantity"])
        for name, row in parts.items()
        if row["group"] not in {"check", "practice", "routing"}
    }
    assert "hand/36_cradle" in ck.names and "hook/37_hook" in ck.names


def test_compiled_dynamics():
    from deskarm.plant import Plant

    plant = Plant()
    for name, info in bodies().items():
        if name == "base":
            continue
        body = plant.m.body(name)
        assert body.mass[0] == pytest.approx(info["mass"], abs=1e-8)
        np.testing.assert_allclose(body.ipos, info["com"], atol=1e-8)
        assert np.all(body.inertia > 0)


def test_desk_template(meshes):
    from pypdf import PdfReader
    from reportlab.lib.units import mm

    # Compare the PDF's physical scale and footprint to the actual deck and TPU liner bounds.
    page = PdfReader(ROOT / "output/pdf/Desk-footprint.pdf").pages[0]
    assert (page.mediabox.width, page.mediabox.height) == (792, 612)
    commands = page.get_contents().operations
    transforms = [v for v, kind in commands if kind == b"cm"]
    np.testing.assert_allclose(transforms[1][:4], [mm, 0, 0, mm], atol=1e-6)
    pts = []
    for values, kind in commands:
        if kind in (b"m", b"c", b"l"):
            pts.append(values[-2:])
        if kind == b"S":
            break
    outline = np.array(pts, dtype=float)
    info = json.loads((ROOT / "sim/parts.json").read_text())
    pose = next(p["pose"] for p in info if p["name"] == "01_deck")
    deck = meshes["01_deck"].copy().apply_transform(pose)
    np.testing.assert_allclose(
        deck.bounds[:, :2], [outline.min(axis=0), outline.max(axis=0)], atol=0.02
    )
    paths = []
    pts = []
    for values, kind in commands:
        if kind in (b"m", b"c", b"l"):
            pts.append(values[-2:])
        if kind in (b"S", b"B", b"B*") and pts:
            points = np.array(pts, dtype=float)
            paths.append(np.vstack([points.min(0), points.max(0)]))
            pts = []
    for name in ("39_upper_liner", "40_lower_liner", "32_saddle"):
        part = next(p for p in info if p["name"] == name)
        m = trimesh.load_mesh(ROOT / part["file"]).apply_transform(part["pose"])
        assert any(np.allclose(m.bounds[:, :2], b, atol=0.03) for b in paths), name
    assert any(np.allclose(b, [[-94, 70], [6, 70]]) for b in paths)
    assert any(np.allclose(b, [[-38, -73], [-38, 71]]) for b in paths)


def test_desk_setups():
    from cad.edge_check import check_stack

    checks, margins = check_stack()
    assert checks > 0 and min(margins.values()) > 0.49


def test_socket_seating_and_elbow_reserve():
    from cad.fold_check import audit
    from cad.link_check import seating_areas

    areas = seating_areas(Check())
    for side in "LR":
        assert areas[f"06_upper_{side}"] > 390
        assert areas[f"07_forearm_{side}"] > 520
    guard = audit(low=-153, high=-150)
    assert guard["min_gap_mm"] > 0.60
    for pair, details in guard["pairs"].items():
        if "07_forearm" in pair:
            assert details["gap_mm"] >= (0.8 if "crown" in pair or "case_heads" in pair else 1.20)


def test_wire_lace_and_clearances(meshes, parts):
    from manifold3d import Manifold

    from cad.verify import solid
    from deskarm.geometry import FORE, UPPER

    # The entire 5.5 x 1 mm stop must pass through each rigid radiused
    # channel slot. No strain or grip prediction for the flexible buckle.
    assert int(parts["41_lace"]["quantity"]) == 4
    assert abs(meshes["41_lace"].extents[2] - 1) < 0.002
    strap = solid(ROOT / "print/stl/41_lace.stl")
    mid = strap.slice(0.5)
    # Aperture is narrower than the soft stop but wider than the neck.
    assert len(mid.to_polygons()) == 2
    dims = [np.ptp(r, axis=0) for r in mid.to_polygons()]
    hole = min(dims, key=np.prod)
    np.testing.assert_allclose(hole, [2.2, 4.3], atol=0.02)
    ck = Check()
    from cad.channel import cable_slots

    for name, length in (("upper/06_upper", UPPER), ("fore/07_forearm", FORE)):
        for side, sign in [("L", 1), ("R", -1)]:
            beam = ck.shapes[ck.names.index(f"{name}_{side}")]
            # Check the sorting instructions against a print lying flat, key up,
            # round end to the left. Only the unperforated rib intersects the ray.
            blank = solid(ROOT / "print/stl" / f"{name.split('/')[1]}_{side}.stl")
            for x, y in cable_slots(length):
                probe_x = x - (length - 51.6) / 2
                hits = blank.ray_cast((probe_x, -20, 8.15), (probe_x, 20, 8.15))
                assert len(hits) == 2 and all((h.distance - 0.5) * sign < 0 for h in hits)
                bar = Manifold.cube([5.9, 1.4, 10]).translate([x - 2.95, sign * y - 0.7, 9])
                assert (bar ^ beam).volume() < 0.001
                assert (bar.translate([0, sign * 1.5, 0]) ^ beam).volume() > 1


def test_shopping_list_tracks_hardware():
    import re

    from pypdf import PdfReader

    source = (ROOT / "output/Shopping-list.html").read_text()
    with (ROOT / "print/hardware.csv").open() as stream:
        inventory = {row["item"]: row["quantity"] for row in csv.DictReader(stream)}
    rows = {
        "t1": "M3 x 10 low button",
        "t2": "M3 x 25 low button",
        "t3": "M3 hex nuts",
        "t4": "M3 flat washers",
        "t9": "M2 x 6 low head",
        "t11": "M3 x 25 low button (pod)",
    }
    numbers = dict(re.findall(r'data-id="(t\d+)"><span class="qty">\+?(\d+)</span>', source))
    for tag, hardware in rows.items():
        assert inventory[hardware] == numbers[tag]
    pdf = PdfReader(ROOT / "output/pdf/Shopping-list.pdf")
    assert len(pdf.pages) == 2
    links = {
        a.get_object()["/A"].get("/URI")
        for a in pdf.pages[0].get("/Annots", [])
        if "/A" in a.get_object()
    }
    assert len(links) == 2 and links == set(re.findall('href="(https://[^"]+)"', source))
    for url in links:
        assert url in (ROOT / "README.md").read_text()
    text = pdf.pages[0].extract_text()
    assert "M8" not in text and "M3" in text and "M2" in text


def test_kobra_toolpath_report(meshes):
    """Every released, configured project must have its own current slice report."""
    info = json.loads((ROOT / "sim/print-check.json").read_text())
    ref = json.loads((ROOT / "sim/slice.json").read_text())["plates"]
    projects = {p.stem: p for p in (ROOT / "print/Kobra-X").rglob("*.3mf")}
    assert set(info) == set(ref) == set(projects) == set(LAYOUTS)
    seats = {"03_black_joints": 8, "04_black_claw": 4, "06_white_channels": 20, "04_claw_only": 4}
    for plate, row in info.items():
        assert row["sha256"] == hashlib.sha256(projects[plate].read_bytes()).hexdigest()
        assert row["slicer"].startswith("AnycubicSlicerNext ")
        plan = place(LAYOUTS[plate], meshes)
        assert row["objects"] == len(plan)
        layers = row["layers_per_object"]
        assert {name: len(v) for name, v in layers.items()} == Counter(n for n, _, _ in plan)
        assert row["model_layers"] == sum(sum(ns) for ns in layers.values())
        # At a half-layer boundary the slicer can round up or down.
        for name, counts in layers.items():
            for count in counts:
                assert abs(count * 0.2 - meshes[name].extents[2]) <= 0.105
        assert row["edge_clearance_mm"] >= 2.0
        assert row["bridged_seats"] == seats.get(plate, 0)
        assert row["clear_pilots"] == (4 if plate == "04_black_claw" else 0)
        assert row["grams"] == pytest.approx(ref[plate]["grams"], abs=0.05)
        assert row.get("support_g", 0) == pytest.approx(ref[plate].get("support_g", 0), abs=0.05)
    main = [v for k, v in info.items() if k != "04_claw_only"]
    assert sum(v["objects"] for v in main) == 44
    assert sum(v["bridged_seats"] for v in main) == 32


def test_pilot_obstruction_is_detected():
    from cad.toolpath_check import check_seats, holes

    centres = holes("12_roll_cup", 2.62)
    # Even a long segment with both endpoints outside the hole can plug it.
    clear = [(7.6, 0.42, False, False, -70.0, 0.0, -69.0, 1.0)]
    assert check_seats("12_roll_cup", (0, 0), clear) == 0
    x, y = centres[0]
    blocked = [(0.2, 0.42, False, False, x - 4, y, x + 4, y)]
    with pytest.raises(ValueError, match="Obstructed M3 pilot"):
        check_seats("12_roll_cup", (0, 0), clear + blocked)


def test_packed_queue_matches_reference(parts):
    """No missing repeated part, wrong spool or duplicated optional component."""
    from cad.project_check import check_projects
    from scripts.packed_projects import (
        COMBINED,
        FOLDERS,
        PACKED,
        REPORT,
        plans,
        settings_check,
        totals,
        verify_report,
    )

    layouts, meshes = plans()
    data = json.loads(REPORT.read_text())
    verify_report(data)
    source = json.loads((ROOT / "sim/print-check.json").read_text())
    assert data["standard"] == totals(r for k, r in source.items() if k != "04_claw_only")
    assert data["six_plate"] == totals(
        [v for k, v in data["Packed"].items() if "petg" not in k]
        + list(data["Combine-PETG"].values())
    )
    assert len(PACKED) == 7 and len(COMBINED) == 1
    for group, rows in (("Packed", PACKED), ("Combine-PETG", COMBINED)):
        check_projects(
            ROOT, folder=group, layouts={k: layouts[k] for k in rows}, subset=group != "Packed"
        )
    mass = json.loads((ROOT / "sim/slice.json").read_text())["grams_per_part"]
    for folder, names in FOLDERS.items():
        assert set(data[folder]) == set(names)
        assert {p.stem for p in (ROOT / "print" / folder).glob("*.3mf")} == set(names)
        for name in names:
            row = data[folder][name]
            file = ROOT / "print" / folder / (name + ".3mf")
            assert row["sha256"] == hashlib.sha256(file.read_bytes()).hexdigest()
            assert row["edge_clearance_mm"] >= 7.5
            tr = row["transitions"]
            assert tr["unretracted"] == 0
            if row["objects"] > 1:
                assert row["deposition_gap_mm"] >= 4.0
                assert (
                    tr["min_retraction_mm"]
                    == tr["max_retraction_mm"]
                    == (1.3 if row["material"] == "PLA" else 0.8)
                )
            with ZipFile(file) as z:
                assert z.testzip() is None
                cfg = json.loads(z.read("Metadata/project_settings.config"))
                settings_check(cfg, name)
                assert cfg["wipe"] == ["1"] and cfg["z_hop"] == ["0.4"]
                assert cfg["curr_bed_type"] == "Textured PEI Plate"
                assert int(cfg["nozzle_temperature"][0]) == row["nozzle_c"]
                assert int(cfg["nozzle_temperature_initial_layer"][0]) == row["nozzle_first_c"]
                assert int(cfg["textured_plate_temp"][0]) == row["bed_c"]
                assert not any(k.endswith(".gcode") for k in z.namelist())
            counts = Counter(n for n, _, _ in layouts[name])
            assert counts == {k: len(v) for k, v in row["layers_per_object"].items()}
            assert sum(counts.values()) == row["objects"]
            if folder == "Calibration":
                assert row["grams"] < 1 and tr["count"] >= 40 and row["objects"] == 2
                assert meshes["sample_post"].is_volume
                continue
            for k in counts:
                assert row["material"] in parts[k]["render_color"]
                if row["material"] == "PLA":
                    assert ("white" in name) == (parts[k]["render_color"] == "White PLA")
                assert (k.startswith("00")) == (name == "00_black_fit")
                assert row["grams_per_part"][k] == pytest.approx(mass[k], abs=0.04)
                assert all(
                    abs(h * 0.2 - meshes[k].extents[2]) <= 0.105
                    for h in row["layers_per_object"][k]
                )


def test_all_configured_object_overrides():
    """Check the actual per-instance metadata, including each repeated channel."""
    from cad.print_setup import BRIDGES
    from cad.support_check import SNAPS

    jobs = [
        p
        for folder in ["Packed", "Kobra-X", "Combine-PETG"]
        for p in (ROOT / "print" / folder).rglob("*.3mf")
    ]
    assert len(jobs) == 22
    for path in jobs:
        with ZipFile(path) as z:
            data = ET.fromstring(z.read("Metadata/model_settings.config"))
            cfg = json.loads(z.read("Metadata/project_settings.config"))
            models = data.findall("object")
            index = {
                m.find("part").get("id"): m.find("metadata[@key='name']").get("value")
                for m in models
                if m.find("metadata[@key='name']") is not None
            }
            for obj in models:
                name = index[obj.find("part").get("id")]
                overrides = {p.get("key"): p.get("value") for p in obj.findall("metadata")}
                if name in BRIDGES:
                    assert overrides["bridge_angle"] == str(BRIDGES[name])
                    assert overrides["counterbore_hole_bridging"] == "partiallybridge"
                assert (overrides.get("enable_support", cfg["enable_support"]) == "1") == (
                    name in SNAPS
                )
                if name == "37_hook":
                    (member,) = [
                        key for key in z.namelist() if key.startswith("3D/Objects/37_hook_")
                    ]
                    assert z.read(member).count(b'paint_supports="8"') > 0
                if path.parent.name != "Packed":
                    continue
                fill = overrides.get("sparse_infill_density", cfg["sparse_infill_density"])
                walls = overrides.get("wall_loops", cfg["wall_loops"])
                if name.startswith(("01_", "31_")):
                    assert fill == "20%" and walls == "4"
                elif name.startswith("20_"):
                    assert fill == "15%"
                elif name.startswith("38_"):
                    assert fill == "20%" and walls == "3"
                elif "petg" in path.stem:
                    assert fill == "50%" and walls == "6"
                else:
                    assert fill == "30%" and walls == "4"


def test_assembly_book():
    from scripts.assembly_book import OUTPUT, verify_data
    from scripts.package import check_book

    check_book(OUTPUT.read_bytes())
    with (ROOT / "print/hardware.csv").open() as f:
        stock = {r["item"]: r["quantity"] for r in csv.DictReader(f)}
    assert verify_data() == {
        "M2x6": int(stock["M2 x 6 low head"]),
        "M3x10": int(stock["M3 x 10 low button"]),
        "M3x25": int(stock["M3 x 25 low button"]) + int(stock["M3 x 25 low button (pod)"]),
        "nut": int(stock["M3 hex nuts"]),
        "washer": int(stock["M3 flat washers"]),
        "drive": int(stock["Metal drive discs"]),
        "passive": int(stock["Passive discs and supports"]),
        "retainer": int(stock["Disc centre retainers"]),
        "case": int(stock["Servo case mounting screws"]),
    }


def test_repeat_slice_limits():
    """Island order varies. Counts and any missing retraction remain significant."""
    from scripts.packed_projects import check_paths

    baseline = dict(
        count=1678,
        travel_mm=88460.95,
        long_over_100mm=54,
        min_retraction_mm=1.3,
        max_retraction_mm=1.3,
        unretracted=0,
    )
    check_paths(dict(baseline, travel_mm=88260.52, long_over_100mm=65), baseline)
    for key, bad in (
        ("count", 1677),
        ("travel_mm", 93000),
        ("long_over_100mm", 80),
        ("min_retraction_mm", 0.2),
        ("max_retraction_mm", 1.9),
        ("unretracted", 1),
    ):
        with pytest.raises(AssertionError, match=key):
            check_paths({**baseline, key: bad}, baseline)
