"""Studio rules that need no Blender: finishes, dressing a cover on hardware, reading Contour."""

import hashlib
import importlib
import itertools
import json
import os
import struct
import subprocess
import sys
import types
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "render"))

import finishes  # noqa: E402
import release  # noqa: E402
import views  # noqa: E402


def row(name, group, process, material, color, **meta):
    return dict(name=name, group=group, process=process, material=material, color=color, link="palm", meta=meta)


@pytest.mark.parametrize("part, finish", [
    # The liner is inside. This one was drawn as woven twill.
    (row("organic_skin", "organic", "cast", "White silicone dip on seamless knit liner, Shore 10A target", "#EFECE7"),
     "silicone"),
    (row("organic_nail_index", "organic", "cast", "Satin warm-white nail plate (thin bonded TPU/PC)", "#F7F4EE",
         render="nail"), "nail"),
    (row("balanced_glove", "balanced", "textile", "White nylon/elastane engineered knit", "#F1F0EC"), "knit"),
    (row("balanced_index_nail", "balanced", "print", "White satin PETG", "#F6F5F2"), "nail"),
    (row("balanced_cuff", "balanced", "print", "White PETG", "#EFF0F1"), "petg"),
    (row("organic_cuff", "organic", "print", "White PETG", "#EFF0F1"), "petg"),
    (row("balanced_index_pad", "balanced", "print", "White TPU 95A", "#E9E8E4"), "grip"),
    (row("balanced_dots_index_pad", "balanced", "cast", "White silicone ink", "#E4E4E0"), "grip"),
    (row("plate_index_mcp_back", "mechanical", "print", "PETG, matte white", "#F0F0ED"), "petg"),
    (row("plate_index_knuckle_petal", "mechanical", "print", "PETG, matte white", "#F0F0ED"), "petg"),
    (row("plate_palm_pad", "mechanical", "print", "PETG, matte white", "#F0F0ED"), "petg"),
    (row("plate_thumb_ip_shell", "mechanical", "print", "TPU 95A, soft warm white", "#E6E5E0"), "tpu"),
    (row("plate_index_dip_cup", "mechanical", "print", "TPU 95A, soft warm white", "#E6E5E0"), "tpu"),
    (row("plate_index_dip_cup", "mechanical", "cast", "Cast elastomer, nominal Shore A 40, soft warm white", "#E6E5E0"),
     "elastomer"),
    (row("plate_index_dip_nail", "mechanical", "print", "PETG, satin warm white", "#F8F7F2"), "petg_nail"),
    (row("palm_board_insulator_1", "palm", "machine", "PET sheet", "#23282B"), "structure"),
    (row("index_dip_link", "finger", "machine", "7075-T6 aluminium", "#23282B"), "anodise"),
    (row("index_mcp_link", "finger", "machine", "17-4PH H900 stainless steel", "#23282B"), "oxide"),
    (row("loom_index_dip", "electronics", "reference", "four loose insulated wires", "#1D5F63"), "flex"),
    (row("cover_x", "balanced", "textile", "anything", "#F1F0EC", render="twill"), "twill"),
])
def test_slim_finish(part, finish):
    assert finishes.classify(part) == finish


def test_cast_cups_are_not_called_tpu():
    cup = row("plate_index_dip_cup", "mechanical", "cast", "Cast elastomer, nominal Shore A 40", "#E6E5E0")
    assert finishes.agrees("elastomer", cup["material"]) and not finishes.agrees("tpu", cup["material"])
    assert finishes.own_colour(cup, "elastomer") == "#E6E5E0" and "elastomer" in finishes.WHITES
    worn, bare = (views.of("whole", look) for look in ("working", "mechanism"))  # the cups change the light only
    assert worn["light"]["key"] < 1 and {**worn, "light": 0} == {**bare, "light": 0}


def test_covers_take_the_cad_colour():
    nail = row("balanced_index_nail", "balanced", "print", "White satin PETG", "#f6f5f2")
    assert finishes.own_colour(nail, finishes.classify(nail)) == "#F6F5F2"
    bone = row("index_dip_link", "finger", "machine", "7075-T6 aluminium", "#23282B")
    assert finishes.own_colour(bone, finishes.classify(bone)) is None
    # The Contour GLB has no intended colours, only a grey the importer fills in.
    assert finishes.own_colour(row("glove_nail_index", "glove", "reference", "", "#808080"), "nail") is None


@pytest.mark.parametrize("name, finish", [
    ("gear_ring_mcp_pinion", "gear"), ("gear_index_pip_bearing", "rotor"), ("c03_index_strand_D", "rope"),
    ("metal_index_mcp_bush_n", "bronze_flat"), ("metal_little_tip_screw", "screw_steel"),
    ("gear_index_mcp_rotor_screws", "screw_steel"), ("metal_middle_carrier_body", "anodise"),
    ("metal_ring_distal_tip", "structure"), ("palm_lid", "shell"), ("rod_retained_index", "anodise"),
    ("gear_index_mcp_hub", "gear"), ("wire_harness_index_dip", "flex"),
    ("thumb_ip_pad", "structure"), ("gear_index_mcp_pinion_shim", "steel"), ("something_new", None),
])
def test_contour_finish(name, finish):
    assert finishes.contour(name) == finish


@pytest.mark.parametrize("name, material, fits", [
    ("palm_frame", "PETG (prototype; PA12-MJF/PETG-CF target)", True),
    ("thumb_ip_pad", "PETG (prototype; PA12-MJF / silicone pad target)", True),
    ("rod_retained_index", "7075-T6 aluminum (assumed)", True),
    ("rod_retained_index", "17-4PH H900 stainless steel (assumed)", False),
    ("gear_index_mcp_hub", "Hardened alloy steel (assumed)", True),
    ("c03_index_strand_D", "0.45mm bare 316 SS 7x19", True),
    ("metal_index_mcp_bush_n", "17-4PH H900 stainless steel (assumed)", False),
])
def test_finish_against_bom(name, material, fits):
    assert finishes.agrees(finishes.contour(name), material) is fits


def test_slim_thumb_pad_keeps_its_own_white():
    pad = row("thumb_ip_pad", "thumb", "cast", "Polyurethane elastomer, nominal Shore A 40", "#F1F0EC")
    assert finishes.classify(pad) == "urethane" and not finishes.recoloured(pad, "urethane")
    assert "urethane" in finishes.WHITES and finishes.agrees("urethane", pad["material"])


def test_white_part_in_graphite_is_declared():
    pad = row("any_pad", "thumb", "cast", "Silicone elastomer", "#F1F0EC")
    assert finishes.classify(pad) == "rubber" and finishes.recoloured(pad, "rubber")
    frame = row("palm_frame", "palm", "print", "PETG", "#23282B")
    assert finishes.classify(frame) == "shell" and not finishes.recoloured(frame, "shell")


def test_whole_views_keep_clear_space():
    for look in views.SKINS + views.BONES:
        for pose in ("neutral", "graceful"):
            whole = views.of("whole", look, pose)
            assert whole["fit"] == "solid" and all(0.06 <= m <= 0.09 for m in whole["margins"])
            assert {a["only"] for a in whole["accents"]} == {"housing", "thumb"}
    signature = views.of("poise", "contour")
    assert views.of("whole", "contour", "graceful")["az"] == signature["az"] != views.of("whole", "contour")["az"]


def test_contour_glove_shows_its_nails():
    for pose in ("graceful", "rest"):  # three-quarter from the back, not the palm side of the bare hand
        assert -90 < views.of("whole", "contour_glove", pose)["az"] < 0
        assert views.of("whole", "contour_glove", pose)["light"]["key"] < 1
    rest, straight = (views.of("arc", "contour_glove", p)["light"]["key"] for p in ("rest", "neutral"))
    assert np.isclose(rest, straight * views.REST_LIGHT["key"])
    assert (views.of("silhouette", "contour_glove")["az"], views.of("arc", "contour_glove")["el"]) == (-90, 0)
    assert "thumb" not in views.of("flex", "mechanism")["digits"] and "digits" not in views.of("flex", "mechanical")


def test_posed_cover_has_a_nail_side_and_a_palm_side():
    for look in release.COVERS:
        assert -90 < views.of("whole", look, "hero")["az"] < 0
        assert views.of("whole_palm", look, "hero")["az"] == views.of("poise", look)["az"]
        assert views.of("tip", look)["light"] == views.WHITE["tip"]["light"]


def test_slate_changes_only_what_it_names():
    for look in views.SKINS + views.BONES:
        for name in ("pair", "whole", "tip"):
            spec = views.of(name, look)
            assert all(views.on(mood, name, spec) == spec for mood in ("night", "studio", "graphite", "detail"))
        pair = views.on("slate", "pair", views.of("pair", look))
        assert (pair["az"], pair["el"], pair["turn"], pair["pitch"]) == (-18, 11, -14, 0.178)
        assert pair["fit"] == "solid" and pair["light"]["key"] < 1
        whole = views.of("whole", look)
        assert views.on("slate", "whole", whole) == whole
    posed = views.of("pair", "mechanism", "hero")  # a posed hand keeps the camera of its pose
    assert views.on("slate", "pair", posed, "hero") == posed
    assert views.VIEWS["closeup"]["mood"] == "slate" and set(views.VIEWS["closeup"]["only"]) == set(views.SKINS)


def test_thumb_light_leaves_white_parts_alone():
    housing = row("wrist", "palm", "print", "PETG", "#23282B")
    metal, white = (row(n, "thumb", "x", "x", "#FFFFFF", digit="thumb") for n in ("thumb_ip_link", "plate_thumb_nail"))
    assert views.helped(housing, "shell") == "housing" and views.helped(metal, "anodise") == "thumb"
    assert not any(views.helped(white, key) for key in finishes.WHITES)
    assert views.helped(row("index_dip_link", "index", "x", "x", "#FFFFFF", digit="index"), "anodise") is None


def test_paper_of_each_set(monkeypatch):
    """Slate has a floor and a slow curve. The other sets keep the paper they always had."""
    for name, parts in (("bpy", {}), ("mathutils", dict(Matrix=np.array, Vector=np.array))):
        stub = types.ModuleType(name)
        vars(stub).update(parts)
        monkeypatch.setitem(sys.modules, name, stub)
    monkeypatch.delitem(sys.modules, "stage", raising=False)
    stage = importlib.import_module("stage")
    monkeypatch.delitem(sys.modules, "stage")
    monkeypatch.setattr(stage, "add_mesh", lambda name, verts, *_: np.array(verts))
    assert all({"floor", "sweep"}.isdisjoint(look) for mood, look in stage.SETS.items() if mood != "slate")
    old, slate = stage.sweep(None, None), stage.sweep(None, None, **stage.SETS["slate"]["sweep"])
    assert len(old) == 2 * 66 and np.allclose(old[0], (-4, -4, 0)) and np.allclose(old[-1], (4, 1.30, 5))
    assert np.allclose(slate[-1], (6, 3.0, 7.6)) and (np.diff(slate[::2, 1:], axis=0) > -1e-9).all()
    assert np.allclose(stage.sweep(None, None, room=1.74)[-1], (4, 1.30 * 1.74, 5))
    wide = stage.sweep(None, None, room=3.0, **stage.SETS["slate"]["sweep"])
    assert np.isclose(wide[-1][1], 3.9)  # a long row still gets its room
    # Between floor and arm face there is a tenth of a millimetre, so the hand stands and does not sink.
    assert 0 < stage.NECK - stage.SETS["slate"]["floor"] < 2e-4


def test_strain_marks_stretched_cloth():
    v = np.array([[0, 0, 0], [1, 0, 0], [0, 1, 0], [9, 9, 9]]) * 1e-3
    f = np.array([[0, 1, 2]])
    assert np.allclose(release.Export.strain(v, f, v * 1e3 + 5), 0)
    pulled = v * 1e3 * (2, 1, 1)
    assert np.allclose(release.Export.strain(v, f, pulled)[[0, 1, 3]], (np.log(2), np.log(2), 0))


def test_every_rule_names_a_finish():
    source = (Path(release.__file__).parent / "materials.py").read_text()
    for key in {k for _, k in finishes.CONTOUR} | set(finishes.WHITE.values()) | finishes.KEYS:
        assert f'"{key}":' in source, key


def test_contour_links():
    assert release.contour_link("gear_index_mcp_bearing") == ("index", "index_spread")  # not the ring finger
    assert release.contour_link("metal_ring_distal_tip") == ("ring", "ring_dip")
    assert release.contour_link("motor_little_spread") == ("little", "palm")
    assert release.contour_link("palm_frame") == (None, "palm")


def glb(parts):
    """Smallest file of the kind trimesh writes: one tetrahedron per named node, {name: offset in mm}."""
    blob, views, accessors, meshes, nodes = b"", [], [], [], []
    for name, at in parts.items():
        v = (np.array([[0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 1]], "<f4") + np.array(at, "<f4"))
        f = np.array([[0, 2, 1], [0, 1, 3], [0, 3, 2], [1, 2, 3]], "<u4")
        for a, kind, shape in ((v, 5126, "VEC3"), (f, 5125, "SCALAR")):
            views.append(dict(buffer=0, byteOffset=len(blob), byteLength=a.nbytes))
            accessors.append(dict(bufferView=len(views) - 1, componentType=kind, type=shape,
                                  count=len(a) if shape == "VEC3" else a.size))
            blob += a.tobytes()
        meshes.append(dict(primitives=[dict(attributes=dict(POSITION=len(accessors) - 2), indices=len(accessors) - 1)]))
        nodes.append(dict(name=name, mesh=len(meshes) - 1,  # mm, Z up, to metres, Y up
                          matrix=[.001, 0, 0, 0, 0, 0, -.001, 0, 0, .001, 0, 0, 0, 0, 0, 1]))
    tree = json.dumps(dict(asset=dict(version="2.0"), scene=0, scenes=[dict(nodes=list(range(len(nodes))))],
                           nodes=nodes, meshes=meshes, accessors=accessors, bufferViews=views,
                           buffers=[dict(byteLength=len(blob))])).encode()
    tree += b" " * (-len(tree) % 4)
    body = struct.pack("<I4s", len(tree), b"JSON") + tree + struct.pack("<I4s", len(blob), b"BIN\0") + blob
    return struct.pack("<4sII", b"glTF", 2, 12 + len(body)) + body


def write(path, variant, module, parts, group, **changes):
    path.mkdir()
    (path / "a.glb").write_bytes(glb(parts))
    rows = [dict(name=n, group=group(n), link="palm", triangles=4,
                 bounds_mm=[list(at), [c + 1 for c in at]]) for n, at in parts.items()]
    manifest = dict(schema=release.SCHEMA, glb="a.glb", variant=variant, module=module, diagnostic=False, errors=[],
                    pose="neutral", skeleton_sha256="s", joint_degrees=dict(index_mcp=0.0), parts=rows)
    (path / "manifest.json").write_text(json.dumps({**manifest, **changes}))
    return release.load(path)


def test_dress(tmp_path):
    hard = write(tmp_path / "h", "mechanical", "all", {"bone": (0, 0, 0), "plate_x": (5, 0, 0)},
                 lambda n: "mechanical" if "plate" in n else "finger")
    glove = write(tmp_path / "g", "balanced", "balanced", {"skin": (0, 0, 9)}, lambda n: "balanced")
    assert glove.incomplete
    worn = release.dress(glove, hard)
    assert set(worn.meshes) == {"bone", "skin"} and not worn.incomplete
    assert [s["glb_sha256"] for s in worn.sources] == [
        hashlib.sha256((tmp_path / d / "a.glb").read_bytes()).hexdigest() for d in "gh"]
    assert [s["shown"] for s in worn.sources] == [1, 1]
    changes = dict(skeleton_sha256="t"), dict(joint_degrees=dict(index_mcp=1.0)), dict(errors=["x"])
    for n, change in enumerate(changes):
        with pytest.raises(ValueError):
            release.dress(glove, write(tmp_path / f"b{n}", "mechanism", "all", {"bone": (0, 0, 0)},
                                       lambda n: "finger", **change))
    with pytest.raises(ValueError):
        release.dress(hard, glove)


def test_fork_revision_is_told_by_its_seat():
    def hand(tip, fork, screw, end=22.7):
        """Same names and same finger length in both hands, as in the real files."""
        spans = dict(distal_tip=(tip, end), distal_fork=(-7.5, fork), tip_screw=(screw, screw + 3))
        return {f"metal_{d}_{part}": (np.array([[0, y, 0] for y in span]) * 1e-3, None, None)
                for d in ("index", "middle", "ring", "little") for part, span in spans.items()}
    new, old = hand(12.85, 17.30, 14.10), hand(16.20, 18.60, 16.25)
    assert release.contour_revision(new) == "fork" and release.contour_revision(old) == "earlier"
    # One old finger, or one missing part, is enough to say no.
    assert release.contour_revision({**new, "metal_ring_distal_fork": old["metal_ring_distal_fork"]}) == "earlier"
    assert release.contour_revision({k: v for k, v in new.items() if k != "metal_little_tip_screw"}) == "earlier"


def test_contour_pose_is_checked(tmp_path, monkeypatch):
    kin = release._contour_frames()
    parts = {f"metal_{d}_distal_tip" if d != "thumb" else "thumb_ip_tip": tuple(p)
             for d, p in kin.tips("rest").items()}
    (tmp_path / "c.glb").write_bytes(glb(parts))
    (tmp_path / "g.glb").write_bytes(glb({**parts, "contour_knit": (0, 0, 0)}))
    bare = release.contour(tmp_path / "c.glb", "rest")
    assert bare.look == "contour" and len(bare.meshes) == 5
    v, _, T = bare.meshes["metal_index_distal_tip"]  # link frame and back lands on the file's coordinates
    assert np.allclose((v @ T[:3, :3].T + T[:3, 3])[0] * 1e3, kin.tips("rest")["index"], atol=1e-3)
    assert bare.title == "contour" and bare.manifest["revision"] == "earlier"
    with pytest.raises(ValueError, match="fork revision only"):
        release.contour(tmp_path / "c.glb", "rest", tmp_path / "g.glb")
    (tmp_path / "fork.json").write_text(json.dumps(dict(schema="contour.fork_revision.bom.v1", all_399_parts=[])))
    with pytest.raises(ValueError, match="another Contour hand"):
        release.contour(tmp_path / "c.glb", "rest", None, tmp_path / "fork.json")
    monkeypatch.setattr(release, "contour_revision", lambda meshes: "fork")
    worn = release.contour(tmp_path / "c.glb", "rest", tmp_path / "g.glb")
    assert worn.title == "contour_glove_fork"
    assert worn.look == "contour_glove" and [s["parts"] for s in worn.sources] == [5, 1]
    assert worn.sources[1]["hardware_repeated_exactly"] == 5
    x, y, z = parts["metal_index_distal_tip"]  # a combined file made on a hand 0.01 mm off is refused
    (tmp_path / "moved.glb").write_bytes(glb({**parts, "metal_index_distal_tip": (x, y, z + 0.01)}))
    with pytest.raises(ValueError, match="built on another hand"):
        release.contour(tmp_path / "c.glb", "rest", tmp_path / "moved.glb")
    listed = [dict(name=n, material="PA12-MJF (assumed)", process="print") for n in parts]
    (tmp_path / "bom.json").write_text(json.dumps(dict(
        all_399_parts=listed, status="HOLD", step_names_that_differ=dict(pcb="ref_env_pcb"))))
    (tmp_path / "short.json").write_text(json.dumps(dict(all_399_parts=listed[1:])))
    known = release.contour(tmp_path / "c.glb", "rest", tmp_path / "g.glb", tmp_path / "bom.json")
    assert {r["material"] for r in known.manifest["parts"]} == {"PA12-MJF (assumed)", ""}  # the glove is not in it
    assert known.sources[0]["bom_status"] == "HOLD" and known.sources[0]["reference_envelopes"] == ["pcb"]
    with pytest.raises(ValueError, match="different parts"):
        release.contour(tmp_path / "c.glb", "rest", None, tmp_path / "short.json")
    with pytest.raises(ValueError, match="not in the fist pose"):
        release.contour(tmp_path / "c.glb", "fist", None, tmp_path / "fork.json")  # the pose is named first


def test_gallery_asks_only_for_views_that_exist():
    script = Path(release.__file__).parent / "gallery.sh"
    names = dict(SLIM="S", HERO="H", FORK="F", GLOVE="G", BOM="B", DRY="1")
    groups = "bare drive hero fork glove pairs seam pearl".split()
    calls = subprocess.run(["sh", str(script), "out", *groups], env={**os.environ, **names},
                           capture_output=True, text=True, check=True).stdout.splitlines()
    assert len(calls) == len(set(calls)) > 30
    for call in map(str.split, calls):
        exported = call[call.index("--export") + 1].split("/")[1] if "--export" in call else None
        look = exported or ("contour_glove" if "--glove" in call else "contour")
        asked = list(itertools.takewhile(lambda w: w[:2] != "--", call[call.index("--views") + 1:]))
        assert asked and all(look in views.VIEWS[v].get("only", views.SKINS + views.BONES) for v in asked)
        assert "thumb" not in call[call.index("--digit"):] if "--digit" in call and asked != ["nail"] else True
