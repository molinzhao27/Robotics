"""Geometric fidelity, 399-part preservation, glove and leak tests for the Contour viewer."""
from __future__ import annotations

import hashlib
import json
import os
import re
import shutil
import struct
import sys
from pathlib import Path

import numpy as np
import pytest

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parents[1])]
import build as cbuild  # noqa: E402


def write_mini_glb(path: Path, nodes_spec: list[tuple[str, str, np.ndarray, np.ndarray, str]]):
    """Write a minimal valid binary glTF 2.0 file with (name, link, verts, indices, color_hex)."""
    blob = bytearray()
    buffer_views = []
    accessors = []
    meshes = []
    nodes = []
    materials = []
    mat_map = {}

    def add_view(raw: bytes, target: int) -> int:
        while len(blob) % 4:
            blob.append(0)
        off = len(blob)
        blob.extend(raw)
        buffer_views.append(dict(buffer=0, byteOffset=off, byteLength=len(raw), target=target))
        return len(buffer_views) - 1

    for name, link, v, idx, color in nodes_spec:
        if color not in mat_map:
            mat_map[color] = len(materials)
            materials.append(dict(name=color, pbrMetallicRoughness=dict(baseColorFactor=[0.5, 0.5, 0.5, 1.0])))
        v32 = np.asarray(v, dtype="<f4")
        i32 = np.asarray(idx, dtype="<u4").ravel()
        bv_v = add_view(v32.tobytes(), 34962)
        bv_i = add_view(i32.tobytes(), 34963)
        acc_v = len(accessors)
        accessors.append(dict(bufferView=bv_v, componentType=5126, count=len(v32), type="VEC3",
                              min=v32.min(0).tolist(), max=v32.max(0).tolist()))
        acc_i = len(accessors)
        accessors.append(dict(bufferView=bv_i, componentType=5125, count=len(i32), type="SCALAR"))
        m_idx = len(meshes)
        meshes.append(dict(primitives=[dict(attributes=dict(POSITION=acc_v), indices=acc_i, material=mat_map[color])]))
        nodes.append(dict(name=name, mesh=m_idx, extras=dict(link=link)))

    while len(blob) % 4:
        blob.append(0)
    gltf = dict(asset=dict(version="2.0"), scene=0, scenes=[dict(nodes=list(range(len(nodes))))],
                nodes=nodes, meshes=meshes, materials=materials, accessors=accessors,
                bufferViews=buffer_views, buffers=[dict(byteLength=len(blob))])
    jbytes = json.dumps(gltf, separators=(",", ":")).encode("utf-8")
    while len(jbytes) % 4:
        jbytes += b" "
    total = 12 + 8 + len(jbytes) + 8 + len(blob)
    raw = struct.pack("<4sII", b"glTF", 2, total)
    raw += struct.pack("<I4s", len(jbytes), b"JSON") + jbytes
    raw += struct.pack("<I4s", len(blob), b"BIN\x00") + bytes(blob)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(raw)


def box_mesh(size=(10.0, 20.0, 6.0), offset=(0.0, 0.0, 0.0)):
    v = np.array([[x, y, z] for x in (0, 1) for y in (0, 1) for z in (0, 1)], dtype=float) * size + offset
    quads = [(0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3)]
    idx = np.array([t for a, b, c, d in quads for t in ((a, b, c), (a, c, d))], dtype=np.int64)
    return v, idx


def test_build_synthetic_contour_with_envelopes(tmp_path):
    from contour.layout import frames as CF

    v_palm, i_box = box_mesh((40, 50, 12), (-20, 0, -6))
    v_finger, _ = box_mesh((10, 25, 8), (-5, 70, -4))
    v_pcb, _ = box_mesh((46, 30, 1.2), (-23, 10, 8))

    d_grace = CF.delta("graceful")["index_mcp"]
    v_finger_g = v_finger @ d_grace[:3, :3].T + d_grace[:3, 3]

    glb_dir = tmp_path / "glb"
    write_mini_glb(glb_dir / "contour_fork_revision_neutral.glb", [
        ("palm_frame", "palm", v_palm, i_box, "#23282B"),
        ("metal_index_prox", "index_mcp", v_finger, i_box, "#C9CBCA"),
        ("pcb", "palm", v_pcb, i_box, "#1D5F63"),
    ])
    write_mini_glb(glb_dir / "contour_fork_revision_graceful.glb", [
        ("palm_frame", "palm", v_palm, i_box, "#23282B"),
        ("metal_index_prox", "index_mcp", v_finger_g, i_box, "#C9CBCA"),
        ("pcb", "palm", v_pcb, i_box, "#1D5F63"),
    ])
    write_mini_glb(glb_dir / "contour_fork_revision_pinch_index.glb", [
        ("palm_frame", "palm", v_palm, i_box, "#23282B"),
        ("metal_index_prox", "index_mcp", v_finger_g, i_box, "#C9CBCA"),
        ("pcb", "palm", v_pcb, i_box, "#1D5F63"),
    ])

    env_json = tmp_path / "envelopes.json"
    env_json.write_text(json.dumps(dict(
        role_policy="Unmeasured reference keepout envelopes",
        envelopes=[dict(glb_name="pcb", step_name="ref_env_pcb", role="reference_envelope",
                        kind="pcb_keepout", analytic_vol_mm3=1656.0, note="Unmeasured PCB keepout")],
    )))

    out_html = tmp_path / "out.html"
    res = cbuild.build(glb_dir, out_html, None, env_json)
    assert res["parts"] == 3 and res["envelopes"] == 1
    assert res["poses"]["graceful"]["reused"] == 3 and res["poses"]["graceful"]["overrides"] == 0
    assert res["worst_bbox_err_mm"] < 0.01

    text = out_html.read_text(encoding="utf-8")
    spec = json.loads(text.split('id="spec">')[1].split("</script>")[0])
    assert spec["poses"]["pinch_index"]["name"] == "Pinch approach"
    assert "4.51 mm" in spec["poses"]["pinch_index"]["line"]
    assert spec["glove"] is None and spec["glove_poses"] == []
    # No personal paths or external network URLs outside license text
    without_lic = text.split('<template id="licenses">')[0] + text.split("</template>", 1)[1]
    assert str(Path.home()) not in without_lic
    assert str(tmp_path) not in without_lic
    assert not re.search(r'(?:src|href)=["\']https?://', without_lic, re.I)


def one_part(folder, prefix):
    v, i = box_mesh()
    write_mini_glb(folder / f"{prefix}neutral.glb", [("palm_frame", "palm", v, i, "#23282B")])
    write_mini_glb(folder / f"{prefix}pinch_index.glb", [("palm_frame", "palm", v, i, "#23282B")])


def test_versions_never_mix(tmp_path):
    lists = dict(v42="bom_399_verified.json", fitted="bom_fitted_399.json", fork="bom_fork_revision_399.json")
    for name in lists.values():
        (tmp_path / name).write_text(json.dumps(dict(all_399_parts=[dict(name="palm_frame", material=name)])))
    prefixes = {e["id"]: prefix for prefix, e in cbuild.EDITIONS.items()}
    gap = dict(v42="4.52", fork="4.51")  # nobody has measured the fitted one
    for edition, prefix in prefixes.items():
        one_part(tmp_path / edition, prefix)
        out = tmp_path / f"{edition}.html"
        assert cbuild.build(tmp_path / edition, out, tmp_path / lists[edition])["edition"] == edition
        spec = json.loads(out.read_text().split('id="spec">')[1].split("</script>")[0])
        assert spec["edition"]["id"] == edition and spec["parts"][0]["mat"] == lists[edition]
        line = spec["poses"]["pinch_index"]["line"]
        assert "not a closed grip" in line.lower()
        assert {g for g in ("4.51", "4.52") if g in line} == ({gap[edition]} if edition in gap else set())
        for other in lists.keys() - {edition}:
            with pytest.raises(cbuild.Rejected, match="not the parts list"):
                cbuild.build(tmp_path / edition, out, tmp_path / lists[other])
        if edition != "fork":
            with pytest.raises(cbuild.Rejected, match="revised fork only"):
                cbuild.build(tmp_path / edition, out, glove=tmp_path)
    one_part(tmp_path / "v42", "contour_fork_revision_")
    with pytest.raises(cbuild.Rejected, match="only one"):
        cbuild.build(tmp_path / "v42", tmp_path / "x.html")


FINGERS = ("index", "middle", "ring", "little")
FITTED = ("neutral", "graceful")


def glove_case(tmp_path: Path) -> tuple[Path, Path]:
    """A five fingered block hand in three poses, with a glove made for two of them."""
    hand_dir, glove = tmp_path / "hand", tmp_path / "glove"
    v, i = box_mesh((60, 60, 12), (-30, 0, -6))
    parts = [("palm_frame", "palm", v, i, "#23282B")]
    nails = []
    for k, d in enumerate((*FINGERS, "thumb")):
        at = (-26 + 14 * k, 70, -4) if d != "thumb" else (-50, 30, -4)
        name = "thumb_ip_pad" if d == "thumb" else f"metal_{d}_distal_tip"
        parts.append((name, "", box_mesh((10, 20, 8), at)[0], i, "#F2F1EC"))
        nails.append((f"contour_nail_{d}", box_mesh((8, 10, .5), (at[0] + 1, at[1] + 9, 5))[0]))
    skin = ("contour_cover_shell", box_mesh((104, 96, 16), (-52, -2, -8))[0])
    for pose in (*FITTED, "fist"):
        write_mini_glb(hand_dir / f"contour_fork_revision_{pose}.glb", parts)
    for pose in FITTED:
        hand_glb = hand_dir / f"contour_fork_revision_{pose}.glb"
        cover = glove / "glb" / f"contour_glove_{pose}_cover_only.glb"
        write_mini_glb(cover, [(n, "", np.c_[w[:, 0], w[:, 2], -w[:, 1]] / 1000, i, "#F2F1EC") for n, w in (skin, *nails)])
        write_records(glove, pose, hand_glb, [
            dict(name=n, triangles=len(i), bounds_mm=[w.min(0).tolist(), w.max(0).tolist()]) for n, w in (skin, *nails)])
    return hand_dir, glove


def write_records(glove, pose, hand_glb, nodes):
    names = [p["name"] for p in cbuild.read_glb(hand_glb)]
    cover = glove / "glb" / f"contour_glove_{pose}_cover_only.glb"
    sha = lambda f: hashlib.sha256(f.read_bytes()).hexdigest()  # noqa: E731
    (glove / f"registration_{pose}.json").write_text(json.dumps(dict(
        schema=cbuild.GLOVE_REG, pose=pose, files={cover.name: sha(cover)},
        hand=dict(sha256=sha(hand_glb), nodes=len(names)), added_nodes=nodes)))
    (glove / f"check_{pose}.json").write_text(json.dumps(dict(
        pose=pose, checks=dict(closed=True, clear=True), hard_parts=len(names),
        gap_by_part_mm={n: .064 if n == "thumb_ip_pad" else .5 for n in names},
        tightest=[dict(part="thumb_ip_pad", at=[-45, 40, 4])],
        walls=dict(wall_min_mm=.26, wall_median_mm=.5))))


def edit(path, change):
    data = json.loads(path.read_text())
    change(data)
    path.write_text(json.dumps(data))


def test_glove_is_added_only_in_its_fitted_poses(tmp_path):
    hand, glove = glove_case(tmp_path)
    res = cbuild.build(hand, tmp_path / "out.html", glove=glove)
    text = (tmp_path / "out.html").read_text()
    spec = json.loads(text.split('id="spec">')[1].split("</script>")[0])
    assert spec["glove_poses"] == ["neutral", "graceful"] and "fist" in spec["pose_order"]
    assert spec["glove"]["poses"].keys() == set(FITTED)
    # The front page looks for this exact run of text before it offers the glove.
    assert re.search(r'"schema":"hand20.contour.viewer.v1","edition":\{"id":"fork"[^}]*\},"glove_poses":\["neutral"', text)
    # The hand's own parts list is untouched by the glove.
    assert res["parts"] == len(spec["parts"]) == 6 and not any("cover" in p["n"] or "nail" in p["n"] for p in spec["parts"])
    for pose in FITTED:
        fit = spec["glove"]["poses"][pose]
        assert [p["f"] for p in fit["parts"]].count("knit") == 1 and len(fit["parts"]) == 6
        assert fit["touch"] == [dict(n="thumb_ip_pad", mm=.064, at=[-45, 40, 4])] and fit["ball"] is not None
        assert text.count(f'id="geo-{fit["chunk"]}"') == 1
        for nail in fit["nails"].values():
            assert np.allclose(nail["n"], (0, 0, 1), atol=1e-6) and nail["s"][0] > .99
    assert str(tmp_path) not in text
    cbuild.build(hand, tmp_path / "out.html", glove=glove, unconfirmed=["graceful"])
    spec = json.loads((tmp_path / "out.html").read_text().split('id="spec">')[1].split("</script>")[0])
    assert spec["glove_poses"] == list(FITTED) and spec["glove_unconfirmed"] == ["graceful"]
    assert [spec["glove"]["poses"][p]["confirmed"] for p in FITTED] == [True, False]
    with pytest.raises(cbuild.Rejected, match="without a glove"):
        cbuild.build(hand, tmp_path / "out.html", glove=glove, unconfirmed=["wave"])


def wrong_hand(hand, glove):
    v, i = box_mesh((60, 60, 13), (-30, 0, -6))
    parts = [(p["name"], "", p["v"], i, "#F2F1EC") for p in cbuild.read_glb(hand / "contour_fork_revision_graceful.glb")]
    write_mini_glb(hand / "contour_fork_revision_graceful.glb", [("palm_frame", "palm", v, i, "#23282B"), *parts[1:]])


def moved_skin(hand, glove):
    """Same file, but the record says the skin belongs 1 mm further along."""
    def change(r):
        r["added_nodes"][0]["bounds_mm"] = (np.array(r["added_nodes"][0]["bounds_mm"]) + 1).tolist()
    edit(glove / "registration_graceful.json", change)


def swapped_poses(hand, glove):
    a, b = (glove / "glb" / f"contour_glove_{p}_cover_only.glb" for p in FITTED)
    a.write_bytes(b.read_bytes() + b"\0\0\0\0")


def dropped_nail(hand, glove):
    cover = glove / "glb" / "contour_glove_graceful_cover_only.glb"
    v, i = box_mesh()
    write_mini_glb(cover, [("contour_cover_shell", "", v / 1000, i, "#F2F1EC")])
    edit(glove / "registration_graceful.json", lambda r: r["files"].update({cover.name: hashlib.sha256(cover.read_bytes()).hexdigest()}))


@pytest.mark.parametrize("spoil,why", [
    (lambda h, g: shutil.rmtree(g / "glb") or [f.unlink() for f in g.glob("*.json")], "no fitted glove here"),
    (lambda h, g: (g / "glb/contour_glove_graceful_cover_only.glb").unlink(), "is missing"),
    (lambda h, g: (g / "registration_graceful.json").unlink(), "is missing"),
    (lambda h, g: (g / "check_graceful.json").unlink(), "is missing"),
    (lambda h, g: (h / "contour_fork_revision_graceful.glb").unlink(), "no such pose"),
    (lambda h, g: shutil.copy(g / "registration_neutral.json", g / "registration_graceful.json"), "another pose"),
    (swapped_poses, "not the registered file"),
    (wrong_hand, "fitted to another hand"),
    (lambda h, g: edit(g / "check_graceful.json", lambda c: c["checks"].update(clear=False)), "not every fit check"),
    (lambda h, g: edit(g / "check_graceful.json", lambda c: c.update(checks={})), "not every fit check"),
    (lambda h, g: edit(g / "check_graceful.json", lambda c: c["gap_by_part_mm"].pop("palm_frame")), "other parts"),
    (dropped_nail, "one skin and five nails"),
    (moved_skin, "not where it was registered"),
    (lambda h, g: edit(g / "check_graceful.json", lambda c: c.update(tightest=[])), "no place given"),
    (lambda h, g: edit(g / "check_graceful.json", lambda c: c["tightest"][0].update(at=[0, 0, 0])), "no place given"),
])
def test_a_wrong_glove_stops_the_build(tmp_path, spoil, why):
    hand, glove = glove_case(tmp_path)
    spoil(hand, glove)
    with pytest.raises(cbuild.Rejected, match=why):
        cbuild.build(hand, tmp_path / "out.html", glove=glove)
    assert not (tmp_path / "out.html").exists()


def test_each_part_keeps_its_own_units(tmp_path):
    """The fitted export stores most parts in mm under a scaling node, and four tips in metres."""
    v, i = box_mesh((10, 20, 6), (3, 40, -5))
    metres = np.c_[v[:, 0], v[:, 2], -v[:, 1]] / 1000
    path = tmp_path / "contour_fitted_neutral.glb"
    write_mini_glb(path, [("palm_frame", "palm", v, i, "#23282B"), ("metal_index_distal_tip", "", metres, i, "#2D3136")])
    raw = path.read_bytes()
    n = struct.unpack("<I", raw[12:16])[0]
    g = json.loads(raw[20:20 + n])
    g["nodes"][0]["matrix"] = [.001, 0, 0, 0, 0, 0, -.001, 0, 0, .001, 0, 0, 0, 0, 0, 1]
    text = json.dumps(g).encode()
    text += b" " * (-len(text) % 4)
    path.write_bytes(raw[:8] + struct.pack("<II4s", 20 + len(text) + len(raw) - 20 - n, len(text), b"JSON") + text + raw[20 + n:])
    for part in cbuild.read_glb(path):
        assert np.allclose(part["v"], v, atol=1e-4), part["name"]
    write_mini_glb(path, [("metal_index_distal_tip", "", metres, i, "#2D3136")])
    with pytest.raises(cbuild.Rejected, match="units are wrong"):
        cbuild.read_glb(path)


@pytest.mark.parametrize("name,layer,material,cad,finish,shown", [
    ("gear_index_mcp_pinion", "transmission", "Hardened alloy steel (assumed)", "#C79A4B", "metal", "#8F9599"),
    ("c03_index_strand_D", "transmission", "0.45mm bare 316 SS 7x19 (Carl Stahl)", "#1F77B4", "metal", "#B9BDBE"),
    ("rod_retained_index", "transmission", "7075-T6 aluminum (assumed)", "#C79A4B", "metal", "#C9CBCA"),
    ("metal_index_mcp_bush_n", "structure", "PTFE-composite wrapped bronze (SKF)", "#B8844A", "bronze", "#B8844A"),
    ("palm_frame", "structure", "PETG (prototype)", "#F2F1EC", "shell", "#F2F1EC"),
])
def test_parts_look_like_their_listed_material(name, layer, material, cad, finish, shown):
    assert cbuild.surface(cad, layer, name, dict(material=material)) == (finish, shown)


def test_names_are_readable():
    assert cbuild.readable("metal_little_pip_ear_screw_0") == "Little middle joint drive ear screw 1"
    assert cbuild.readable("metal_middle_middle_body") == "Middle centre link"
    assert cbuild.readable("c03_ring_strand_P") == "Ring cable, palm side"
    assert cbuild.readable("rod_retained_index") == "Index spread rod"
    assert cbuild.classify_layer("metal_index_mcp_motor", {}, False) == "drives"
    assert cbuild.readable("plug_J10") == "Plug J10, reference"


def test_real_contour_glb_fidelity_when_snapshot_present():
    """CONTOUR_GLB_DIR is the v4.2 folder. CONTOUR_FORK_DIR and CONTOUR_FITTED_DIR are optional."""
    env_dir = os.environ.get("CONTOUR_GLB_DIR")
    if not env_dir:
        pytest.skip("set CONTOUR_GLB_DIR to run real GLB snapshot fidelity check")
    snap = Path(env_dir)
    if not (snap / "contour_v42_neutral.glb").is_file():
        pytest.skip("contour_v42_neutral.glb not found in CONTOUR_GLB_DIR")
    parts = cbuild.read_glb(snap / "contour_v42_neutral.glb")
    assert len(parts) == 399
    assert len({p["name"] for p in parts}) == 399
    assert any(p["name"] == "palm_frame" for p in parts)
    assert any(p["name"] == "pcb" for p in parts)
    assert len({cbuild.readable(p["name"]) for p in parts}) == 399, "two parts share a readable name"
    fingers = ("index", "middle", "ring", "little")
    for variable, prefix, swapped in (("CONTOUR_FITTED_DIR", "contour_fitted_", ("distal_tip",)),
                                      ("CONTOUR_FORK_DIR", "contour_fork_revision_", ("distal_tip", "distal_fork", "tip_screw"))):
        if not os.environ.get(variable):
            continue
        other = {p["name"]: p["v"] for p in cbuild.read_glb(Path(os.environ[variable]) / f"{prefix}neutral.glb")}
        changed = {p["name"] for p in parts if p["v"].shape != other[p["name"]].shape or np.abs(p["v"] - other[p["name"]]).max() > 1e-3}
        assert changed == {f"metal_{d}_{part}" for d in fingers for part in swapped}
        for d in fingers:  # still a fingertip in the same place, not a speck at the origin
            now, was = other[f"metal_{d}_distal_tip"], next(p["v"] for p in parts if p["name"] == f"metal_{d}_distal_tip")
            assert np.abs(now.mean(0) - was.mean(0)).max() < 4 and np.ptp(now, axis=0).min() > 3


def test_real_glove_fits_the_real_hand():
    """CONTOUR_FORK_DIR is the revised fork's GLB folder, CONTOUR_GLOVE_DIR the contour.glove output."""
    fork, glove = os.environ.get("CONTOUR_FORK_DIR"), os.environ.get("CONTOUR_GLOVE_DIR")
    if not fork or not glove:
        pytest.skip("set CONTOUR_FORK_DIR and CONTOUR_GLOVE_DIR")
    poses = ("neutral", "graceful", "rest")
    files = {p: Path(fork) / f"contour_fork_revision_{p}.glb" for p in poses}
    found = cbuild.load_glove(Path(glove), files, {p: cbuild.read_glb(f) for p, f in files.items()})
    assert set(found) == set(poses)
    for pose, fit in found.items():
        assert {t["n"] for t in fit["touch"]} >= {"thumb_ip_pad"} and all(t["mm"] < .1 for t in fit["touch"])
        for d in FINGERS:  # each nail faces the back of its finger, not the palm or the side
            frame = fit["nails"][d]
            assert abs(np.dot(frame["n"], frame["s"])) < 1e-3 and np.linalg.norm(frame["n"]) == pytest.approx(1, abs=1e-3)
