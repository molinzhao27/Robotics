"""Fail-closed unit tests for tools/tip_study."""

from __future__ import annotations

import json
import shutil
import struct
from pathlib import Path

import numpy as np
import pytest

from tools.tip_study.core import (
    ALLOWED_TIP_PARTS,
    BARE_GUARD_SCREW_SPEC,
    GRAPHITE_TIP_PARTS,
    GUARD_SCREW_IDS,
    PLATE_GUARD_SCREW_SPEC,
    SATIN_NAIL_PARTS,
    Z_UP,
    _read_glb,
    _write_glb,
    build_tip_study,
)


def _cube_node(offset_mm=(0.0, 0.0, 0.0)):
    v = np.array([
        [0, 0, 0], [1, 0, 0], [1, 1, 0], [0, 1, 0],
        [0, 0, 1], [1, 0, 1], [1, 1, 1], [0, 1, 1],
    ], dtype="<f4") * 0.005
    idx = np.array([
        [0, 1, 2], [0, 2, 3], [4, 6, 5], [4, 7, 6],
        [0, 4, 5], [0, 5, 1], [2, 6, 7], [2, 7, 3],
        [0, 3, 7], [0, 7, 4], [1, 5, 6], [1, 6, 2],
    ], dtype="<u4")
    T = np.eye(4)
    T[:3, 3] = np.array(offset_mm) * 1e-3
    return {
        "positions": v,
        "indices": idx,
        "matrix_gltf": np.linalg.inv(Z_UP) @ T,
        "world_cad": T,
    }


def _make_export(folder: Path, variant: str, part_specs: list[tuple[str, str, tuple]], *, pose="neutral", skel="abc", diag=False):
    folder.mkdir(parents=True, exist_ok=True)
    glb_parts = []
    rows = []
    for name, group, off in part_specs:
        nd = _cube_node(off)
        mat = {"name": "#CCCCCC", "pbrMetallicRoughness": {"baseColorFactor": [0.8, 0.8, 0.8, 1.0], "metallicFactor": 0.1, "roughnessFactor": 0.6}}
        glb_parts.append((name, nd, mat))
        v = nd["positions"] @ nd["world_cad"][:3, :3].T + nd["world_cad"][:3, 3]
        box = (np.array([v.min(0), v.max(0)]) * 1e3).tolist()
        rows.append({
            "name": name,
            "group": group,
            "link": "palm",
            "process": "print",
            "material": "PETG",
            "color": "#CCCCCC",
            "sku": None,
            "meta": {},
            "solids": 1,
            "triangles": len(nd["indices"]),
            "volume_mm3": 125.0,
            "center_mm": [off[0] + 2.5, off[1] + 2.5, off[2] + 2.5],
            "bounds_mm": box,
            "world_from_stl": np.eye(4).tolist(),
            "stl_sha256": f"sha_{name}",
        })
    _write_glb(folder / "assembly.glb", glb_parts)
    manifest = {
        "schema": "hand20.export.v1",
        "profile": "slim",
        "variant": variant,
        "pose": pose,
        "module": "all",
        "diagnostic": diag,
        "errors": [],
        "skeleton_sha256": skel,
        "joint_degrees": {"index_mcp": 0.0},
        "glb": "assembly.glb",
        "parts": rows,
    }
    (folder / "manifest.json").write_text(json.dumps(manifest))


def _pair(tmp_path: Path):
    base = [("palm_frame", "palm", (0, 0, 0)), ("palm_guard", "palm", (10, 0, 0))]
    tips = [(n, "mechanical", (20 + i * 6, 0, 0)) for i, n in enumerate((*GRAPHITE_TIP_PARTS, *SATIN_NAIL_PARTS))]
    excluded = [("plate_shield", "mechanical", (0, 20, 0)), ("plate_palm", "mechanical", (10, 20, 0))]
    _make_export(tmp_path / "mech", "mechanism", base)
    _make_export(tmp_path / "plate", "mechanical", [*base, *tips, *excluded])
    return tmp_path / "mech", tmp_path / "plate"


def test_valid_tip_study_excludes_plate_guards_and_overrides_palette(tmp_path):
    mech, plate = _pair(tmp_path)
    report = build_tip_study(mech, plate, tmp_path / "out", name="test_study", strict_stl_hash=True)
    assert report["output"]["total_parts"] == 12
    assert report["output"]["mechanism_parts"] == 2
    assert report["output"]["tip_parts"] == 10
    assert report["identity_check"]["excluded_plate_parts"] == ["plate_palm", "plate_shield"]
    _, _, nodes = _read_glb((tmp_path / "out/test_study.glb").read_bytes())
    assert set(nodes) == {"palm_frame", "palm_guard", *ALLOWED_TIP_PARTS}
    assert "plate_shield" not in nodes and "plate_palm" not in nodes
    assert nodes["plate_middle_dip_cup"]["material"]["name"] == "tip_study_graphite_tip"
    assert nodes["plate_middle_dip_nail"]["material"]["name"] == "tip_study_satin_nail"
    assert nodes["palm_guard"]["material"]["name"] == "#CCCCCC"


def test_rejects_mismatched_pose_skeleton_or_diagnostic(tmp_path):
    mech, plate = _pair(tmp_path)
    mpath = plate / "manifest.json"
    orig = json.loads(mpath.read_text())
    for patch, msg in (
        ({"pose": "hero"}, "disagree on pose"),
        ({"skeleton_sha256": "deadbeef"}, "disagree on skeleton_sha256"),
        ({"diagnostic": True}, "diagnostic export"),
    ):
        mpath.write_text(json.dumps({**orig, **patch}))
        with pytest.raises(ValueError, match=msg):
            build_tip_study(mech, plate, tmp_path / "out")


def test_rejects_base_hardware_drift_and_strict_stl_mismatch(tmp_path):
    mech, plate = _pair(tmp_path)
    mpath = plate / "manifest.json"
    orig = json.loads(mpath.read_text())
    # Drift volume on palm_guard -> must fail closed
    tampered = json.loads(json.dumps(orig))
    tampered["parts"][1]["volume_mm3"] += 0.5
    mpath.write_text(json.dumps(tampered))
    with pytest.raises(ValueError, match="palm_guard: volume differs"):
        build_tip_study(mech, plate, tmp_path / "out")
    # Different STL hash -> allowed without strict flag, refused with strict_stl_hash=True
    tampered2 = json.loads(json.dumps(orig))
    tampered2["parts"][1]["stl_sha256"] = "other_hash"
    mpath.write_text(json.dumps(tampered2))
    rep = build_tip_study(mech, plate, tmp_path / "out2", strict_stl_hash=False)
    assert rep["identity_check"]["exact_stl_sha256_matches"] == 1
    with pytest.raises(ValueError, match="STL digest differs"):
        build_tip_study(mech, plate, tmp_path / "out3", strict_stl_hash=True)


def _pair_with_guard_swap(tmp_path: Path, swap_count: int = 4, include_shield: bool = True):
    base = [("palm_frame", "palm", (0, 0, 0)), ("palm_guard", "palm", (10, 0, 0))]
    guards = [(g, "palm", (0, 10 + i * 6, 0)) for i, g in enumerate(GUARD_SCREW_IDS)]
    tips = [(n, "mechanical", (20 + i * 6, 0, 0)) for i, n in enumerate((*GRAPHITE_TIP_PARTS, *SATIN_NAIL_PARTS))]
    excluded = [("plate_palm", "mechanical", (10, 20, 0))]
    if include_shield:
        excluded.append(("plate_shield", "mechanical", (0, 20, 0)))
    _make_export(tmp_path / "mech", "mechanism", [*base, *guards])
    _make_export(tmp_path / "plate", "mechanical", [*base, *guards, *tips, *excluded])

    for folder, is_plate in ((tmp_path / "mech", False), (tmp_path / "plate", True)):
        mp = folder / "manifest.json"
        data = json.loads(mp.read_text())
        for row in data["parts"]:
            if row["name"] in GUARD_SCREW_IDS:
                idx = GUARD_SCREW_IDS.index(row["name"])
                if is_plate and idx < swap_count:
                    row.update(process="buy", material="Steel", sku=PLATE_GUARD_SCREW_SPEC["sku"],
                               volume_mm3=27.08, stl_sha256=f"sha_m2x8_{row['name']}",
                               meta={"sku": PLATE_GUARD_SCREW_SPEC["sku"], "grip_mm": 3.9,
                                     "replaces": "ISO 14581 M2x6"})
                else:
                    row.update(process="buy", material="Steel", sku=BARE_GUARD_SCREW_SPEC["sku"],
                               volume_mm3=20.80,
                               meta={"sku": BARE_GUARD_SCREW_SPEC["sku"], "grip_mm": 1.9})
        mp.write_text(json.dumps(data))
    return tmp_path / "mech", tmp_path / "plate"


def test_accepts_exact_four_plate_guard_screw_swap_and_retains_bare_m2x6(tmp_path):
    mech, plate = _pair_with_guard_swap(tmp_path, swap_count=4, include_shield=True)
    rep = build_tip_study(mech, plate, tmp_path / "out", strict_stl_hash=True)
    ident = rep["identity_check"]
    assert ident["excluded_plate_guard_screw_swaps"] == list(GUARD_SCREW_IDS)
    assert ident["retained_bare_guard_screws"] == list(GUARD_SCREW_IDS)
    assert ident["remaining_bare_parts_verified"] == 2
    assert rep["output"]["mechanism_parts"] == 6
    assert rep["output"]["total_parts"] == 16


def test_rejects_incomplete_swap_missing_shield_wrong_spec_and_non_guard_swap(tmp_path):
    # Incomplete swap (only 3 of 4)
    mech, plate = _pair_with_guard_swap(tmp_path / "c1", swap_count=3, include_shield=True)
    with pytest.raises(ValueError, match="incomplete or mixed Plate guard screw swap"):
        build_tip_study(mech, plate, tmp_path / "o1")

    # Swap without plate_shield
    mech2, plate2 = _pair_with_guard_swap(tmp_path / "c2", swap_count=4, include_shield=False)
    with pytest.raises(ValueError, match="refused without plate_shield"):
        build_tip_study(mech2, plate2, tmp_path / "o2")

    # Wrong Plate guard screw SKU / spec (e.g., M2x10 instead of ISO 14581 M2x8)
    mech3, plate3 = _pair_with_guard_swap(tmp_path / "c3", swap_count=4, include_shield=True)
    mp3 = plate3 / "manifest.json"
    d3 = json.loads(mp3.read_text())
    for r in d3["parts"]:
        if r["name"] == "palm_guard_1_screw":
            r["sku"] = "ISO 14581 M2x10"
            r["meta"]["sku"] = "ISO 14581 M2x10"
    mp3.write_text(json.dumps(d3))
    with pytest.raises(ValueError, match="unexpected Plate guard screw spec"):
        build_tip_study(mech3, plate3, tmp_path / "o3")

    # Non-guard part SKU substitution must fail closed
    mech4, plate4 = _pair_with_guard_swap(tmp_path / "c4", swap_count=4, include_shield=True)
    mp4 = plate4 / "manifest.json"
    d4 = json.loads(mp4.read_text())
    for r in d4["parts"]:
        if r["name"] == "palm_guard":
            r["sku"] = "TAMPERED"
    mp4.write_text(json.dumps(d4))
    with pytest.raises(ValueError, match="base hardware mismatch on palm_guard: sku differs"):
        build_tip_study(mech4, plate4, tmp_path / "o4")


def test_cover_only_triage_opt_in_and_strict_rejection(tmp_path):
    base = [("palm_frame", "palm", (0, 0, 0)), ("palm_guard", "palm", (10, 0, 0))]
    tips = [(n, "mechanical", (20 + i * 6, 0, 0)) for i, n in enumerate((*GRAPHITE_TIP_PARTS, *SATIN_NAIL_PARTS))]
    excluded = [("plate_shield", "mechanical", (0, 20, 0))]
    _make_export(tmp_path / "mech", "mechanism", base)
    _make_export(tmp_path / "plate_cover", "mechanical", [*tips, *excluded])
    mp = tmp_path / "plate_cover/manifest.json"
    d = json.loads(mp.read_text())
    d["module"] = "mechanical"
    d["modules"] = ["mechanical"]
    d["world_from_body"] = {"palm": np.eye(4).tolist()}
    mp.write_text(json.dumps(d))
    mm = tmp_path / "mech/manifest.json"
    dm = json.loads(mm.read_text())
    dm["world_from_body"] = {"palm": np.eye(4).tolist()}
    mm.write_text(json.dumps(dm))

    # Refused by default (requires module='all')
    with pytest.raises(ValueError, match="not a full module='all' export"):
        build_tip_study(tmp_path / "mech", tmp_path / "plate_cover", tmp_path / "o1")
    # Refused with --strict-stl-hash even when allow_cover_only=True
    with pytest.raises(ValueError, match="requires a full module='all'"):
        build_tip_study(tmp_path / "mech", tmp_path / "plate_cover", tmp_path / "o2",
                        allow_cover_only=True, strict_stl_hash=True)
    # Accepted with allow_cover_only=True and recorded as cover_only_triage
    rep = build_tip_study(tmp_path / "mech", tmp_path / "plate_cover", tmp_path / "o3",
                          allow_cover_only=True)
    assert rep["identity_check"]["mode"] == "cover_only_triage"
    assert rep["study_labels"]["study_exposed"] is True
    assert rep["study_labels"]["no_clearance_claims"] is True
    assert rep["output"]["total_parts"] == 12
