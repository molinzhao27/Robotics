"""Unit and live-CAD tests for qualification.plate_fit (Option C, 31 covers)."""
from __future__ import annotations

import os
import sys
from pathlib import Path

import numpy as np
import pytest
import trimesh

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from qualification.plate_fit import NON_POWERED_LAB_LABEL
from qualification.plate_fit.analyze import (
    CURL_HOLD,
    MCP_PADS,
    PALM_PARTS,
    PLATE_COVERS,
    RESLICE_HOLD,
    RETIRED_PARTS,
    STOCK_PROFILES,
    WIRE_HOLD,
    check_cover_set,
    classify_stock_group,
    qualify_part,
)
from qualification.plate_fit.pack import pack_plate


def _box_mesh(lx: float, ly: float, lz: float) -> trimesh.Trimesh:
    return trimesh.creation.box(extents=[lx, ly, lz])


def test_tpu_never_marked_ace_pro_compatible():
    assert STOCK_PROFILES["petg_white_shell"]["ace_pro_compatible"] is True
    assert STOCK_PROFILES["petg_satin_nail"]["ace_pro_compatible"] is True
    assert STOCK_PROFILES["tpu95a_thumb_cap"]["ace_pro_compatible"] is False
    assert STOCK_PROFILES["tpu_grip_pad"]["ace_pro_compatible"] is False
    assert STOCK_PROFILES["elastomer_fingertip_cup"]["ace_pro_compatible"] is False


def test_thumb_ip_shell_classified_soft_tpu95a_not_petg():
    m = _box_mesh(17.0, 15.0, 3.5)
    pq = qualify_part("plate_thumb_ip_shell", "thumb_ip", "TPU", m, {})
    assert pq.stock_group == "tpu95a_thumb_cap"
    assert pq.ace_pro_compatible is False
    assert pq.verdict == "SUPPLEMENTAL_EXTERNAL_TPU95A_TRIAL"
    assert pq.send_to_linux_now is False
    assert any("soft_tpu95a" in r for r in pq.hold_reasons)


def test_cover_set_is_the_31_option_c_parts():
    assert len(PLATE_COVERS) == 31
    assert [sum(link.startswith(k) for link in PLATE_COVERS.values()) for k in ("palm", "thumb")] == [3, 4]
    assert len(MCP_PADS) == 5 and set(MCP_PADS) <= set(PLATE_COVERS)
    assert not set(RETIRED_PARTS) & set(PLATE_COVERS)
    check_cover_set(dict(PLATE_COVERS))


@pytest.mark.parametrize("change", ["retired", "missing", "extra", "wrong_link"])
def test_cover_set_refuses_any_other_set(change):
    links = dict(PLATE_COVERS)
    if change == "retired":
        links["plate_ring_pip_clamp"] = "ring_pip"
    elif change == "missing":
        del links["plate_little_mcp_clamp"]
    elif change == "extra":
        links["plate_test"] = "palm"
    else:
        links["plate_shield"] = "index_mcp"
    with pytest.raises(ValueError, match=change):
        check_cover_set(links)


def test_retired_pads_cannot_be_qualified():
    for name in RETIRED_PARTS:
        with pytest.raises(ValueError, match="not part of the Option C"):
            qualify_part(name, name[6:-6], "PETG", _box_mesh(14.0, 10.0, 3.0), {})


def test_every_part_carries_its_physical_holds():
    for name, link in PLATE_COVERS.items():
        soft = name.endswith(("_dip_cup", "_grip", "_ip_shell"))
        pq = qualify_part(name, link, "TPU" if soft else "PETG", _box_mesh(15.0, 14.0, 3.0), {})
        assert WIRE_HOLD in pq.hold_reasons, name
        assert (RESLICE_HOLD in pq.hold_reasons) is not name.endswith("_dip_cup"), name
        assert (CURL_HOLD in pq.hold_reasons) is (name in {f"plate_{d}_dip_cup" for d in ("index", "middle", "ring")}), name
        assert len(pq.hold_reasons) >= 3, name
        text = " ".join([pq.verdict, pq.trial_category, pq.attachment_tooling_note, pq.open_check_note, pq.bed_adhesion, pq.support_strategy])
        assert "no_reslice" not in text and "no re-slice" not in text and "print-review86" not in text, name


def test_live_palm_covers_qualify():
    """The three real palm covers from the CAD in this checkout."""
    from slim import mechanical

    parts = {p.name: p for p in mechanical.build_section("palm")}
    assert set(parts) == set(PALM_PARTS)
    for name, part in parts.items():
        verts, faces = part.shape.tessellate(0.02, 0.2)
        mesh = trimesh.Trimesh(np.array([v.toTuple() for v in verts]), np.array(faces))
        pq = qualify_part(name, part.link, str(part.material), mesh, dict(part.meta or {}))
        assert pq.watertight and pq.components == 1, name
        assert pq.palm_cover and pq.verdict == "RESLICE_PALM_COVER"
        assert pq.selected_orientation["bed_contact_mm2"] > 60, name
    assert 60 < part_length(parts["plate_shield"]) < 61.5       # the older shield was 63.9 long


def part_length(part) -> float:
    return part.shape.BoundingBox().ylen


@pytest.mark.skipif("PLATE_FIT_EXPORT" not in os.environ, reason="set PLATE_FIT_EXPORT to a frozen export of all 31 covers")
def test_frozen_export_runs_end_to_end(tmp_path):
    from qualification.plate_fit.cli import run_pipeline

    got = run_pipeline(tmp_path, export_dir=Path(os.environ["PLATE_FIT_EXPORT"]))
    assert got["part_count"] == 31
    assert {p["name"]: p["link"] for p in got["parts"]} == PLATE_COVERS
    assert all(p["watertight"] and p["components"] == 1 for p in got["parts"])
    assert len(list((tmp_path / "transfer").glob("*stl/*.stl"))) == 31
    held = {p["name"] for p in got["parts"] if not p["send_to_linux_now"]}
    assert held == {
        *PALM_PARTS, "plate_thumb_ip_nail", "plate_thumb_ip_shell",
        *(f"plate_{d}_dip_cup" for d in ("index", "middle", "ring", "little")),
    }
    assert got["r120_l8_sources"]["wire_stamp"] == "0ba8aacb2a20a409"
    import json
    plates = json.loads((tmp_path / "kobra_x_plates.json").read_text())["plates"]
    held_placements = {row["name"] for p in plates if not p["send_to_linux_now"] for row in p["placements"]}
    assert held_placements == held
    transfer = json.loads((tmp_path / "transfer" / "transfer_manifest.json").read_text())
    assert {r["name"] for r in transfer["items"] if r["bundle"] != "primary"} == held
    assert all((tmp_path / "transfer" / r["stl"]).exists() for r in transfer["items"])


def test_fingertip_cup_held_for_cast_mold_primary():
    m = _box_mesh(15.0, 14.0, 12.0)
    for mat in ("Cast elastomer, nominal Shore A 40 soft warm white", "TPU"):
        pq = qualify_part("plate_middle_dip_cup", "middle_dip", mat, m, {})
        assert pq.stock_group == "elastomer_fingertip_cup"
        assert pq.ace_pro_compatible is False
        assert pq.mold_recommended is True
        assert pq.verdict == "HOLD_CAST_MOLD"
        assert pq.keeper_tail_probe["feature_type"] == "0.25mm_internal_retention_bead"


def test_load_export_parts_reads_cast_dip_cup_from_reference_via_manifest(tmp_path):
    import json
    from qualification.plate_fit.cli import _cover_meshes, _load_export_parts

    ref_dir = tmp_path / "reference"
    stl_dir = tmp_path / "stl"
    ref_dir.mkdir()
    stl_dir.mkdir()
    _box_mesh(14.0, 13.0, 11.0).export(ref_dir / "plate_middle_dip_cup.stl")
    _box_mesh(11.0, 13.0, 0.7).export(stl_dir / "plate_middle_dip_nail.stl")
    eye = np.eye(4).tolist()
    (tmp_path / "manifest.json").write_text(json.dumps({
        "parts": [
            {
                "name": "plate_middle_dip_cup",
                "group": "mechanical",
                "link": "middle_dip",
                "material": "Cast elastomer, nominal Shore A 40 soft warm white",
                "process": "cast",
                "stl": "reference/plate_middle_dip_cup.stl",
                "world_from_stl": eye,
            },
            {
                "name": "plate_middle_dip_nail",
                "group": "mechanical",
                "link": "middle_dip",
                "material": "PETG, satin warm white",
                "process": "print",
                "stl": "stl/plate_middle_dip_nail.stl",
                "world_from_stl": eye,
            },
        ]
    }), encoding="utf-8")

    with pytest.raises(ValueError, match="manifest.json"):
        _load_export_parts(tmp_path)
    fixture = json.loads((tmp_path / "manifest.json").read_text())
    loaded = {row[0]: row for row in _cover_meshes(tmp_path, fixture)}
    assert set(loaded.keys()) == {"plate_middle_dip_cup", "plate_middle_dip_nail"}
    assert "Cast elastomer" in loaded["plate_middle_dip_cup"][2]
    fixture["parts"][0]["link"] = "unknown_joint"
    with pytest.raises(KeyError):
        _cover_meshes(tmp_path, fixture)


def test_new_swept_panel_and_spread_petal_probes():
    m_panel = _box_mesh(20.0, 26.0, 4.0)
    pq_p = qualify_part("plate_middle_mcp_back", "middle_mcp", "PETG", m_panel, {})
    assert pq_p.verdict == "SEND_LINUX_NEW_PANEL_TRIAL"
    assert pq_p.send_to_linux_now is True
    assert pq_p.keeper_tail_probe["feature_type"] == "distal_drive_saddle_hood"
    assert pq_p.face_normals_summary["total_surface_area_mm2"] > 0.0

    m_petal = _box_mesh(15.0, 14.0, 3.0)
    pq_s = qualify_part("plate_index_spread_cap", "index_spread", "PETG", m_petal, {})
    assert pq_s.verdict == "SEND_LINUX_NEW_PANEL_TRIAL"
    assert pq_s.keeper_tail_probe["feature_type"] == "cantilever_can_tongue_on_petal"


def test_new_broad_nail_thin_feature_detection():
    m = _box_mesh(12.0, 14.0, 0.28)
    pq = qualify_part("plate_middle_dip_nail", "middle_dip", "PETG", m, {})
    assert pq.tiny_feature_flag is True
    assert pq.verdict == "SEND_LINUX_NEW_NAIL_TRIAL"
    assert classify_stock_group("plate_middle_dip_nail", "PETG") == "petg_satin_nail"
    assert "NON-POWERED LAB" in NON_POWERED_LAB_LABEL


def test_plate_packer_enforces_clearance_and_bed_bounds():
    parts = [
        qualify_part(f"plate_test_{i}_mcp_back", "middle_mcp", "PETG", _box_mesh(22.0, 30.0, 10.0), {})
        for i in range(6)
    ]
    pl = pack_plate("test_plate", "Test Plate", "petg_white_shell", parts, send_to_linux_now=True, gap_mm=10.0)
    assert len(pl.placements) == 6
    assert pl.min_clearance_verified_mm >= 9.95
    for item in pl.placements:
        cx, cy = item.bed_xy_mm
        sx, sy, _ = item.size_mm
        assert cx - 0.5 * sx >= 14.9
        assert cx + 0.5 * sx <= 235.1
        assert cy - 0.5 * sy >= 14.9
        assert cy + 0.5 * sy <= 235.1

def test_batched_rays_preserve_wall_distribution():
    from qualification.plate_fit.analyze import measure_wall_3d

    mesh = trimesh.creation.icosphere(subdivisions=2, radius=3.0)
    directions = -mesh.face_normals
    origins = mesh.triangles_center + 1e-3 * directions
    locs, indices, _ = mesh.ray.intersects_location(origins, directions, multiple_hits=False)
    dists = np.linalg.norm(locs - origins[indices], axis=1)
    assert np.all(dists > 0.08)
    expected = np.percentile(dists, [0, 2, 5, 10, 50, 100])
    assert list(measure_wall_3d(mesh).values()) == [round(float(d), 3) for d in expected]
