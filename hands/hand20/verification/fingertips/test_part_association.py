"""Independent unit & negative-control tests for anatomical part-association verification."""
from __future__ import annotations

import json
from pathlib import Path

import numpy as np
import pytest
import trimesh

from verification.fingertips.part_association import (
    DIGITS,
    TERMINAL_JOINT,
    audit_export_directory,
    classify_distal_part,
)


def _make_T(tx: float, ty: float, tz: float, mirror_x: bool = False) -> np.ndarray:
    T = np.eye(4, dtype=float)
    if mirror_x:
        T[0, 0] = -1.0
    T[:3, 3] = [tx, ty, tz]
    return T


def _write_box(path: Path, extents: tuple[float, float, float], center: tuple[float, float, float]) -> None:
    box = trimesh.creation.box(extents=extents)
    box.apply_translation(center)
    box.export(str(path))


def _build_synthetic_export(
    root: Path,
    *,
    swap_index_pad_to_middle: bool = False,
    stray_island_on_middle: bool = False,
    flip_index_nail_palmar: bool = False,
    flip_ring_pad_dorsal: bool = False,
    mirror_thumb_pad_x: bool = False,
    mirror_index_frame: bool = False,
    pad_inside_metal: bool = False,
    deep_core_penetration: bool = False,
    omit_ring_pad: bool = False,
    extra_middle_nail: bool = False,
    plate_naming: bool = False,
) -> Path:
    stl_dir = root / "stl"
    ref_dir = root / "reference"
    stl_dir.mkdir(parents=True, exist_ok=True)
    ref_dir.mkdir(parents=True, exist_ok=True)

    # HAND20 right-hand palm coordinates: -X radial (thumb/index), +X ulnar (little), +Y distal, +Z dorsal
    origins = {
        "palm": (0.0, 0.0, 0.0),
        "index_dip": (-30.0, 120.0, 0.0),
        "middle_dip": (-8.0, 128.0, 0.0),
        "ring_dip": (14.0, 122.0, 0.0),
        "little_dip": (36.0, 108.0, 0.0),
        "thumb_ip": (-62.0, 60.0, -10.0),
    }
    wfb = {
        k: _make_T(*pos, mirror_x=(mirror_index_frame and k == "index_dip")).tolist()
        for k, pos in origins.items()
    }

    parts = []
    for d in DIGITS:
        joint = TERMINAL_JOINT[d]
        T_world = wfb[joint]

        # Hard core ({joint}_tip) at Z in [-5.0, +4.0]
        core_rel = f"reference/{joint}_tip.stl"
        _write_box(root / core_rel, (10.0, 14.0, 9.0), (0.0, 13.0, -0.5))
        parts.append({
            "name": f"{joint}_tip",
            "link": joint,
            "material": "PETG",
            "stl": core_rel,
            "world_from_stl": T_world,
        })

        # Metal link ({joint}_link) at Z in [-4.5, -1.5], Y in [0, 8]
        metal_rel = f"reference/{joint}_link.stl"
        _write_box(root / metal_rel, (6.0, 8.0, 3.0), (0.0, 4.0, -3.0))
        parts.append({
            "name": f"{joint}_link",
            "link": joint,
            "material": "7075-T6 aluminium",
            "stl": metal_rel,
            "world_from_stl": T_world,
        })

        # Nail at Z in [+5.5, +7.0]
        nail_name = f"plate_{joint}_nail" if plate_naming else f"balanced_{d}_nail"
        nail_rel = f"stl/{nail_name}.stl"
        nail_z = -6.5 if (flip_index_nail_palmar and d == "index") else 6.25
        _write_box(root / nail_rel, (12.0, 12.0, 1.5), (0.0, 15.0, nail_z))
        parts.append({
            "name": nail_name,
            "link": joint,
            "material": "White satin PETG",
            "stl": nail_rel,
            "world_from_stl": T_world,
        })

        if extra_middle_nail and d == "middle":
            extra_rel = "stl/balanced_middle_nail_extra.stl"
            _write_box(root / extra_rel, (10.0, 10.0, 1.2), (0.0, 15.0, 8.5))
            parts.append({
                "name": "balanced_middle_nail_extra",
                "link": joint,
                "material": "White satin PETG",
                "stl": extra_rel,
                "world_from_stl": T_world,
            })

        # Palmar pad at Z in [-8.0, -6.0] (1.0 mm clear of hard core at Z=-5.0)
        if not plate_naming:
            if omit_ring_pad and d == "ring":
                continue
            pad_name = f"balanced_{d}_pad"
            pad_rel = f"stl/{pad_name}.stl"
            if swap_index_pad_to_middle and d == "index":
                # Place closed solid on middle finger's local X (+22 mm ulnar of index)
                _write_box(root / pad_rel, (8.0, 6.0, 2.0), (+22.0, 12.0, -7.0))
            elif stray_island_on_middle and d == "index":
                main_box = trimesh.creation.box(extents=(12.0, 6.0, 2.0))
                main_box.apply_translation((0.0, 12.0, -7.0))
                stray_box = trimesh.creation.box(extents=(2.0, 2.0, 2.0))
                stray_box.apply_translation((+22.0, 12.0, -7.0))
                trimesh.util.concatenate([main_box, stray_box]).export(str(root / pad_rel))
            elif flip_ring_pad_dorsal and d == "ring":
                _write_box(root / pad_rel, (12.0, 6.0, 2.0), (0.0, 12.0, +7.0))
            elif pad_inside_metal and d == "index":
                # Overlaps index_dip_link (Z in [-4.5,-1.5], Y in [0,8]) by 0.50 mm
                _write_box(root / pad_rel, (12.0, 8.0, 2.0), (0.0, 6.0, -5.0))
            elif deep_core_penetration and d == "middle":
                # Penetrates middle_dip_tip (Z=-5.0) by 0.40 mm (> 0.12 mm seat limit)
                _write_box(root / pad_rel, (12.0, 6.0, 2.0), (0.0, 12.0, -5.6))
            else:
                pad_z = -8.2 if d == "thumb" else -7.0
                _write_box(root / pad_rel, (12.0, 6.0, 2.0), (0.0, 12.0, pad_z))
            parts.append({
                "name": pad_name,
                "link": joint,
                "material": "White TPU 95A",
                "stl": pad_rel,
                "world_from_stl": T_world,
            })

    # Base hardware thumb_ip_pad with intentional shallow 0.015 mm seat contact on thumb_ip_tip (Z=-5.0)
    # and intentional right-hand ulnar bias (+2.5 mm X)
    tpad_rel = "reference/thumb_ip_pad.stl"
    tpad_x = -2.5 if mirror_thumb_pad_x else +2.5
    # Box Z in [-6.985, -4.985] -> overlaps thumb_ip_tip (Z=-5.0) by 0.015 mm (intended seat contact!)
    _write_box(root / tpad_rel, (10.0, 10.0, 2.0), (tpad_x, 15.0, -5.985))
    parts.append({
        "name": "thumb_ip_pad",
        "link": "thumb_ip",
        "material": "Polyurethane elastomer, nominal Shore A 40",
        "stl": tpad_rel,
        "world_from_stl": wfb["thumb_ip"],
    })

    (root / "manifest.json").write_text(
        json.dumps({"pose": "neutral", "world_from_body": wfb, "parts": parts}, indent=2)
    )
    return root


def test_valid_assembly_passes_and_separates_intended_seat_contact(tmp_path: Path) -> None:
    exp = _build_synthetic_export(tmp_path)
    rep = audit_export_directory(exp, label="valid_synthetic")
    assert rep.status == "PASS", rep.global_failures
    assert rep.failed_parts == 0
    assert rep.handedness_ok is True
    assert rep.completeness_ok is True
    tpad = next(p for p in rep.parts if p["name"] == "thumb_ip_pad")
    assert tpad["status"] == "PASS"
    assert len(tpad["collisions"]) == 0
    assert len(tpad["intended_seat_contacts"]) == 1
    assert tpad["intended_seat_contacts"][0]["other_part"] == "thumb_ip_tip"
    assert 0.005 <= tpad["intended_seat_contacts"][0]["max_penetration_mm"] <= 0.03


def test_rejects_pad_on_neighboring_finger(tmp_path: Path) -> None:
    exp = _build_synthetic_export(tmp_path, swap_index_pad_to_middle=True)
    rep = audit_export_directory(exp, label="neighbor_swap")
    assert rep.status == "FAIL"
    idx_pad = next(p for p in rep.parts if p["name"] == "balanced_index_pad")
    assert idx_pad["status"] == "FAIL"
    assert idx_pad["measured_digit"] == "middle"
    assert any("wrong_digit_association" in f for f in idx_pad["failures"])


def test_rejects_stray_island_on_neighboring_finger(tmp_path: Path) -> None:
    exp = _build_synthetic_export(tmp_path, stray_island_on_middle=True)
    rep = audit_export_directory(exp, label="stray_island")
    assert rep.status == "FAIL"
    idx_pad = next(p for p in rep.parts if p["name"] == "balanced_index_pad")
    assert idx_pad["status"] == "FAIL"
    assert any("stray_component_on_wrong_digit" in f for f in idx_pad["failures"])


def test_rejects_dorsal_palmar_side_swaps(tmp_path: Path) -> None:
    exp = _build_synthetic_export(
        tmp_path, flip_index_nail_palmar=True, flip_ring_pad_dorsal=True
    )
    rep = audit_export_directory(exp, label="side_swaps")
    assert rep.status == "FAIL"
    idx_nail = next(p for p in rep.parts if p["name"] == "balanced_index_nail")
    rng_pad = next(p for p in rep.parts if p["name"] == "balanced_ring_pad")
    assert any("nail_not_dorsal" in f for f in idx_nail["failures"])
    assert any("palmar_pad_not_palmar" in f for f in rng_pad["failures"])


def test_rejects_handedness_mirror_on_thumb_pad_and_frame(tmp_path: Path) -> None:
    exp = _build_synthetic_export(
        tmp_path, mirror_thumb_pad_x=True, mirror_index_frame=True
    )
    rep = audit_export_directory(exp, label="handedness_flip")
    assert rep.status == "FAIL"
    assert rep.handedness_ok is False
    assert any("mirrored_or_non_orthonormal_frame" in f for f in rep.global_failures)
    tpad = next(p for p in rep.parts if p["name"] == "thumb_ip_pad")
    assert any("handedness_thumb_pad_bias_flipped" in f for f in tpad["failures"])


def test_rejects_pad_inside_metal(tmp_path: Path) -> None:
    exp = _build_synthetic_export(tmp_path, pad_inside_metal=True)
    rep = audit_export_directory(exp, label="pad_in_metal")
    assert rep.status == "FAIL"
    idx_pad = next(p for p in rep.parts if p["name"] == "balanced_index_pad")
    assert any("metal_interpenetration" in f for f in idx_pad["failures"])


def test_rejects_deep_hard_core_interpenetration(tmp_path: Path) -> None:
    exp = _build_synthetic_export(tmp_path, deep_core_penetration=True)
    rep = audit_export_directory(exp, label="deep_core_hit")
    assert rep.status == "FAIL"
    mid_pad = next(p for p in rep.parts if p["name"] == "balanced_middle_pad")
    assert any("hard_core_interpenetration" in f for f in mid_pad["failures"])


def test_rejects_ghost_missing_and_extra_digit_parts(tmp_path: Path) -> None:
    exp = _build_synthetic_export(tmp_path, omit_ring_pad=True, extra_middle_nail=True)
    rep = audit_export_directory(exp, label="ghost_and_extra")
    assert rep.status == "FAIL"
    assert rep.completeness_ok is False
    assert any("ghost_missing_palmar_pad:ring" in f for f in rep.global_failures)
    assert any("duplicate_extra_nail:middle" in f for f in rep.global_failures)


def test_supports_plate_variant_naming(tmp_path: Path) -> None:
    assert classify_distal_part("plate_index_dip_nail") == ("nail", "index")
    assert classify_distal_part("plate_thumb_ip_shell") == ("distal_shell", "thumb")
    assert classify_distal_part("organic_nail_ring") == ("nail", "ring")
    assert classify_distal_part("balanced_dots_index_pad") == (None, None)

    exp = _build_synthetic_export(tmp_path, plate_naming=True)
    rep = audit_export_directory(exp, label="plate_synthetic")
    assert rep.status == "PASS", rep.global_failures
    assert rep.parts_audited == 6  # 5 plate nails + thumb_ip_pad
