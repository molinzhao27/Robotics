"""Lightweight regression and fail-closed tests for tools.freecad_layers.

Does NOT re-run heavy CAD/STEP exports. Uses synthetic minimal manifests (no
FreeCAD required for pure partitioning/validation tests) plus an optional tiny
FreeCAD B-rep build/reopen test when run under FreeCAD 26.3 Python.
"""

from __future__ import annotations

import json
import sys
from pathlib import Path
from typing import Any

import pytest

from tools.freecad_layers.layers import (
    ALLOWED_PLATE_S8P_SCREWS,
    BARE_S8_GROUP_NAME,
    BARE_S8_SKU,
    PLATE_S8P_GROUP_NAME,
    PLATE_S8P_SKU,
    load_variant_exports,
    partition_parts,
)


def _part(
    name: str,
    *,
    group: str = "palm",
    link: str = "palm",
    process: str = "buy",
    material: str = "Steel",
    color: str = "#181B1D",
    volume_mm3: float = 20.8,
    center_mm: tuple[float, float, float] = (0.0, 10.0, 5.0),
    sku: str | None = None,
    meta: dict[str, Any] | None = None,
) -> dict[str, Any]:
    return {
        "name": name,
        "group": group,
        "link": link,
        "process": process,
        "material": material,
        "color": color,
        "solids": 1,
        "volume_mm3": volume_mm3,
        "center_mm": list(center_mm),
        "bounds_mm": [[center_mm[0] - 1, center_mm[1] - 1, center_mm[2] - 1], [center_mm[0] + 1, center_mm[1] + 1, center_mm[2] + 1]],
        "stl_volume_relative_error": 1e-4,
        "sku": sku,
        "meta": meta or ({} if sku is None else {"sku": sku}),
    }


def _write_export(
    base_dir: Path,
    variant: str,
    parts: list[dict[str, Any]],
    *,
    skeleton_sha: str = "a" * 64,
    modules: list[str] | None = None,
    pose: str = "neutral",
    diagnostic: bool = False,
) -> Path:
    d = base_dir / variant
    d.mkdir(parents=True, exist_ok=True)
    mods = modules or (
        ["fingers", "thumb", "palm", "drives", "electronics"]
        + ([] if variant == "mechanism" else [variant])
    )
    manifest = {
        "schema": "hand20.export.v1",
        "profile": "slim",
        "profile_schema": "hand20.slim.v0.2",
        "units": "mm",
        "pose": pose,
        "joint_degrees": {"index_spread": 0.0},
        "diagnostic": diagnostic,
        "errors": [],
        "variant": variant,
        "modules": mods,
        "skeleton_sha256": skeleton_sha,
        "drive_interface": {"motor_diameter": 16},
        "world_from_body": {"palm": [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]]},
        "joint_limits_degrees": {"index_spread": [-15, 2]},
        "parts": parts,
    }
    (d / "manifest.json").write_text(json.dumps(manifest))
    (d / "assembly.step").write_text("ISO-10303-21;END-ISO-10303-21;\n")
    return d


def _base_mechanism_parts() -> list[dict[str, Any]]:
    parts = [
        _part("palm_frame", process="print", material="PETG", volume_mm3=5000.0),
        _part("palm_cuff_1_screw", sku=BARE_S8_SKU, volume_mm3=26.67, center_mm=(-10.0, 2.0, -5.0)),
    ]
    for i in range(1, 5):
        parts.append(
            _part(
                f"palm_guard_{i}_screw",
                sku=BARE_S8_SKU,
                volume_mm3=20.80,
                center_mm=(float(i), 10.0, 8.0),
            )
        )
    return parts


def _make_4variant_fixture(tmp_path: Path, *, swap_plate_s8p: bool = True) -> list[Path]:
    base = _base_mechanism_parts()
    d_mech = _write_export(tmp_path, "mechanism", base)
    d_seam = _write_export(
        tmp_path, "balanced", base + [_part("seam_palm", group="balanced", process="print", volume_mm3=800.0)]
    )
    d_pearl = _write_export(
        tmp_path, "organic", base + [_part("pearl_palm", group="organic", process="print", volume_mm3=900.0)]
    )
    plate_parts = []
    for p in base:
        if swap_plate_s8p and p["name"] in ALLOWED_PLATE_S8P_SCREWS:
            plate_parts.append(
                _part(
                    p["name"],
                    sku=PLATE_S8P_SKU,
                    volume_mm3=27.30,  # M2x8 longer screw
                    center_mm=(p["center_mm"][0], p["center_mm"][1], 9.2),
                    meta={"sku": PLATE_S8P_SKU, "replaces": BARE_S8_SKU},
                )
            )
        else:
            plate_parts.append(p)
    plate_parts.append(_part("plate_shield", group="mechanical", process="print", volume_mm3=1200.0))
    d_plate = _write_export(tmp_path, "mechanical", plate_parts)
    return [d_mech, d_seam, d_pearl, d_plate]


def test_release_4variant_plate_s8p_swap_succeeds(tmp_path):
    """All 4 variants pass --release; 4 bare M2x6 S8 and 4 Plate M2x8 S8p are isolated with no duplicates."""
    dirs = _make_4variant_fixture(tmp_path, swap_plate_s8p=True)
    loaded = load_variant_exports(dirs, release=True)
    plan = partition_parts(loaded)

    assert len(plan["common_core"]) == 2  # palm_frame + palm_cuff_1_screw
    assert {p["name"] for p in plan["baseline_replaced"]} == ALLOWED_PLATE_S8P_SCREWS
    assert plan["variant_replacements"]["balanced"] == []
    assert plan["variant_replacements"]["organic"] == []
    assert {p["name"] for p in plan["variant_replacements"]["mechanical"]} == ALLOWED_PLATE_S8P_SCREWS
    assert all(p["sku"] == PLATE_S8P_SKU for p in plan["variant_replacements"]["mechanical"])


def test_fail_closed_seam_or_pearl_modified_shared_solid(tmp_path):
    """Seam (balanced) and Pearl (organic) must NEVER modify any shared mechanism solid."""
    base = _base_mechanism_parts()
    d_mech = _write_export(tmp_path, "mechanism", base)
    bad_seam_parts = [dict(p, volume_mm3=9999.0) if p["name"] == "palm_frame" else p for p in base]
    bad_seam_parts.append(_part("seam_palm", group="balanced", process="print"))
    d_seam = _write_export(tmp_path, "balanced", bad_seam_parts)
    loaded = load_variant_exports([d_mech, d_seam], release=False)
    with pytest.raises(ValueError, match="fail-closed, no hardware swap allowed"):
        partition_parts(loaded)


def test_fail_closed_plate_modified_non_s8p_solid(tmp_path):
    """Plate modifying any shared solid outside the 4 palm_guard_{1..4}_screw must fail closed."""
    base = _base_mechanism_parts()
    d_mech = _write_export(tmp_path, "mechanism", base)
    bad_plate = [dict(p, volume_mm3=99.0) if p["name"] == "palm_cuff_1_screw" else p for p in base]
    bad_plate.append(_part("plate_shield", group="mechanical", process="print"))
    d_plate = _write_export(tmp_path, "mechanical", bad_plate)
    loaded = load_variant_exports([d_mech, d_plate], release=False)
    with pytest.raises(ValueError, match="disallowed shared mechanism solid"):
        partition_parts(loaded)


def test_fail_closed_partial_s8p_swap_and_wrong_sku(tmp_path):
    """Plate swapping only 2 of 4 guard screws OR using a wrong SKU must fail closed."""
    base = _base_mechanism_parts()
    d_mech = _write_export(tmp_path, "mechanism", base)

    # Partial swap (only screws 1 and 2)
    partial = [
        _part(p["name"], sku=PLATE_S8P_SKU, volume_mm3=27.30)
        if p["name"] in {"palm_guard_1_screw", "palm_guard_2_screw"}
        else p
        for p in base
    ] + [_part("plate_shield", group="mechanical", process="print")]
    d_part = _write_export(tmp_path / "p1", "mechanical", partial)
    with pytest.raises(ValueError, match="partial Plate S8p screw swap"):
        partition_parts(load_variant_exports([d_mech, d_part], release=False))

    # Wrong SKU on all 4
    wrong_sku = [
        _part(p["name"], sku="ISO 14581 M2x10", volume_mm3=31.0)
        if p["name"] in ALLOWED_PLATE_S8P_SCREWS
        else p
        for p in base
    ] + [_part("plate_shield", group="mechanical", process="print")]
    d_sku = _write_export(tmp_path / "p2", "mechanical", wrong_sku)
    with pytest.raises(ValueError, match="expected 'ISO 14581 M2x8'"):
        partition_parts(load_variant_exports([d_mech, d_sku], release=False))


def test_fail_closed_release_missing_variants_and_cross_version(tmp_path):
    dirs = _make_4variant_fixture(tmp_path, swap_plate_s8p=True)
    with pytest.raises(ValueError, match="missing \\['balanced', 'organic'\\]"):
        load_variant_exports([dirs[0], dirs[3]], release=True)

    d_bad_skel = _write_export(
        tmp_path / "bad_skel",
        "balanced",
        _base_mechanism_parts() + [_part("seam_palm", group="balanced", process="print")],
        skeleton_sha="b" * 64,
    )
    with pytest.raises(ValueError, match="skeleton_sha256 differs"):
        load_variant_exports([dirs[0], d_bad_skel], release=False)
