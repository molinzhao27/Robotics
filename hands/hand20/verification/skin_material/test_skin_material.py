"""Fail-closed unit & negative-control tests for verification/skin_material (v3)."""
from __future__ import annotations

import json
from dataclasses import dataclass
from pathlib import Path

import pytest

from verification.skin_material.audit import (
    audit_cover_parts,
    audit_from_manifest,
    audit_historical_tip_handouts,
    classify_part,
    load_materials,
    validate_cover_completeness,
    validate_negative_controls,
)


@dataclass
class _FakeBBox:
    ymin: float
    ymax: float


class _FakeShape:
    def __init__(self, vol: float, area: float, solids: int = 1, shells: int = 1, ymin: float = -23.0, ymax: float = 198.0):
        self._v, self._a, self._sol, self._sh = vol, area, solids, shells
        self._bb = _FakeBBox(ymin, ymax)

    def Volume(self) -> float:
        return self._v

    def Area(self) -> float:
        return self._a

    def Solids(self) -> list[int]:
        return [0] * self._sol

    def Shells(self) -> list[int]:
        return [0] * self._sh

    def BoundingBox(self) -> _FakeBBox:
        return self._bb


@dataclass
class _FakePart:
    name: str
    material: str
    process: str
    shape: _FakeShape


def test_materials_table_has_single_sources_bare_separation_and_thickness_defs():
    mat = load_materials()
    for key, entry in mat["authoritative_materials"].items():
        assert entry.get("source_id"), f"{key} missing source_id"
    assert mat["baselines_kept_separate"]["bare_wired_mechanism_g"] == 844.5035
    assert mat["baselines_kept_separate"]["harness_unmodeled_g_range"] == [9.0, 16.0]
    for k in ("equiv_thickness_2v_over_a_mm", "actual_geometric_thickness_mm", "supplied_film_thickness_mm"):
        assert k in mat["thickness_definitions"]


def test_collar_dispatches_strictly_by_released_material_petg_vs_historical_tpu():
    # Current slim.assembly openable White PETG collar
    cat_petg, fl_petg = classify_part("organic_cuff", "White PETG", "print", equiv_t_mm=1.078)
    assert cat_petg == "removable_cuff_petg"
    assert fl_petg == []

    # Historical closed TPU 95A fit-up ring (direct slim.organic.build())
    cat_tpu, fl_tpu = classify_part("organic_cuff", "TPU 95A", "print", equiv_t_mm=1.233)
    assert cat_tpu == "removable_cuff_tpu"
    assert any("historical_closed_tpu_fitup_ring" in f for f in fl_tpu)

    # Independent negative control: unfamiliar or missing collar material MUST fail closed
    with pytest.raises(ValueError, match="unfamiliar cuff/collar material"):
        classify_part("organic_cuff", "PLA Matte White", "print", equiv_t_mm=1.1)
    with pytest.raises(ValueError, match="missing/empty material"):
        classify_part("balanced_cuff", "", "print", equiv_t_mm=1.1)


def test_fail_closed_missing_and_unfamiliar_materials_never_use_old_defaults():
    with pytest.raises(ValueError, match="missing/empty material"):
        classify_part("plate_shield", "   ", "print", equiv_t_mm=2.0)
    with pytest.raises(ValueError, match="missing/empty process"):
        classify_part("plate_shield", "PETG, matte white", "", equiv_t_mm=2.0)
    with pytest.raises(ValueError, match="unfamiliar nail material"):
        classify_part("organic_nail_middle", "Brass", "machine", equiv_t_mm=0.15)
    with pytest.raises(ValueError, match="unfamiliar nail material"):
        classify_part("plate_middle_dip_nail", "ABS White", "print", equiv_t_mm=0.68)
    with pytest.raises(ValueError, match="must be PETG"):
        classify_part("plate_middle_dip_nail", "Satin PC film", "cast", equiv_t_mm=0.68)
    with pytest.raises(ValueError, match="unfamiliar distal slip cup material"):
        classify_part("plate_middle_dip_cup", "Nylon PA12", "print", equiv_t_mm=0.98)
    with pytest.raises(ValueError, match="unfamiliar pad/grip material"):
        classify_part("plate_palm_grip", "Aluminum 7075", "machine", equiv_t_mm=0.80)
    with pytest.raises(ValueError, match="unfamiliar textile/glove material"):
        classify_part("balanced_glove", "Mystery Foam", "textile", equiv_t_mm=0.55)
    with pytest.raises(ValueError, match="unclassified cover part"):
        classify_part("plate_shield", "PLA+", "print", equiv_t_mm=2.4)


def test_fail_closed_plate_thumb_ip_shell_and_dip_cups():
    with pytest.raises(ValueError, match="forbidden token 'petg'"):
        classify_part("plate_thumb_ip_shell", "PETG, matte white", "print", equiv_t_mm=0.97)
    cat, flags = classify_part("plate_thumb_ip_shell", "TPU 95A, soft warm white", "print", equiv_t_mm=0.97)
    assert cat == "soft_thumb_cap_tpu"
    assert flags == []

    cat_cup, fl_cup = classify_part("plate_middle_dip_cup", "TPU 95A, soft warm white", "print", equiv_t_mm=0.98)
    assert cat_cup == "distal_slip_cup_cast_40_60a"
    assert any("unqualified" in f for f in fl_cup)

    cat_cast, fl_cast = classify_part(
        "plate_middle_dip_cup", "Cast elastomer, nominal Shore A 40 soft warm white", "cast", equiv_t_mm=0.98
    )
    assert cat_cast == "distal_slip_cup_cast_40_60a"
    assert fl_cast == []


def test_thin_film_nails_distinguished_from_plate_petg_nails():
    cat_p, fl_p = classify_part("organic_nail_middle", "Satin warm-white nail plate", "cast", equiv_t_mm=0.147)
    assert cat_p == "thin_film_nail"
    assert any("formed_film_over_Kobra_form_not_0.4mm_FDM_print" in f for f in fl_p)

    cat_m, fl_m = classify_part("plate_middle_dip_nail", "PETG, satin warm white", "print", equiv_t_mm=0.683)
    assert cat_m == "rigid_nail_petg"
    assert fl_m == []


def test_fail_closed_omitted_required_part_and_duplicates():
    errs = validate_cover_completeness("plate", ["plate_shield", "plate_palm"])
    assert any("omitted_required_part:plate_thumb_ip_shell" in e for e in errs)
    assert any("omitted_required_part:plate_middle_dip_cup" in e for e in errs)

    dup_errs = validate_cover_completeness("seam", ["balanced_glove", "balanced_glove"])
    assert any("duplicate_part_double_count:balanced_glove" in e for e in dup_errs)


def test_negative_controls_all_guardrails():
    assert validate_negative_controls() == []
    assert any("bulk_fill_on_textile_forbidden" in x for x in validate_negative_controls(assign_bulk_fill_to_textile=True))
    assert any("display_solid_or_closed_wrist_trap" in x for x in validate_negative_controls(equiv_thickness_mm=9.09))
    assert any("silc_pig_cure_inhibition_risk" in x for x in validate_negative_controls(pigment_wt_pct=3.5))
    assert any("coated_liner_inter_finger_clash" in x for x in validate_negative_controls(liner_wall_per_side_mm=0.80))
    assert any("pearl_composite_double_count" in x for x in validate_negative_controls(pearl_double_count_liner=True))
    assert any("cuff_double_count" in x for x in validate_negative_controls(cuff_double_count_collar_and_ring=True))
    assert any("fastener_double_count" in x for x in validate_negative_controls(fastener_double_count_bare_m2x6=True))
    assert any("distal_slip_cup_tpu95a_unqualified" in x for x in validate_negative_controls(treat_dip_cup_tpu95a_as_qualified=True))
    assert any("acetoxy_rtv_corrosion_risk" in x for x in validate_negative_controls(metal_adhesive_chemistry="acetoxy"))
    assert "missing_authoritative_source_id" in validate_negative_controls(source_id="")


def test_plate_incremental_fastener_delta_replaces_m2x6_and_separates_bare():
    parts = [
        _FakePart("plate_shield", "PETG, matte white", "print", _FakeShape(7380.0, 6100.0)),
        _FakePart("plate_palm", "PETG, matte white", "print", _FakeShape(1764.0, 3129.0)),
        _FakePart("plate_palm_grip", "TPU 95A, soft warm white", "print", _FakeShape(264.0, 659.0)),
        _FakePart("plate_index_dip_cup", "Cast elastomer, nominal Shore A 40 soft warm white", "cast", _FakeShape(605.0, 1142.0)),
        _FakePart("plate_middle_dip_cup", "Cast elastomer, nominal Shore A 40 soft warm white", "cast", _FakeShape(631.0, 1280.0)),
        _FakePart("plate_ring_dip_cup", "Cast elastomer, nominal Shore A 40 soft warm white", "cast", _FakeShape(578.0, 1081.0)),
        _FakePart("plate_little_dip_cup", "Cast elastomer, nominal Shore A 40 soft warm white", "cast", _FakeShape(392.0, 849.0)),
        _FakePart("plate_index_dip_nail", "PETG, satin warm white", "print", _FakeShape(98.0, 285.0)),
        _FakePart("plate_middle_dip_nail", "PETG, satin warm white", "print", _FakeShape(115.4, 338.0)),
        _FakePart("plate_ring_dip_nail", "PETG, satin warm white", "print", _FakeShape(91.0, 266.0)),
        _FakePart("plate_little_dip_nail", "PETG, satin warm white", "print", _FakeShape(69.0, 205.0)),
        _FakePart("plate_thumb_ip_shell", "TPU 95A, soft warm white", "print", _FakeShape(362.0, 620.0)),
        _FakePart("plate_thumb_ip_nail", "PETG, satin warm white", "print", _FakeShape(142.0, 368.0)),
    ]
    aud = audit_cover_parts("plate", "synthetic", "neutral", parts)
    assert aud.mass_breakdown_g["incremental_fastener_delta_4xM2x8_replacing_M2x6"] == (0.20, 0.20)
    assert "thumb_ip_soft_cap_tpu95a" in aud.mass_breakdown_g
    assert "distal_slip_cups_cast_40_60A_x4" in aud.mass_breakdown_g
    assert "rigid_petg_nails_x5" in aud.mass_breakdown_g
    assert aud.bare_mechanism_g == 844.5035


def test_strict_manifest_petg_collar_pricing_and_fail_closed_checks(tmp_path: Path):
    good = {
        "schema": "hand20.export.v1",
        "pose": "neutral",
        "skeleton_sha256": "abc123",
        "errors": [],
        "parts": [
            {"name": "balanced_glove", "group": "balanced", "material": "White nylon/elastane engineered knit",
             "process": "textile", "volume_mm3": 30963.27, "area_mm2": 111275.1, "stl_sha256": "deadbeef"},
            {"name": "balanced_cuff", "group": "balanced", "material": "White PETG",
             "process": "print", "volume_mm3": 1524.87, "area_mm2": 2829.2, "stl_sha256": "deadbeef"},
            {"name": "balanced_index_nail", "group": "balanced", "material": "White satin PETG",
             "process": "print", "volume_mm3": 27.15, "area_mm2": 460.5, "stl_sha256": "deadbeef"},
            {"name": "balanced_middle_nail", "group": "balanced", "material": "White satin PETG",
             "process": "print", "volume_mm3": 26.62, "area_mm2": 451.4, "stl_sha256": "deadbeef"},
            {"name": "balanced_ring_nail", "group": "balanced", "material": "White satin PETG",
             "process": "print", "volume_mm3": 26.35, "area_mm2": 447.2, "stl_sha256": "deadbeef"},
            {"name": "balanced_little_nail", "group": "balanced", "material": "White satin PETG",
             "process": "print", "volume_mm3": 23.39, "area_mm2": 397.5, "stl_sha256": "deadbeef"},
            {"name": "balanced_thumb_nail", "group": "balanced", "material": "White satin PETG",
             "process": "print", "volume_mm3": 35.56, "area_mm2": 602.1, "stl_sha256": "deadbeef"},
        ],
    }
    p = tmp_path / "manifest.json"
    p.write_text(json.dumps(good), encoding="utf-8")
    aud = audit_from_manifest("seam", p, expected_skeleton_sha256="abc123")
    assert aud.source_mode == "strict_manifest"
    # Openable White PETG collar priced at 1.23 g/cm3 x [0.85..1.00] = 1.59..1.88 g
    assert aud.mass_breakdown_g["openable_petg_wrist_collar"] == (1.59, 1.88)
    assert "unmodeled_1mm_cord_and_inner_skirt" in aud.mass_breakdown_g
    assert "thin_film_nails_x5" in aud.mass_breakdown_g
    assert "seam_014mm_undernail_and_pad_film" in aud.mass_breakdown_g

    bad = dict(good, errors=["open_mesh"])
    p_bad = tmp_path / "bad_manifest.json"
    p_bad.write_text(json.dumps(bad), encoding="utf-8")
    with pytest.raises(ValueError, match="Non-empty manifest errors"):
        audit_from_manifest("seam", p_bad)

    with pytest.raises(ValueError, match="Skeleton SHA-256 mismatch"):
        audit_from_manifest("seam", p, expected_skeleton_sha256="wrong_sha")


def test_historical_cast57_vs_cast65_stale_detection():
    cmp = audit_historical_tip_handouts(live_plate_middle_cup_mm3=631.0, live_plate_middle_nail_mm3=115.4)
    assert cmp["cast57_stale_vs_cast65_flag"] is True
    assert cmp["nail61_seat_displacement_mm3"] == 87.3
