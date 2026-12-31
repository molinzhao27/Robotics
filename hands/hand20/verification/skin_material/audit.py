"""Measure true CAD/manifest shell volumes, areas, and incremental material burdens
for HAND20 Slim covers (and pluggable future/Opus covers).

Supports two exact input paths (never stale handouts):
  1. Strict validated final release manifest (``--manifest pearl=path/manifest.json``)
     Schema ``hand20.export.v1`` with ``errors == []`` and exact ``volume_mm3``.
  2. Live OCCT CAD modules (``--cover pearl=slim.organic:build:neutral``).

Key invariants (v3):
  - Collar density is dispatched strictly by released material + section:
    openable ``White PETG`` collar (``removable_cuff_petg``) vs historical closed
    ``TPU 95A`` fit-up ring (``removable_cuff_tpu``). Missing/unfamiliar material
    fails closed (never silently falls back to old defaults).
  - ``plate_thumb_ip_shell`` must be TPU 95A (not PETG); 4 ``plate_*_dip_cup``
    parts price as primary cast 40-60A elastomer with TPU 95A flagged unqualified.
  - Distinguishes equivalent thickness (``2V/A``), actual geometric thickness, and
    supplied film thickness (nominal thin-film nails formed from qualified
    templates over Kobra-printed forms, NOT 0.4 mm FDM prints).
  - Strictly separates cover incremental mass from bare 844.5035 g mechanism and
    +9-16 g unmodeled harness.
"""
from __future__ import annotations

import argparse
import csv
import hashlib
import importlib
import json
import sys
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any

HERE = Path(__file__).resolve().parent
HAND20_ROOT = HERE.parents[1]
MATERIALS_PATH = HERE / "materials.json"
MANIFEST_SCHEMA = "hand20.export.v1"


def load_materials(path: Path = MATERIALS_PATH) -> dict[str, Any]:
    return json.loads(path.read_text(encoding="utf-8"))


@dataclass
class PartRecord:
    name: str
    material: str
    process: str
    solids: int
    shells: int
    volume_mm3: float
    area_mm2: float | None
    equiv_thickness_2v_over_a_mm: float | None
    one_sided_area_cm2: float | None
    category: str
    y_min_mm: float | None
    y_max_mm: float | None
    flags: list[str] = field(default_factory=list)


@dataclass
class CoverAudit:
    cover_id: str
    source_mode: str
    module_or_manifest: str
    pose: str
    part_count: int
    total_cad_volume_mm3: float
    total_cad_volume_ml: float
    total_cad_area_mm2: float | None
    by_category_mm3: dict[str, float]
    one_sided_skin_area_cm2: float | None
    stretch_cut_area_cm2_range: tuple[float, float] | None
    casting_mix_ml_range: tuple[float, float] | None
    mass_breakdown_g: dict[str, tuple[float, float]]
    cover_incremental_mass_g_range: tuple[float, float]
    bare_mechanism_g: float
    harness_unmodeled_g_range: tuple[float, float]
    combined_hand_total_g_range: tuple[float, float]
    inadequacy_flags: list[str]
    parts: list[PartRecord]


def classify_part(
    name: str,
    material: str,
    process: str,
    equiv_t_mm: float | None,
    max_thin_mm: float = 4.0,
    materials: dict[str, Any] | None = None,
) -> tuple[str, list[str]]:
    """Fail-closed part classifier dispatched strictly by released material + section."""
    mat_cfg = materials or load_materials()
    contracts = mat_cfg.get("expected_part_contracts", {})
    n = name.strip().lower()
    m = material.strip().lower()
    p = process.strip().lower()
    flags: list[str] = []

    if not m:
        raise ValueError(f"Fail-closed: missing/empty material on {name!r}")
    if not p:
        raise ValueError(f"Fail-closed: missing/empty process on {name!r}")

    if n in contracts:
        for bad_tok in contracts[n].get("forbidden_material_tokens", []):
            if bad_tok in m:
                raise ValueError(
                    f"Material contract violation on {name}: forbidden token {bad_tok!r} in {material!r}"
                )

    # 1. Silicone grip dots
    if "dot" in n or "ink" in m:
        if "silicone" not in m:
            raise ValueError(f"Fail-closed: unfamiliar dot material on {name!r}: {material!r}")
        return "silicone_dots", flags

    # 2. Nails: Plate thick PETG nails vs Seam/Pearl nominal thin-film nails
    if "nail" in n:
        if not any(tok in m for tok in ("petg", "pc", "tpu", "pet", "film", "satin")):
            raise ValueError(f"Fail-closed: unfamiliar nail material on {name!r}: {material!r}")
        if n.startswith("plate_"):
            if "petg" not in m:
                raise ValueError(f"Fail-closed: Plate nail {name!r} must be PETG, got {material!r}")
            return "rigid_nail_petg", flags
        # Seam / Pearl nails: formed thin film from qualified templates over Kobra-printed forms
        if equiv_t_mm is not None and equiv_t_mm < 0.30:
            flags.append(
                f"thin_film_nail_2V/A={equiv_t_mm:.3f}mm:formed_film_over_Kobra_form_not_0.4mm_FDM_print"
            )
        return "thin_film_nail", flags

    # 3. Wrist cuff / collar: dispatch strictly by released material (PETG vs historical TPU)
    if "cuff" in n or "collar" in n or "clip" in n:
        if "petg" in m:
            return "removable_cuff_petg", flags
        if "tpu" in m:
            flags.append("historical_closed_tpu_fitup_ring_replaced_by_openable_PETG_collar_in_slim_assembly")
            return "removable_cuff_tpu", flags
        raise ValueError(
            f"Fail-closed: unfamiliar cuff/collar material on {name!r}: {material!r} (expected PETG or historical TPU)"
        )

    # 4. Plate thumb soft cap (TPU 95A, NOT PETG)
    if n == "plate_thumb_ip_shell":
        if "tpu" not in m and "elastomer" not in m:
            raise ValueError(f"Fail-closed: plate_thumb_ip_shell must be TPU/elastomer, got {material!r}")
        return "soft_thumb_cap_tpu", flags

    # 5. Plate four distal finger slip cups (primary cast 40-60A elastomer; TPU 95A unqualified)
    if "dip_cup" in n:
        if "tpu" in m:
            flags.append("distal_slip_cup_primary_is_cast_40_60A_elastomer_TPU95A_alternative_unqualified")
            return "distal_slip_cup_cast_40_60a", flags
        if "elastomer" in m or "silicone" in m or "40a" in m or "60a" in m:
            return "distal_slip_cup_cast_40_60a", flags
        raise ValueError(f"Fail-closed: unfamiliar distal slip cup material on {name!r}: {material!r}")

    # 6. Soft TPU pads / palm grip
    if "pad" in n or "grip" in n:
        if "tpu" not in m and "elastomer" not in m and "silicone" not in m:
            raise ValueError(f"Fail-closed: unfamiliar pad/grip material on {name!r}: {material!r}")
        return "soft_pad_tpu", flags

    # 7. Hollow textile or elastomer-composite glove/skin shells
    if "glove" in n or p == "textile" or "knit" in m:
        if equiv_t_mm is not None and equiv_t_mm > max_thin_mm:
            flags.append(f"display_solid_or_closed_wrist_trap:2V/A={equiv_t_mm:.2f}mm>{max_thin_mm}mm")
        if "silicone" in m and p == "cast":
            return "hollow_elastomer_composite_shell", flags
        if any(tok in m for tok in ("nylon", "elastane", "polyamide", "knit")):
            return "hollow_textile_shell", flags
        raise ValueError(f"Fail-closed: unfamiliar textile/glove material on {name!r}: {material!r}")

    if "skin" in n or ("silicone" in m and p == "cast"):
        if "silicone" not in m and "elastomer" not in m:
            raise ValueError(f"Fail-closed: unfamiliar skin material on {name!r}: {material!r}")
        if equiv_t_mm is not None and equiv_t_mm > max_thin_mm:
            flags.append(f"display_solid_or_closed_wrist_trap:2V/A={equiv_t_mm:.2f}mm>{max_thin_mm}mm")
        return "hollow_elastomer_shell", flags

    # 8. Rigid PETG Plate shells (fail closed if printed part is not PETG)
    if "petg" in m:
        return "rigid_shell_petg", flags

    raise ValueError(f"Fail-closed: unclassified cover part {name!r} ({material!r}/{process!r})")


def validate_cover_completeness(
    cover_id: str,
    part_names: list[str],
    materials: dict[str, Any] | None = None,
) -> list[str]:
    """Fail-closed check for omitted required cover parts or duplicate part names."""
    mat = materials or load_materials()
    errors: list[str] = []
    seen: set[str] = set()
    for nm in part_names:
        if nm in seen:
            errors.append(f"duplicate_part_double_count:{nm}")
        seen.add(nm)
    required = mat.get("required_parts_by_cover", {}).get(cover_id, [])
    for req in required:
        if req not in seen:
            errors.append(f"omitted_required_part:{req}")
    return errors


def validate_negative_controls(
    *,
    assign_bulk_fill_to_textile: bool = False,
    textile_volume_ml: float = 30.641,
    equiv_thickness_mm: float = 0.56,
    pigment_wt_pct: float = 2.0,
    liner_wall_per_side_mm: float = 0.40,
    inter_finger_gap_mm: float = 1.55,
    pearl_double_count_liner: bool = False,
    cuff_double_count_collar_and_ring: bool = False,
    fastener_double_count_bare_m2x6: bool = False,
    treat_dip_cup_tpu95a_as_qualified: bool = False,
    metal_adhesive_chemistry: str = "neutral_alkoxy",
    source_id: str = "S04",
    materials: dict[str, Any] | None = None,
) -> list[str]:
    """Return a list of violation strings; empty list means all guardrails pass."""
    mat = materials or load_materials()
    violations: list[str] = []
    if not source_id or not source_id.strip():
        violations.append("missing_authoritative_source_id")
    if assign_bulk_fill_to_textile:
        violations.append(
            f"bulk_fill_on_textile_forbidden:cannot_multiply_{textile_volume_ml:.3f}mL_by_solid_polymer_density"
        )
    max_t = float(mat["shell_guardrails"]["max_thin_shell_equiv_thickness_mm"])
    if equiv_thickness_mm <= 0.0:
        violations.append("non_positive_shell_thickness")
    elif equiv_thickness_mm > max_t:
        violations.append(f"display_solid_or_closed_wrist_trap:{equiv_thickness_mm:.2f}mm>{max_t:.2f}mm")
    cap = float(mat["authoritative_materials"]["pt_silicone_dragon_skin_10"]["pigment_max_wt_pct"])
    if pigment_wt_pct < 0.0 or pigment_wt_pct > cap:
        violations.append(f"silc_pig_cure_inhibition_risk:{pigment_wt_pct:.2f}wt%_exceeds_{cap:.1f}wt%")
    if liner_wall_per_side_mm <= 0.0:
        violations.append("non_positive_liner_wall")
    elif 2.0 * liner_wall_per_side_mm > inter_finger_gap_mm:
        violations.append(
            f"coated_liner_inter_finger_clash:2x{liner_wall_per_side_mm:.2f}mm>{inter_finger_gap_mm:.2f}mm"
        )
    if pearl_double_count_liner:
        violations.append("pearl_composite_double_count:liner_shares_shell_volume_do_not_add_full_cast_plus_liner")
    if cuff_double_count_collar_and_ring:
        violations.append("cuff_double_count:side_entry_collar_replaces_placeholder_ring_never_sum_both")
    if fastener_double_count_bare_m2x6:
        violations.append("fastener_double_count:4xM2x8_replaces_bare_4xM2x6_use_incremental_delta_only")
    if treat_dip_cup_tpu95a_as_qualified:
        violations.append("distal_slip_cup_tpu95a_unqualified:primary_is_cast_40_60A_elastomer")
    if metal_adhesive_chemistry.lower() == "acetoxy":
        violations.append("acetoxy_rtv_corrosion_risk_near_metal_chassis")
    return violations


def audit_historical_tip_handouts(
    live_plate_middle_cup_mm3: float | None,
    live_plate_middle_nail_mm3: float | None,
    materials: dict[str, Any] | None = None,
) -> dict[str, Any]:
    """Compare historical cast57 (0.80/1.02 mL) vs cast65 (0.72/0.94 mL) vs current release."""
    mat = materials or load_materials()
    h = mat["historical_tip_handouts"]
    c57 = h["cast57_unseated"]
    c65 = h["cast65_seated"]
    delta_57_65_mm3 = round(c57["net_sleeve_mm3"] - c65["net_sleeve_mm3"], 2)
    out: dict[str, Any] = {
        "cast57_unseated_net_ml": c57["net_sleeve_ml"],
        "cast57_unseated_total_ml": c57["total_fill_ml"],
        "cast65_seated_net_ml": c65["net_sleeve_ml"],
        "cast65_seated_total_ml": c65["total_fill_ml"],
        "nail61_seat_displacement_mm3": delta_57_65_mm3,
        "cast57_stale_vs_cast65_flag": abs(c57["net_sleeve_mm3"] - c65["net_sleeve_mm3"]) > 50.0,
        "live_plate_middle_dip_cup_mm3": round(live_plate_middle_cup_mm3, 2) if live_plate_middle_cup_mm3 is not None else None,
        "live_plate_middle_dip_nail_mm3": round(live_plate_middle_nail_mm3, 2) if live_plate_middle_nail_mm3 is not None else None,
    }
    if live_plate_middle_cup_mm3 is not None:
        out["live_cup_vs_cast65_seated_delta_mm3"] = round(live_plate_middle_cup_mm3 - c65["net_sleeve_mm3"], 2)
        out["live_cup_vs_cast57_unseated_delta_mm3"] = round(live_plate_middle_cup_mm3 - c57["net_sleeve_mm3"], 2)
    if live_plate_middle_nail_mm3 is not None:
        out["live_nail_vs_cast65_nail61_delta_mm3"] = round(live_plate_middle_nail_mm3 - c65["nail61_volume_mm3"], 2)
    return out


def _compute_cover_audit(
    cover_id: str,
    source_mode: str,
    module_or_manifest: str,
    pose: str,
    records: list[PartRecord],
    materials: dict[str, Any],
    *,
    strict_completeness: bool = True,
) -> CoverAudit:
    am = materials["authoritative_materials"]
    base = materials["baselines_kept_separate"]

    if strict_completeness:
        comp_errs = validate_cover_completeness(cover_id, [r.name for r in records], materials)
        if comp_errs:
            raise ValueError(f"Cover completeness failure ({cover_id}): {'; '.join(comp_errs)}")

    by_cat: dict[str, float] = {}
    tot_v = 0.0
    tot_a = 0.0
    all_have_area = True
    one_sided_skin_cm2: float | None = None
    inadequacy_flags: list[str] = []

    for r in records:
        if r.volume_mm3 <= 0.0:
            raise ValueError(f"Non-positive volume on {r.name}: {r.volume_mm3}")
        by_cat[r.category] = round(by_cat.get(r.category, 0.0) + r.volume_mm3, 2)
        tot_v += r.volume_mm3
        if r.area_mm2 is None:
            all_have_area = False
        else:
            tot_a += r.area_mm2
        if r.one_sided_area_cm2 is not None:
            one_sided_skin_cm2 = round((one_sided_skin_cm2 or 0.0) + r.one_sided_area_cm2, 2)
        inadequacy_flags.extend(f"{r.name}:{f}" for f in r.flags)

    mass_breakdown: dict[str, tuple[float, float]] = {}
    stretch_cut_cm2: tuple[float, float] | None = None
    casting_mix_ml: tuple[float, float] | None = None

    rho_petg = float(am["petg_solid"]["density_g_cm3"])
    petg_fill_lo, petg_fill_hi = am["petg_solid"]["printed_fill_factor_range"]
    rho_tpu_lo = float(am["tpu_95a"]["density_g_cm3"])
    rho_tpu_hi = float(am["tpu_95a"]["density_upper_g_cm3"])
    tpu_fill_lo, tpu_fill_hi = am["tpu_95a"]["printed_fill_factor_range"]
    rho_sil = float(am["pt_silicone_dragon_skin_10"]["density_g_cm3"])
    cup_rho_lo, cup_rho_hi = am["distal_slip_cup_elastomer_40_60a"]["density_g_cm3_range"]
    film_rho_lo, film_rho_hi = am["thin_film_nail_polymer"]["density_g_cm3_range"]

    # 1. Hollow textile shell (A Seam) — area x GSM ONLY, never bulk solid fill!
    if "hollow_textile_shell" in by_cat:
        if one_sided_skin_cm2 is None:
            raise ValueError(f"{cover_id}: hollow_textile_shell requires surface area (cannot price from bulk volume)")
        knit = am["uncoated_warp_knit_pa_ea"]
        ease_area = float(knit["ease_circ"]) * float(knit["ease_axial"])
        lap_lo, lap_hi = knit["seam_lap_area_factor_range"]
        cut_lo = round(one_sided_skin_cm2 * ease_area, 1)
        cut_hi = round(one_sided_skin_cm2 * ease_area * lap_hi, 1)
        stretch_cut_cm2 = (cut_lo, cut_hi)
        gsm_lo, gsm_hi = knit["gsm_range"]
        mass_breakdown["uncoated_vapor_knit_textile"] = (
            round((cut_lo / 1e4) * gsm_lo, 2),
            round((cut_hi / 1e4) * gsm_hi, 2),
        )
        # Respect existing 0.14 mm film spec on Seam nails/pads
        sf = am["seam_014_film_and_tape"]
        sfa_lo, sfa_hi = sf["seam_nail_and_pad_film_area_cm2_range"]
        mass_breakdown["seam_014mm_undernail_and_pad_film"] = (
            round((sfa_lo / 1e4) * float(sf["areal_mass_g_m2_est"]), 2),
            round((sfa_hi / 1e4) * float(sf["areal_mass_g_m2_est"]), 2),
        )
        bemis_hi = round((36.0 / 1e4) * float(am["bemis_3415_seam_film"]["gsm_per_25um"]) * 2.0, 2)
        mass_breakdown["optional_offhand_bemis_3415_seam"] = (0.0, bemis_hi)
        inadequacy_flags.append(
            f"textile_shell_volume_is_envelope_only:{by_cat['hollow_textile_shell']/1000:.3f}mL_use_area_x_GSM_not_bulk_fill"
        )

    # 2. Hollow elastomer / composite shell (B Pearl) — liner shares shell volume (no double-count)
    if "hollow_elastomer_composite_shell" in by_cat or "hollow_elastomer_shell" in by_cat:
        if one_sided_skin_cm2 is None:
            raise ValueError(f"{cover_id}: hollow_elastomer_composite_shell requires surface area for liner mass")
        v_ml = (by_cat.get("hollow_elastomer_composite_shell", 0.0) + by_cat.get("hollow_elastomer_shell", 0.0)) / 1000.0
        liner = am["pearl_seamless_knit_liner"]
        disp_lo, disp_hi = liner["silicone_volume_displacement_frac_range"]
        liner_m_lo = (one_sided_skin_cm2 / 1e4) * float(liner["gsm_range"][0])
        liner_m_hi = (one_sided_skin_cm2 / 1e4) * float(liner["gsm_range"][1])
        sil_comp_lo = v_ml * (1.0 - disp_hi) * rho_sil
        sil_comp_hi = v_ml * (1.0 - disp_lo) * rho_sil
        sil_pure = v_ml * rho_sil
        mass_breakdown["pearl_skin_liner_composite_or_pure_cast"] = (
            round(liner_m_lo + sil_comp_lo, 2),
            round(max(sil_pure, liner_m_hi + sil_comp_hi), 2),
        )
        ov_lo, ov_hi = am["pt_silicone_dragon_skin_10"]["casting_mix_overhead_full_hand_range"]
        casting_mix_ml = (round(v_ml * (1.0 - disp_hi) * ov_lo, 2), round(v_ml * ov_hi, 2))
        inadequacy_flags.append(
            f"pearl_shell_volume_shared_between_liner_and_silicone:{v_ml:.3f}mL_no_double_counting"
        )

    # 3. Rigid PETG shells (Plate)
    if "rigid_shell_petg" in by_cat:
        v_ml = by_cat["rigid_shell_petg"] / 1000.0
        mass_breakdown["rigid_petg_shells"] = (
            round(v_ml * rho_petg * petg_fill_lo, 2),
            round(v_ml * rho_petg * petg_fill_hi, 2),
        )

    # 4. Distal finger slip cups (Plate — primary cast 40-60A elastomer; TPU 95A unqualified)
    if "distal_slip_cup_cast_40_60a" in by_cat:
        v_ml = by_cat["distal_slip_cup_cast_40_60a"] / 1000.0
        mass_breakdown["distal_slip_cups_cast_40_60A_x4"] = (
            round(v_ml * cup_rho_lo, 2),
            round(v_ml * cup_rho_hi, 2),
        )
        casting_mix_ml = (round(v_ml * 1.25, 2), round(4.0 * 5.0, 2))

    # 5. Soft thumb cap (plate_thumb_ip_shell — TPU 95A, NOT PETG)
    if "soft_thumb_cap_tpu" in by_cat:
        v_ml = by_cat["soft_thumb_cap_tpu"] / 1000.0
        mass_breakdown["thumb_ip_soft_cap_tpu95a"] = (
            round(v_ml * rho_tpu_lo * tpu_fill_lo, 2),
            round(v_ml * rho_tpu_hi * tpu_fill_hi, 2),
        )

    # 6. Soft TPU pads / palm grip
    if "soft_pad_tpu" in by_cat:
        v_ml = by_cat["soft_pad_tpu"] / 1000.0
        mass_breakdown["soft_tpu_pads_or_palm_grip"] = (
            round(v_ml * rho_tpu_lo * tpu_fill_lo, 2),
            round(v_ml * rho_tpu_hi * tpu_fill_hi, 2),
        )

    # 7. Nails: Plate PETG vs Seam/Pearl formed thin-film nails
    if "rigid_nail_petg" in by_cat:
        v_ml = by_cat["rigid_nail_petg"] / 1000.0
        mass_breakdown["rigid_petg_nails_x5"] = (
            round(v_ml * rho_petg * petg_fill_lo, 2),
            round(v_ml * rho_petg * petg_fill_hi, 2),
        )
    if "thin_film_nail" in by_cat:
        v_ml = by_cat["thin_film_nail"] / 1000.0
        mass_breakdown["thin_film_nails_x5"] = (
            round(v_ml * film_rho_lo, 2),
            round(v_ml * film_rho_hi, 2),
        )

    # 8. Silicone grip dots
    if "silicone_dots" in by_cat:
        v_ml = by_cat["silicone_dots"] / 1000.0
        mass_breakdown["silicone_grip_dots"] = (round(v_ml * rho_sil, 3), round(v_ml * rho_sil * 1.2, 3))

    # 9. Wrist collar / cuff — dispatched strictly by released material (PETG vs historical TPU)
    cuff_cfg = am["cuff_unmodeled_cord_and_skirt"]
    cord_lo, cord_hi = cuff_cfg["elastic_cord_1mm_g_range"]
    skirt_lo, skirt_hi = cuff_cfg["inner_skirt_bond_g_range"]
    if "removable_cuff_petg" in by_cat:
        v_ml = by_cat["removable_cuff_petg"] / 1000.0
        mass_breakdown["openable_petg_wrist_collar"] = (
            round(v_ml * rho_petg * petg_fill_lo, 2),
            round(v_ml * rho_petg * petg_fill_hi, 2),
        )
        mass_breakdown["unmodeled_1mm_cord_and_inner_skirt"] = (
            round(cord_lo + skirt_lo, 2),
            round(cord_hi + skirt_hi, 2),
        )
    elif "removable_cuff_tpu" in by_cat:
        v_ml = by_cat["removable_cuff_tpu"] / 1000.0
        mass_breakdown["historical_closed_tpu_fitup_ring"] = (
            round(v_ml * rho_tpu_lo * tpu_fill_lo, 2),
            round(v_ml * rho_tpu_hi * tpu_fill_hi, 2),
        )
    elif cover_id in ("seam", "pearl"):
        fb_lo, fb_hi = cuff_cfg["unmodeled_collar_fallback_g_range"]
        mass_breakdown["unmodeled_side_entry_collar_cord_and_skirt"] = (
            round(fb_lo + cord_lo + skirt_lo, 2),
            round(fb_hi + cord_hi + skirt_hi, 2),
        )

    # 10. Incremental consumables & fastener deltas ONLY (no double-counting bare 844.5035 g screws!)
    fd = am["incremental_fastener_deltas"]
    if cover_id in ("seam", "pearl") or "hollow_textile_shell" in by_cat or "hollow_elastomer_composite_shell" in by_cat:
        mass_breakdown["incremental_fastener_delta_vs_bare"] = (0.0, 0.0)
        bl_lo, bl_hi = am["sil_poxy_adhesive"]["bondline_mass_hand_g_range"]
        mass_breakdown["unmodeled_sil_poxy_bondlines"] = (bl_lo, bl_hi)
    elif cover_id == "plate" or "rigid_shell_petg" in by_cat:
        delta_4 = round(
            int(fd["plate_dorsal_m2x8_replaces_m2x6_qty"])
            * (float(fd["m2x8_ss_each_g"]) - float(fd["m2x6_ss_each_g"])),
            2,
        )
        mass_breakdown["incremental_fastener_delta_4xM2x8_replacing_M2x6"] = (delta_4, delta_4)
        psa = am["tape_3m_9731_psa"]
        a_lo, a_hi = psa["plate_panel_and_undernail_area_cm2_range"]
        mass_breakdown["unmodeled_3m_9731_psa_panels_and_undernails"] = (
            round((a_lo / 1e4) * float(psa["areal_mass_g_m2_est"]), 2),
            round((a_hi / 1e4) * float(psa["areal_mass_g_m2_est"]), 2),
        )

    inc_lo = round(sum(v[0] for v in mass_breakdown.values()), 2)
    inc_hi = round(sum(v[1] for v in mass_breakdown.values()), 2)
    bare_g = float(base["bare_wired_mechanism_g"])
    h_lo, h_hi = float(base["harness_unmodeled_g_range"][0]), float(base["harness_unmodeled_g_range"][1])

    return CoverAudit(
        cover_id=cover_id,
        source_mode=source_mode,
        module_or_manifest=module_or_manifest,
        pose=pose,
        part_count=len(records),
        total_cad_volume_mm3=round(tot_v, 2),
        total_cad_volume_ml=round(tot_v / 1000.0, 3),
        total_cad_area_mm2=round(tot_a, 1) if all_have_area else None,
        by_category_mm3=by_cat,
        one_sided_skin_area_cm2=one_sided_skin_cm2,
        stretch_cut_area_cm2_range=stretch_cut_cm2,
        casting_mix_ml_range=casting_mix_ml,
        mass_breakdown_g=mass_breakdown,
        cover_incremental_mass_g_range=(inc_lo, inc_hi),
        bare_mechanism_g=bare_g,
        harness_unmodeled_g_range=(h_lo, h_hi),
        combined_hand_total_g_range=(round(bare_g + h_lo + inc_lo, 2), round(bare_g + h_hi + inc_hi, 2)),
        inadequacy_flags=inadequacy_flags,
        parts=records,
    )


def audit_cover_parts(
    cover_id: str,
    module_spec: str,
    pose: str,
    parts: list[Any],
    materials: dict[str, Any] | None = None,
    *,
    strict_completeness: bool = True,
) -> CoverAudit:
    """Measure live OCCT CAD parts for one cover."""
    mat = materials or load_materials()
    max_thin = float(mat["shell_guardrails"]["max_thin_shell_equiv_thickness_mm"])
    records: list[PartRecord] = []

    for p in parts:
        sh = p.shape
        vol = float(sh.Volume())
        area = float(sh.Area())
        nsol = len(sh.Solids())
        nsh = len(sh.Shells())
        bb = sh.BoundingBox()
        t_eq = (2.0 * vol / area) if area > 0.0 else 0.0
        cat, flags = classify_part(p.name, str(p.material), str(p.process), t_eq, max_thin, mat)
        one_sided = None
        if cat in ("hollow_textile_shell", "hollow_elastomer_shell", "hollow_elastomer_composite_shell"):
            one_sided = round((area / 2.0) / 100.0, 2)
            if bb.ymin > -1.0 and cover_id in ("pearl", "organic"):
                flags.append(f"open_wrist_starts_at_Y={bb.ymin:.1f}mm_requires_separate_cuff_collar")
        records.append(
            PartRecord(
                name=p.name,
                material=str(p.material),
                process=str(p.process),
                solids=nsol,
                shells=nsh,
                volume_mm3=round(vol, 2),
                area_mm2=round(area, 1),
                equiv_thickness_2v_over_a_mm=round(t_eq, 3),
                one_sided_area_cm2=one_sided,
                category=cat,
                y_min_mm=round(float(bb.ymin), 2),
                y_max_mm=round(float(bb.ymax), 2),
                flags=flags,
            )
        )
    return _compute_cover_audit(
        cover_id, "live_cad", module_spec, pose, records, mat, strict_completeness=strict_completeness
    )


def audit_from_manifest(
    cover_id: str,
    manifest_path: Path,
    materials: dict[str, Any] | None = None,
    *,
    expected_skeleton_sha256: str | None = None,
    strict_completeness: bool = True,
) -> CoverAudit:
    """Fail-closed audit directly from a strict validated final release ``manifest.json``."""
    mat = materials or load_materials()
    max_thin = float(mat["shell_guardrails"]["max_thin_shell_equiv_thickness_mm"])
    data = json.loads(manifest_path.read_text(encoding="utf-8"))

    if data.get("schema") != MANIFEST_SCHEMA:
        raise ValueError(f"Unsupported manifest schema: {data.get('schema')!r} (expected {MANIFEST_SCHEMA!r})")
    if data.get("errors"):
        raise ValueError(f"Non-empty manifest errors (not a strict final release): {data['errors']}")
    if expected_skeleton_sha256 and data.get("skeleton_sha256") != expected_skeleton_sha256:
        raise ValueError(
            f"Skeleton SHA-256 mismatch: {data.get('skeleton_sha256')!r} != {expected_skeleton_sha256!r}"
        )

    cover_groups = {"balanced", "organic", "mechanical"}
    records: list[PartRecord] = []
    for row in data.get("parts", []):
        if row.get("process") == "reference":
            continue
        grp = str(row.get("group", "")).lower()
        if grp and grp not in cover_groups:
            continue
        vol = float(row["volume_mm3"])
        if vol <= 0.0:
            raise ValueError(f"Invalid manifest volume_mm3 on {row['name']}: {vol}")
        if not row.get("stl_sha256"):
            raise ValueError(f"Missing stl_sha256 in strict manifest for {row['name']}")

        area = float(row["area_mm2"]) if row.get("area_mm2") is not None else None
        if area is None and row.get("stl"):
            stl_file = manifest_path.parent / row["stl"]
            if stl_file.exists():
                import trimesh
                mesh = trimesh.load_mesh(stl_file, process=False)
                area = float(mesh.area)

        t_eq = (2.0 * vol / area) if (area is not None and area > 0.0) else None
        cat, flags = classify_part(
            row["name"], str(row.get("material", "")), str(row.get("process", "")), t_eq, max_thin, mat
        )
        one_sided = None
        if cat in ("hollow_textile_shell", "hollow_elastomer_shell", "hollow_elastomer_composite_shell"):
            if area is None:
                raise ValueError(f"Manifest part {row['name']} needs area_mm2 or linked STL to compute textile/liner area")
            one_sided = round((area / 2.0) / 100.0, 2)

        records.append(
            PartRecord(
                name=row["name"],
                material=str(row["material"]),
                process=str(row["process"]),
                solids=1,
                shells=1,
                volume_mm3=round(vol, 2),
                area_mm2=round(area, 1) if area is not None else None,
                equiv_thickness_2v_over_a_mm=round(t_eq, 3) if t_eq is not None else None,
                one_sided_area_cm2=one_sided,
                category=cat,
                y_min_mm=None,
                y_max_mm=None,
                flags=flags,
            )
        )

    if not records:
        raise ValueError(f"No cover parts found in manifest {manifest_path}")

    return _compute_cover_audit(
        cover_id,
        "strict_manifest",
        str(manifest_path),
        str(data.get("pose", "neutral")),
        records,
        mat,
        strict_completeness=strict_completeness,
    )


def _load_cover_parts(module_spec: str) -> tuple[str, list[Any]]:
    bits = module_spec.split(":")
    mod_name = bits[0]
    fn_name = bits[1] if len(bits) > 1 and bits[1] else "build"
    pose = bits[2] if len(bits) > 2 else ""
    mod = importlib.import_module(mod_name)
    fn = getattr(mod, fn_name)
    parts = fn(pose) if pose else fn()
    return (pose or "neutral"), parts


def audit_all_covers(
    cover_specs: dict[str, str] | None = None,
    manifest_specs: dict[str, Path] | None = None,
    materials: dict[str, Any] | None = None,
    *,
    expected_skeleton_sha256: str | None = None,
) -> dict[str, Any]:
    """Run audits from strict manifests and/or live CAD modules."""
    mat = materials or load_materials()
    pjson = HAND20_ROOT / "slim" / "architecture" / "profile.json"
    profile_sha = hashlib.sha256(pjson.read_bytes()).hexdigest() if pjson.exists() else "missing"

    audits: dict[str, CoverAudit] = {}
    plate_mid_cup: float | None = None
    plate_mid_nail: float | None = None

    if manifest_specs:
        for cid, mpath in manifest_specs.items():
            audits[cid] = audit_from_manifest(
                cid, mpath, mat, expected_skeleton_sha256=expected_skeleton_sha256
            )
    else:
        specs = cover_specs or {
            "seam": "slim.balanced:build:neutral",
            "pearl": "slim.organic:build:neutral",
            "plate": "slim.mechanical:build",
        }
        for cid, spec in specs.items():
            pose, parts = _load_cover_parts(spec)
            audits[cid] = audit_cover_parts(cid, spec, pose, parts, mat)

    for aud in audits.values():
        for pr in aud.parts:
            if pr.name == "plate_middle_dip_cup":
                plate_mid_cup = pr.volume_mm3
            elif pr.name == "plate_middle_dip_nail":
                plate_mid_nail = pr.volume_mm3

    tip_cmp = audit_historical_tip_handouts(plate_mid_cup, plate_mid_nail, mat)
    return {
        "schema": "hand20.skin_material_audit.v3",
        "profile_json_sha256": profile_sha,
        "baselines_kept_separate": mat["baselines_kept_separate"],
        "thickness_definitions": mat["thickness_definitions"],
        "historical_tip_comparison": tip_cmp,
        "covers": {k: asdict(v) for k, v in audits.items()},
    }


def write_outputs(report: dict[str, Any], out_dir: Path, prefix: str) -> dict[str, str]:
    out_dir.mkdir(parents=True, exist_ok=True)
    json_path = out_dir / f"{prefix}_skin_material.json"
    csv_path = out_dir / f"{prefix}_trial_table.csv"
    md_path = out_dir / f"{prefix}_skin_material_report.md"

    json_path.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")

    with csv_path.open("w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow([
            "cover_id", "source_mode", "part_count", "cad_volume_ml",
            "one_sided_skin_area_cm2", "stretch_cut_cm2_lo", "stretch_cut_cm2_hi",
            "casting_mix_ml_lo", "casting_mix_ml_hi",
            "cover_incremental_g_lo", "cover_incremental_g_hi",
            "combined_with_bare_and_harness_g_lo", "combined_with_bare_and_harness_g_hi",
            "key_flags",
        ])
        for cid, c in report["covers"].items():
            sc = c["stretch_cut_area_cm2_range"] or ("", "")
            cm = c["casting_mix_ml_range"] or ("", "")
            inc = c["cover_incremental_mass_g_range"]
            tot = c["combined_hand_total_g_range"]
            w.writerow([
                cid, c["source_mode"], c["part_count"], c["total_cad_volume_ml"],
                c["one_sided_skin_area_cm2"] or "", sc[0], sc[1], cm[0], cm[1],
                inc[0], inc[1], tot[0], tot[1], "; ".join(c["inadequacy_flags"]),
            ])

    base = report["baselines_kept_separate"]
    lines = [
        f"# HAND20 Slim Skin-Material Burden Audit (`{prefix}`, v3)",
        "",
        f"- **Profile SHA-256:** `{report['profile_json_sha256']}`",
        f"- **Kept strictly separate:** Bare wired mechanism = `{base['bare_wired_mechanism_g']:.4f} g`; unmodeled harness = `+{base['harness_unmodeled_g_range'][0]:.0f}–{base['harness_unmodeled_g_range'][1]:.0f} g`.",
        "- **Thickness definitions:** `2V/A` = closed-solid mean wall proxy; actual geometric thickness = normal CAD wall; supplied film thickness = commercial sheet/film gauge (`0.14 mm` Seam film spec; nominal thin-film nails formed over Kobra-printed forms, not `0.4 mm` FDM prints).",
        "",
        "| Cover | Mode | Parts | CAD Vol (mL) | 1-Sided Area (cm²) | Cover Incremental (g) | Combined w/ Bare + Harness (g) |",
        "|---|---|---:|---:|---:|---:|---:|",
    ]
    for cid, c in report["covers"].items():
        area_s = f"{c['one_sided_skin_area_cm2']:.1f}" if c["one_sided_skin_area_cm2"] else "N/A"
        inc = c["cover_incremental_mass_g_range"]
        tot = c["combined_hand_total_g_range"]
        lines.append(
            f"| `{cid}` | `{c['source_mode']}` | {c['part_count']} | `{c['total_cad_volume_ml']:.3f}` | {area_s} | **`{inc[0]:.2f}–{inc[1]:.2f}`** | `{tot[0]:.2f}–{tot[1]:.2f}` |"
        )
    lines.extend(["", "## Per-Cover Mass Breakdown", ""])
    for cid, c in report["covers"].items():
        lines.append(f"### `{cid}` (`{c['module_or_manifest']}`)")
        for k, (lo, hi) in c["mass_breakdown_g"].items():
            lines.append(f"- `{k}`: `{lo:.2f}–{hi:.2f} g`")
        for fl in c["inadequacy_flags"]:
            lines.append(f"- **Flag:** `{fl}`")
        lines.append("")

    md_path.write_text("\n".join(lines), encoding="utf-8")
    return {"json": str(json_path), "csv": str(csv_path), "md": str(md_path)}


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--out-dir", type=Path, required=True)
    ap.add_argument("--prefix", default="p58")
    ap.add_argument("--manifest", action="append", help="Strict final release: id=/abs/path/manifest.json")
    ap.add_argument("--cover", action="append", help="Live CAD module: id=module[:func[:pose]]")
    ap.add_argument("--expected-skeleton-sha256", default=None)
    args = ap.parse_args()

    if str(HAND20_ROOT) not in sys.path:
        sys.path.insert(0, str(HAND20_ROOT))

    mspecs = None
    if args.manifest:
        mspecs = {}
        for item in args.manifest:
            cid, path_s = item.split("=", 1)
            mspecs[cid.strip()] = Path(path_s.strip())

    cspecs = None
    if args.cover:
        cspecs = {}
        for item in args.cover:
            cid, spec = item.split("=", 1)
            cspecs[cid.strip()] = spec.strip()

    report = audit_all_covers(
        cover_specs=cspecs,
        manifest_specs=mspecs,
        expected_skeleton_sha256=args.expected_skeleton_sha256,
    )
    paths = write_outputs(report, args.out_dir, args.prefix)
    print(json.dumps({"prefix": args.prefix, "paths": paths, "profile_json_sha256": report["profile_json_sha256"]}, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
