"""Tests for qualification/nail_retention unpowered trial & 1:1 cut-reference kit (v6)."""
from __future__ import annotations

import csv
import json
import xml.etree.ElementTree as ET
from pathlib import Path

from qualification.nail_retention.kit import (
    BOND_STACKS,
    COUPONS,
    HOLD_CONDITIONS,
    OEM_PSA_REFERENCES,
    P1_BREP_METROLOGY,
    P2_BREP_METROLOGY,
    P4_C1_PRECISION_TRIAL,
    continuous_common_datum_margins,
    generate_kit,
)


def test_reconciled_p1_p2_and_oem_references():
    skus = {r["sku"] for r in OEM_PSA_REFERENCES}
    assert {"3M 9731", "3M 468MP", "3M 96042", "3M 91022", "3M 9472LE"} <= skus
    for r in OEM_PSA_REFERENCES:
        assert r["doc_id"] and r["source_url"].startswith("https://")
        assert r["installed_caliper_mm"] > 0.0
        assert r["unsupported_or_unlisted_substrates"]

    assert P1_BREP_METROLOGY["all_4_digits_min_gap_range_mm"] == [0.1114, 0.1150]
    assert P1_BREP_METROLOGY["all_4_digits_median_gap_range_mm"] == [0.1311, 0.1365]
    assert P1_BREP_METROLOGY["dry_wings_min_gap_range_mm"] == [0.0184, 0.0190]
    assert P2_BREP_METROLOGY["patch_mm"] == [10.0, 11.0]
    assert P2_BREP_METROLOGY["center_xy_mm"] == [1.00, 19.31]

    for b in BOND_STACKS:
        assert b["adhesive_status"] == "UNRESOLVED"
        for ref in b["source_refs"]:
            assert not ref.startswith(("X/", "/Users/")), f"No WIP/private paths allowed: {ref}"


def test_p4_precision_cut_trial_margins_and_negative_rejection_of_former_trims():
    # Selected precision-cut trial passes continuous common-datum check (+0.0481 P4a, +0.0536 P4b)
    peg, distal = (0.40, 17.00), (0.40, 23.40)
    p4a_peg = continuous_common_datum_margins((0.40, 13.625), (8.60, 0.85), (12.90, 14.35), True, peg)
    p4a_dst = continuous_common_datum_margins((0.40, 13.625), (8.60, 0.85), (12.90, 14.35), True, distal)
    assert min(*p4a_peg, *p4a_dst) == 0.0481 == P4_C1_PRECISION_TRIAL["strip_P4a"]["continuous_min_both_edges_margin_mm"]

    p4b_peg = continuous_common_datum_margins((0.40, 21.100), (5.20, 0.55), (20.55, 21.65), False, peg)
    p4b_dst = continuous_common_datum_margins((0.40, 21.100), (5.20, 0.55), (20.55, 21.65), False, distal)
    assert min(*p4b_peg, *p4b_dst) == 0.0536 == P4_C1_PRECISION_TRIAL["strip_P4b"]["continuous_min_both_edges_margin_mm"]

    assert P4_C1_PRECISION_TRIAL["combined_nominal_area_mm2"] == 10.17
    assert P4_C1_PRECISION_TRIAL["center_to_center_y_mm"] == 7.475
    assert P4_C1_PRECISION_TRIAL["dry_edge_to_edge_gap_mm"] == 6.775
    assert P4_C1_PRECISION_TRIAL["never_trim_or_place_by_eye"] is True
    assert P4_C1_PRECISION_TRIAL["uncalibrated_tooling_fails"] is True

    # Compact negative control: rejected former trims (8.60x1.05 & 6.00x0.75) FAIL at new calibrated tolerances
    old_p4a_peg = continuous_common_datum_margins((0.40, 13.625), (8.60, 1.05), (12.90, 14.35), True, peg)
    old_p4b_peg = continuous_common_datum_margins((0.40, 21.100), (6.00, 0.75), (20.55, 21.65), False, peg)
    assert min(old_p4a_peg) < 0.0, f"Former P4a 8.60x1.05 must fail calibrated check: {old_p4a_peg}"
    assert min(old_p4b_peg) < 0.0, f"Former P4b 6.00x0.75 must fail calibrated check: {old_p4b_peg}"

    by_id = {c["coupon_id"]: c for c in COUPONS}
    assert set(by_id) == {
        "P1_finger_nail_center",
        "P2_thumb_nail_center",
        "P4a_precision_8p60x0p85",
        "P4b_precision_5p20x0p55",
        "NEG1_liner_control",
    }
    assert by_id["P4a_precision_8p60x0p85"]["requires_calibrated_tooling"] is True
    assert by_id["P4b_precision_5p20x0p55"]["requires_calibrated_tooling"] is True
    assert "release liner" in by_id["NEG1_liner_control"]["bond_method"].lower()
    assert any("by eye" in h.lower() for h in HOLD_CONDITIONS)


def test_generate_kit_svg_csv_json_and_no_former_trims_or_private_paths(tmp_path: Path):
    paths = generate_kit(tmp_path)
    svg_p = Path(paths["svg"])
    csv_p = Path(paths["csv"])
    json_p = Path(paths["json"])

    svg_txt = svg_p.read_text(encoding="utf-8")
    root = ET.fromstring(svg_txt)
    assert root.attrib["width"] == "190.0mm"
    assert root.attrib["height"] == "248.0mm"
    assert 'x1="8" y1="24" x2="108" y2="24"' in svg_txt
    assert 'width="20" height="20"' in svg_txt
    for c in COUPONS:
        assert c["coupon_id"] in svg_txt
    assert "8.60 x 0.85" in svg_txt and "5.20 x 0.55" in svg_txt
    assert "NEVER trim or place P4 by eye" in svg_txt

    rows = list(csv.DictReader(csv_p.open(encoding="utf-8")))
    assert [r["coupon_id"] for r in rows] == [c["coupon_id"] for c in COUPONS]
    assert "bare_dry_fit_verified_yn" in rows[0]
    assert "tooling_caliper_verified_yn" in rows[0]
    assert all(r["inferred_bondline_mm"] == "" for r in rows)

    json_txt = json_p.read_text(encoding="utf-8")
    csv_txt = csv_p.read_text(encoding="utf-8")
    for txt in (svg_txt, json_txt, csv_txt):
        assert "X/" not in txt and "/Users/" not in txt
        assert "7.425" not in txt
        assert "26.39" not in txt
    assert "8.60x1.05" not in csv_txt and "6.00x0.75" not in csv_txt

    data = json.loads(json_txt)
    assert data["schema"] == "hand20.nail_retention_audit.v6"
    assert data["p4_c1_precision_trial"]["never_trim_or_place_by_eye"] is True
    assert data["p4_c1_precision_trial"]["mask_coordination_dimensions_only"]["aligned_with_thumb_stencil"] is True


def test_p4_dimensions_agree_with_thumb_stencil_module():
    from qualification.thumb_stencil import jig as stencil_jig

    p4a = P4_C1_PRECISION_TRIAL["strip_P4a"]
    p4b = P4_C1_PRECISION_TRIAL["strip_P4b"]
    assert (p4a["width_mm"], p4a["length_mm"]) == stencil_jig.P4A_TRIM_SIZE_MM
    assert (p4b["width_mm"], p4b["length_mm"]) == stencil_jig.P4B_TRIM_SIZE_MM
