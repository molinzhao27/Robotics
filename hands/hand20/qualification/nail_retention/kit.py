"""Generate a standalone 1:1 off-hand flat material-compatibility coupon template (SVG),
blank CSV measurement form, and primary-source bonding-stack audit JSON.

Pure Python, zero CAD/STL edits, zero WIP/private paths.
Matches current Plate CAD adhesive geometries:
  (a) P1 4 finger nails -> cast 40-60A elastomer cup: 3.5 x 6.0 mm center-only strip
      (integrated BRep 3D: min 0.111-0.115 mm, med 0.131-0.137 mm, max 0.139-0.149 mm;
      dry wings 0.018-0.019 mm; 0.130-0.132 mm film still exceeds local min)
  (b) P2 thumb nail -> printed TPU 95A cap:           10.0 x 11.0 mm center-only patch
      (analytic BRep: min 0.132, med 0.138, max 0.146 mm; cuticle/tip setback 2.61 mm)
  (c) P4 C1 .925 asymmetric TPU hood -> PETG tip:     unpowered precision-cut trial ONLY
      P4a (8.60 x 0.85 mm, center (+0.40, 13.625)) + P4b (5.20 x 0.55 mm, center (+0.40, 21.100)),
      10.17 mm^2 nom / 9.42 mm^2 min, 7.475 mm c/c, 6.775 mm dry gap; replaces rejected
      8.60 x 1.05 and 6.00 x 0.75 trims. NEVER trim or place by eye; calibrated tooling only.

STILL HOLD: No adhesives selected; cold-flow/squeeze-out, mask compliance, transfer,
sub-mm cutting, and peel/shear are unproven and require physical inspection.
Check bare parts and dry fit before any material. No hardware, certification, or retention claims.

Run from hands/hand20:
  python -m qualification.nail_retention.kit --out <dir>
"""
from __future__ import annotations

import argparse
import csv
import json
import math
from pathlib import Path
from typing import Any

# Primary-source OEM PSA reference table (no extrapolation to unlisted substrates).
OEM_PSA_REFERENCES: list[dict[str, Any]] = [
    {
        "sku": "3M 9731",
        "doc_id": "3M Double Coated Tape 9731 Technical Data Sheet (July 2011, pp. 2-3)",
        "installed_caliper_mm": 0.14,
        "liner_caliper_mm": "0.17 (58# PCK primary) + 0.07 (clear fluoropolymer PET secondary)",
        "carrier_and_orientation": "0.025 mm inextensible PET carrier; 0.041 mm 350 acrylic faceside -> HSE/PETG; 0.07 mm silicone backside -> silicone",
        "unsupported_or_unlisted_substrates": [
            "cured silicone rubber (omitted from TDS table)",
            "cast urethane",
            "printed PETG",
            "printed TPU 95A",
        ],
        "removal_risk": "PET carrier aids single-piece peel, but high-peel removal risks tearing 0.509-0.516 mm elastomer cup floors.",
        "source_url": "https://marianinc.com/wp-content/uploads/2020/03/3M-Double-Coated-Tape-9731.pdf",
    },
    {
        "sku": "3M 468MP",
        "doc_id": "3M Adhesive Transfer Tape 468MP TDS (Sept 2023, pp. 1-3) & 467MPR/468MPR TDS (Feb 2002, pp. 1-3)",
        "installed_caliper_mm": 0.13,
        "liner_caliper_mm": "0.11 (4.2 mil 58# PCK; 3.5 mil glassine on 468MPR)",
        "carrier_and_orientation": "Unsupported (carrierless) 200MP high-performance acrylic transfer tape; conforms better to curvature than PET-carrier tapes",
        "unsupported_or_unlisted_substrates": [
            "cured silicone rubber (explicitly NOT recommended for LSE/silicone)",
            "cast urethane (unlisted)",
            "printed PETG (unlisted)",
            "printed TPU 95A (unlisted; plasticizer/creep risk)",
        ],
        "removal_risk": "Carrierless permanent acrylic cannot peel in one sheet; leaves residue; heat removal risks warping PETG (HDT 69-78 C).",
        "source_url": "https://docs.rs-online.com/a85b/A700000016145490.pdf",
    },
    {
        "sku": "3M 96042",
        "doc_id": "3M 91022 / 96042 Technical Data (Jan 2011, pp. 1-2)",
        "installed_caliper_mm": 0.13,
        "liner_caliper_mm": "0.05 (2.0 mil white PET single liner)",
        "carrier_and_orientation": "0.025 mm inextensible PET carrier; 0.05 mm silicone adhesive on both sides",
        "unsupported_or_unlisted_substrates": [
            "cast urethane (unlisted)",
            "printed PETG (unlisted)",
            "printed TPU 95A (unlisted); lists Silicone 9.7 N/25 mm (24 h RT, 2 mil Al)",
        ],
        "removal_risk": "Inextensible PET carrier lifts on 0.018-0.019 mm curved wings; peel risks tearing thin elastomer floors.",
        "source_url": "https://static.findtape.com/specifications/3M-96042-DCT-Data-Sheet.pdf",
    },
    {
        "sku": "3M 91022",
        "doc_id": "3M 91022 / 96042 Technical Data (Jan 2011, pp. 1-2)",
        "installed_caliper_mm": 0.05,
        "liner_caliper_mm": "0.05 (2.0 mil white PET)",
        "carrier_and_orientation": "Unsupported (carrierless) 0.05 mm silicone transfer tape",
        "unsupported_or_unlisted_substrates": [
            "cast urethane (unlisted)",
            "printed PETG (unlisted)",
            "printed TPU 95A (unlisted); too thin (0.05 mm) for 0.131-0.149 mm central gap (crown float)",
        ],
        "removal_risk": "Carrierless transfer tape leaves residue on removal; floats in >0.10 mm crown gaps.",
        "source_url": "https://static.findtape.com/specifications/3M-96042-DCT-Data-Sheet.pdf",
    },
    {
        "sku": "3M 9472LE",
        "doc_id": "3M Adhesive Transfer Tape 9472LE (300LSE) TDS (ASTM D3652, pp. 1-2)",
        "installed_caliper_mm": 0.132,
        "liner_caliper_mm": "0.107 (4.2 mil 58# PCK)",
        "carrier_and_orientation": "Unsupported (carrierless) 300LSE acrylic transfer tape for LSE plastics (PP/PE/ABS)",
        "unsupported_or_unlisted_substrates": [
            "cured silicone rubber (incompatible)",
            "cast urethane (unlisted)",
            "printed PETG (unlisted)",
            "printed TPU 95A (unlisted)",
        ],
        "removal_risk": "High-tack carrierless acrylic tears/leaves residue; heat removal risks PETG distortion.",
        "source_url": "https://rapiddiecut.com/web/content/199828/3M%E2%84%A2%20Adhesive%20Transfer%20Tape%209472LE.pdf",
    },
]

# Reconciled integrated BRep 3D P1 finger metrology (3.5 x 6.0 mm center strip).
# Reconciles coarse exporter mesh (0.018/0.15 chord inflation + <=0.020 mm triangulation wing dip)
# and pre-integration candidate BRep against actual integrated slim.mechanical_digits solids.
P1_BREP_METROLOGY: dict[str, Any] = {
    "strip_mm": [3.5, 6.0],
    "strip_area_mm2": 21.0,
    "all_4_digits_min_gap_range_mm": [0.1114, 0.1150],
    "all_4_digits_median_gap_range_mm": [0.1311, 0.1365],
    "all_4_digits_max_gap_range_mm": [0.1388, 0.1493],
    "dry_wings_min_gap_range_mm": [0.0184, 0.0190],
    "reconciliation_note": (
        "True integrated BRep 3D clearance over 3.5 x 6.0 mm (preserved under 97ed7aab outer-only NAIL_SIDE_LIFT) "
        "is min 0.104-0.115 mm, med 0.121-0.137 mm, max 0.139-0.149 mm (dry wings 0.018-0.019 mm; 0.005-0.008 mm "
        "underside sampling chord sensitivity). Coarse exporter mesh (0.018/0.15) inflates curved center gaps by "
        "+0.006 to +0.024 mm and produces <=0.020 mm wing-dip triangulation artifacts; vertical dZ stays ~0.140 mm. "
        "Because 0.130-0.132 mm film still exceeds the local minimum, center preload before dry wings seat remains "
        "an unverified physical check (HOLD-2)."
    ),
    "digits": {
        "index": {
            "center_xy_mm": [0.44, 16.49],
            "cuticle_setback_mm": 3.34,
            "tip_setback_mm": 4.47,
            "brep_3d_min_med_max_mm": [0.1118, 0.1330, 0.1493],
            "dry_wings_brep_min_mm": 0.0184,
        },
        "middle": {
            "center_xy_mm": [0.06, 16.40],
            "cuticle_setback_mm": 3.30,
            "tip_setback_mm": 6.10,
            "brep_3d_min_med_max_mm": [0.1150, 0.1365, 0.1420],
            "dry_wings_brep_min_mm": 0.0190,
        },
        "ring": {
            "center_xy_mm": [-0.49, 15.92],
            "cuticle_setback_mm": 2.77,
            "tip_setback_mm": 4.29,
            "brep_3d_min_med_max_mm": [0.1114, 0.1328, 0.1417],
            "dry_wings_brep_min_mm": 0.0189,
        },
        "little": {
            "center_xy_mm": [-0.46, 15.01],
            "cuticle_setback_mm": 1.46,
            "tip_setback_mm": 2.84,
            "brep_3d_min_med_max_mm": [0.1143, 0.1311, 0.1388],
            "dry_wings_brep_min_mm": 0.0188,
        },
    },
}

# Definitive analytic BRep P2 thumb nail metrology (10.0 x 11.0 mm center patch, .925 thumb).
P2_BREP_METROLOGY: dict[str, Any] = {
    "patch_mm": [10.0, 11.0],
    "patch_area_mm2": 110.0,
    "center_xy_mm": [1.00, 19.31],
    "x_range_mm": [-4.00, 6.00],
    "y_range_mm": [13.81, 24.81],
    "cuticle_setback_mm": 2.61,
    "tip_setback_mm": 2.61,
    "nominal_brep_3d_mm": {"min": 0.1316, "median": 0.1383, "max": 0.1462},
}


def continuous_common_datum_margins(
    center_xy: tuple[float, float],
    size_wl: tuple[float, float],
    pocket_y: tuple[float, float],
    dry_edge_is_max_y: bool,
    pivot_xy: tuple[float, float],
    dx: float = 0.15,
    dy: float = 0.15,
    rot_deg: float = 1.0,
    cut_overall: float = 0.05,
) -> tuple[float, float]:
    """Exact analytical continuous Y margins (dry_band_margin, outer_edge_margin) for a rectangle
    rotated by +-rot_deg about common pivot_xy, shifted +-dx/+-dy, and grown by +cut_overall."""
    cx, cy = center_xy
    px, py = pivot_xy
    hw = 0.5 * (size_wl[0] + cut_overall)
    hl = 0.5 * (size_wl[1] + cut_overall)
    th = math.radians(rot_deg)
    y_min = float("inf")
    y_max = float("-inf")
    for sgn_t in (-1.0, 1.0):
        t = sgn_t * th
        ct, st = math.cos(t), math.sin(t)
        for sx in (-1.0, 1.0):
            for sy in (-1.0, 1.0):
                rx = (cx + sx * hw) - px
                ry = (cy + sy * hl) - py
                wy = py + rx * st + ry * ct
                y_min = min(y_min, wy - dy)
                y_max = max(y_max, wy + dy)
    if dry_edge_is_max_y:
        return round(pocket_y[1] - y_max, 4), round(y_min - pocket_y[0], 4)
    return round(y_min - pocket_y[0], 4), round(pocket_y[1] - y_max, 4)


# C1 internal two-strip .925 asymmetric thumb hood: unpowered precision-cut trial ONLY.
# Replaces rejected 8.60 x 1.05 & 6.00 x 0.75 trims.
P4_C1_PRECISION_TRIAL: dict[str, Any] = {
    "status": "UNPOWERED_PRECISION_CUT_TRIAL_ONLY_HOLD",
    "never_trim_or_place_by_eye": True,
    "uncalibrated_tooling_fails": True,
    "calibrated_envelope": {
        "dx_mm": 0.15,
        "dy_mm": 0.15,
        "rot_deg": 1.0,
        "cut_overall_mm": 0.05,
        "common_datums_xy_mm": {
            "peg_center": [0.40, 17.00],
            "distal_stop": [0.40, 23.40],
        },
    },
    "combined_nominal_area_mm2": 10.17,
    "combined_min_undersize_area_mm2": 9.42,
    "center_to_center_y_mm": 7.475,
    "dry_edge_to_edge_gap_mm": 6.775,
    "recessed_screw_band_y_mm": [14.35, 20.55],
    "recessed_screw_band_clearance_mm": 0.28,
    "screw_holes_xy_mm": [[-2.40, 17.00], [3.20, 17.00]],
    "screw_hole_pitch_mm": 5.60,
    "screw_teardrop_radius_mm": 2.15,
    "screw_fastener": "2x CBSST2-5 (M2x5, NOT M1.4)",
    "screw_head_brep_relief_mm": {
        "screw_1_min_med": [0.2323, 0.3816],
        "screw_2_min_med": [0.2331, 0.3826],
        "any_screw_hole_under_pad": False,
    },
    "proximal_pocket_xy_mm": [-4.60, 5.40, 12.90, 14.35],
    "distal_pocket_xy_mm": [-3.80, 4.60, 20.55, 21.65],
    "strip_P4a": {
        "center_xy_mm": [0.40, 13.625],
        "xy_mm": [-3.90, 4.70, 13.20, 14.05],
        "width_mm": 8.60,
        "length_mm": 0.85,
        "nominal_area_mm2": 7.31,
        "min_undersize_area_mm2": 6.84,
        "continuous_min_both_edges_margin_mm": 0.0481,
        "dry_margin_peg_distal_mm": [0.0491, 0.0481],
        "outer_margin_peg_distal_mm": [0.0501, 0.0511],
        "brep_27state_in_band_pct": 100.0,
        "brep_27state_gap_min_max_mm": [0.1322, 0.1469],
        "brep_27state_bore_clear_mm": 0.729,
    },
    "strip_P4b": {
        "center_xy_mm": [0.40, 21.100],
        "xy_mm": [-2.20, 3.00, 20.825, 21.375],
        "width_mm": 5.20,
        "length_mm": 0.55,
        "nominal_area_mm2": 2.86,
        "min_undersize_area_mm2": 2.58,
        "continuous_min_both_edges_margin_mm": 0.0536,
        "dry_margin_peg_distal_mm": [0.0536, 0.0546],
        "outer_margin_peg_distal_mm": [0.0549, 0.0539],
        "brep_27state_in_band_pct": 94.5,
        "brep_27state_gap_min_max_mm": [0.1226, 0.1443],
        "brep_27state_bore_clear_mm": 1.604,
    },
    "mask_coordination_dimensions_only": {
        "owner_module": "qualification/thumb_stencil/",
        "aligned_with_thumb_stencil": True,
        "aligned_mask_windows_mm": {
            "P4a_window": {"center_xy": [0.40, 13.625], "w_x_l": [8.60, 0.85]},
            "P4b_window": {"center_xy": [0.40, 21.100], "w_x_l": [5.20, 0.55]},
        },
        "printable_tooling_truth": (
            "Uncalibrated FDM cradle + 2D mask has +-0.40 mm worst-case slop and FAILS; "
            "only caliper-verified cradle + distal nose stop + indexed thin 2D mask approaches "
            "+-0.15 mm worst-case. Bare-part and dry-fit inspection is mandatory before any material."
        ),
    },
    "rejected_former_trims_under_calibrated_envelope": {
        "P4a_former_8p60x1p05": {
            "center_xy_mm": [0.40, 13.625],
            "size_mm": [8.60, 1.05],
            "reason": "Negative dry-band and outer-edge continuous margins under +-0.15 mm / +-1 deg / +0.05 mm cut",
        },
        "P4b_former_6p00x0p75": {
            "center_xy_mm": [0.40, 21.100],
            "size_mm": [6.00, 0.75],
            "reason": "Negative dry-band and outer-edge continuous margins under +-0.15 mm / +-1 deg / +0.05 mm cut",
        },
    },
    "unproven_physical_factors": [
        "No adhesive SKU selected (UNRESOLVED).",
        "Cold-flow / squeeze-out under seating pressure is unproven and can widen effective wet edges.",
        "2D mask compliance, liner transfer stretch, and sub-mm (0.55 mm / 0.85 mm) cutting repeatability are unproven.",
        "Empirical peel/shear retention on 10.17 mm^2 (9.42 mm^2 min) is unproven — physical inspection required.",
    ],
}

# Audited bonding stacks (all paths repo-relative; zero private/WIP host paths).
BOND_STACKS: list[dict[str, Any]] = [
    {
        "stack_id": "plate_finger_nails_x4_silicone_vs_urethane",
        "cover": "Plate (slim.mechanical)",
        "pair": "(a) Satin white PETG nail -> cast 40-60A urethane OR cast 40-60A silicone cup",
        "cad_vertical_offset_mm": 0.14,
        "cad_xy_perimeter_gap_mm": 0.08,
        "center_strip_common_mm": [3.5, 6.0],
        "brep_central_min_gap_range_mm": [0.1114, 0.1150],
        "brep_central_median_gap_range_mm": [0.1311, 0.1365],
        "brep_dry_wings_min_gap_range_mm": [0.0184, 0.0190],
        "metrology_note": (
            "Integrated BRep 3D over 3.5 x 6.0 mm center strips gives min 0.111-0.115 mm, "
            "med 0.131-0.137 mm, max 0.139-0.149 mm (dry wings 0.018-0.019 mm). Coarse exporter "
            "mesh (0.018/0.15) inflates gaps by +0.006 to +0.024 mm and causes <=0.020 mm wing-dip "
            "triangulation artifacts. A 0.130-0.132 mm film still exceeds the 0.111-0.115 mm local "
            "minimum and can preload center before wings seat (no flush-seat guarantee)."
        ),
        "adhesive_status": "UNRESOLVED",
        "existing_kit_covers_pair": False,
        "vendor_data_gap": "No OEM TDS certifies printed PETG to cast 40-60A silicone or cast 40-60A urethane.",
        "source_refs": ["slim/mechanical_digits.py", "slim/mechanical_sweep.py", "docs/evidence/research/glove.md:S12"],
    },
    {
        "stack_id": "plate_thumbnail_x1",
        "cover": "Plate (slim.mechanical)",
        "pair": "(b) Satin white PETG thumb nail -> printed TPU 95A cap (plate_thumb_ip_shell)",
        "cad_vertical_offset_mm": 0.14,
        "cad_xy_perimeter_gap_mm": 0.08,
        "center_patch_mm": [10.0, 11.0],
        "center_xy_mm": [1.00, 19.31],
        "brep_gap_min_med_max_mm": [0.1316, 0.1383, 0.1462],
        "metrology_note": (
            "Center-only 10.0 x 11.0 mm (110.0 mm^2) patch at (1.00, 19.31) with 2.61 mm cuticle/tip "
            "setbacks gives analytic BRep 3D gap 0.132-0.146 mm (med 0.138 mm). Neither PETG nor TPU 95A "
            "is silicone; avoid 3M 9731 silicone backside."
        ),
        "adhesive_status": "UNRESOLVED",
        "existing_kit_covers_pair": False,
        "vendor_data_gap": "3M 468MP, 9472LE, and 9731 TDS omit printed PETG and printed TPU 95A.",
        "source_refs": ["slim/mechanical_digits.py", "docs/evidence/research/glove.md:S12"],
    },
    {
        "stack_id": "plate_thumb_hood_to_tip",
        "cover": "Plate (slim.mechanical)",
        "pair": "(c) P4 C1 .925 TPU 95A hood (plate_thumb_ip_shell) -> PETG thumb tip (thumb_ip_tip)",
        "cad_vertical_offset_mm": 0.14,
        "precision_trial_area_nom_min_mm2": [10.17, 9.42],
        "fastener_interface": (
            "Two CBSST2-5 (M2x5, NOT M1.4) teardrop bores at (-2.40, 17.00) & (+3.20, 17.00) mm "
            "(5.60 mm pitch) inside recessed 0.28 mm dry band Y in [14.35, 20.55] mm; screw-head BRep "
            "relief min 0.232 / med 0.382 mm, dry band 100% clear in 2D"
        ),
        "precision_trial": P4_C1_PRECISION_TRIAL,
        "metrology_note": (
            "Selected unpowered precision-cut trial ONLY: P4a 8.60 x 0.85 mm at (+0.40, 13.625) + "
            "P4b 5.20 x 0.55 mm at (+0.40, 21.100) = 10.17 mm^2 nom / 9.42 mm^2 min (7.475 mm c/c, "
            "6.775 mm dry gap), replacing rejected 8.60x1.05 & 6.00x0.75 trims. Under calibrated "
            "+-0.15 mm XY, +-1 deg, +0.05 mm cut about common peg/distal datums, continuous min "
            "both-edges margin is +0.0481 mm (P4a) and +0.0536 mm (P4b); BRep 27-state gaps "
            "0.1322-0.1469 (P4a) and 0.1226-0.1443 (P4b). NEVER trim/place by eye; uncalibrated fails; "
            "cold-flow/squeeze-out, mask compliance, transfer, sub-mm cutting, and retention are unproven. HOLD."
        ),
        "adhesive_status": "UNRESOLVED",
        "existing_kit_covers_pair": False,
        "vendor_data_gap": "Zero OEM peel/shear data for sub-mm narrow TPU 95A strips on printed PETG.",
        "source_refs": ["slim/mechanical_digits.py", "slim/docs/mechanical_digits.md"],
    },
    {
        "stack_id": "pearl_film_nails_x5",
        "cover": "Pearl (slim.organic)",
        "pair": "0.10 mm white satin TPU film -> Pt-cure silicone skin (Dragon Skin 10 + <=3 wt% Silc Pig White)",
        "cad_bond_line_mm": 0.02,
        "cad_total_plate_mm": 0.16,
        "metrology_note": "Existing off-hand trial in qualification/pearl_nails/; real-skin bond remains UNRESOLVED.",
        "adhesive_status": "UNRESOLVED",
        "existing_kit_covers_pair": True,
        "existing_kit_path": "qualification/pearl_nails/",
        "vendor_data_gap": "3M 91022 TDS (Al backing) omits TPU film, Dragon Skin 10, and pigmented/matte silicone.",
        "source_refs": ["qualification/pearl_nails/README.md", "gloves/organic/README.md", "docs/evidence/research/glove.md:S04,S07"],
    },
    {
        "stack_id": "seam_film_nails_x5",
        "cover": "Seam (slim.balanced)",
        "pair": "0.08-0.11 mm white satin cast wrap film -> uncoated white PA/EA knit",
        "cad_proud_mm": 0.14,
        "metrology_note": "Existing off-hand scrap trial in qualification/seam_nails/ (no heat); knit adhesion remains UNRESOLVED.",
        "adhesive_status": "UNRESOLVED",
        "existing_kit_covers_pair": True,
        "existing_kit_path": "qualification/seam_nails/",
        "vendor_data_gap": "Neither 3M nor ORAFOL promises adhesion to stretch nylon/elastane knit.",
        "source_refs": ["qualification/seam_nails/README.md", "gloves/balanced/README.md"],
    },
]

# Offered bench coupons (rejected 8.60x1.05 & 6.00x0.75 removed; P4a 8.60x0.85 & P4b 5.20x0.55 precision-cut trial only).
COUPONS: list[dict[str, Any]] = [
    {
        "coupon_id": "P1_finger_nail_center",
        "interface": "(a) Finger nail -> cast cup",
        "is_negative_control": False,
        "requires_calibrated_tooling": False,
        "coupon_width_mm": 3.5,
        "coupon_length_mm": 6.0,
        "footprint_note": (
            "21.0 mm^2 center-only strip (integrated BRep 3D: min 0.111-0.115, med 0.131-0.137, "
            "max 0.139-0.149 mm; dry wings 0.018-0.019 mm; 0.130-0.132 film can preload before wing)"
        ),
        "top_stock": "Satin white PETG flat scrap (0.08-0.12 mm layer) or bare spare printed nail",
        "base_stock": "Cured cast 40-60A urethane OR silicone flat scrap (clean, dry; check dry fit first)",
        "bond_method": "Candidate screen only (UNRESOLVED): Urethane -> carrierless 468MP (0.13) / 9472LE (0.132); Silicone -> 96042 (0.13) / 9731 (0.14)",
        "manual_check": "Dry-fit bare parts first; 24 h RT dwell; flex 10x; check center preload vs dry wings",
    },
    {
        "coupon_id": "P2_thumb_nail_center",
        "interface": "(b) Thumb nail -> TPU 95A cap",
        "is_negative_control": False,
        "requires_calibrated_tooling": False,
        "coupon_width_mm": 10.0,
        "coupon_length_mm": 11.0,
        "footprint_note": (
            "110.0 mm^2 center-only patch at (1.00, 19.31), cuticle/tip setback 2.61 mm, "
            "BRep 3D gap 0.132-0.146 mm (med 0.138 mm)"
        ),
        "top_stock": "Satin white PETG flat scrap or bare spare thumb nail",
        "base_stock": "Printed white TPU 95A flat scrap (0.16 mm layer, clean, dry)",
        "bond_method": "Candidate screen only (UNRESOLVED): carrierless 3M 468MP (0.13 mm) or 3M 9472LE (0.132 mm); avoid 9731 silicone side",
        "manual_check": "Dry-fit bare parts first; 24 h RT dwell; flex TPU base 10x; light edge nudge all 4 sides",
    },
    {
        "coupon_id": "P4a_precision_8p60x0p85",
        "interface": "(c) P4 C1 Precision-Cut Trial ONLY (Proximal)",
        "is_negative_control": False,
        "requires_calibrated_tooling": True,
        "coupon_width_mm": 8.60,
        "coupon_length_mm": 0.85,
        "footprint_note": (
            "7.31 mm^2 nom / 6.84 mm^2 min at (+0.40, 13.625), Y in [13.20, 14.05]; continuous min "
            "both-edges margin +0.0481 mm under calibrated +-0.15 mm XY, +-1 deg, +0.05 mm cut; "
            "BRep 0.1322-0.1469 mm, bore clear +0.729 mm. NEVER trim or place by eye."
        ),
        "top_stock": "Printed white TPU 95A flat scrap (calibrated mask/jig ONLY; check bare dry fit first)",
        "base_stock": "Clean printed PETG flat scrap indexed to 2x M2x5 bores (5.60 mm pitch kept dry)",
        "bond_method": "UNRESOLVED: precision-cut trial only (never by eye); inspect sub-mm cut, transfer & squeeze-out under magnifier",
        "manual_check": "Verify bare dry fit & caliper jig first; 24 h RT dwell; inspect squeeze-out into Y[14.35, 20.55] dry band",
    },
    {
        "coupon_id": "P4b_precision_5p20x0p55",
        "interface": "(c) P4 C1 Precision-Cut Trial ONLY (Distal)",
        "is_negative_control": False,
        "requires_calibrated_tooling": True,
        "coupon_width_mm": 5.20,
        "coupon_length_mm": 0.55,
        "footprint_note": (
            "2.86 mm^2 nom / 2.58 mm^2 min at (+0.40, 21.100), Y in [20.825, 21.375]; continuous min "
            "both-edges margin +0.0536 mm under calibrated +-0.15 mm XY, +-1 deg, +0.05 mm cut; "
            "BRep 0.1226-0.1443 mm, bore clear +1.604 mm. Combined 10.17 mm^2 (7.475 c/c, 6.775 dry gap). NEVER by eye."
        ),
        "top_stock": "Printed white TPU 95A flat scrap (paired with P4a -> 10.17 mm^2 nom / 9.42 mm^2 min)",
        "base_stock": "Same clean printed PETG flat scrap, 6.775 mm dry edge gap from P4a across M2x5 screw band",
        "bond_method": "UNRESOLVED: precision-cut 0.55 mm trial only (never by eye); sub-mm cutting & squeeze-out unproven",
        "manual_check": "Verify bare dry fit & caliper jig first; 24 h RT dwell; inspect squeeze-out, edge lift & pull-off",
    },
    {
        "coupon_id": "NEG1_liner_control",
        "interface": "Negative control (chemical-free)",
        "is_negative_control": True,
        "requires_calibrated_tooling": False,
        "coupon_width_mm": 10.0,
        "coupon_length_mm": 11.0,
        "footprint_note": "110.0 mm^2 chemical-free failed control (matches P2 scrap size; factory PET release liner left in place)",
        "top_stock": "Satin white PETG flat scrap",
        "base_stock": "Same elastomer/TPU scrap WITH non-adhering PET release liner left in place",
        "bond_method": "No chemicals: leave factory release liner covering the bond face so adhesion is blocked",
        "manual_check": "24 h RT dwell; MUST separate effortlessly under light nudge to confirm test sensitivity",
    },
]

HOLD_CONDITIONS: list[str] = [
    "HOLD-1 (Edge lift / peel): Any visible edge lift or progressive peel during 10x manual base flex/roll or light edge nudge after 24 h room-temperature dwell.",
    "HOLD-2 (Curved 2-sided contact, preload & squeeze-out unresolved): Flat coupon pass NEVER qualifies curved fit or hardware release — verify bare dry fit first, then inspect real curved 2-sided contact without P1 center preload (0.130-0.132 film vs 0.111-0.115 min BRep gap), wing lift (0.018-0.019 mm), or P4 adhesive squeeze-out/overhang into the Y[14.35, 20.55] dry screw band.",
    "HOLD-3 (Material damage / residue): Any PETG crazing, white stress marks, substrate softening, or sticky residue after 24 h dwell.",
    "HOLD-4 (Insensitive test): NEG1_liner_control does not separate effortlessly compared to P1/P2 — stop and fix bench inspection sensitivity.",
    "HOLD-5 (Calibration / tooling error): Printed 100.0 mm or 20.0 mm scale bar off by > 0.3 mm, or P4 tooling uncalibrated (> +-0.15 mm XY / +-1 deg / +0.05 mm cut) — uncalibrated P4 FAILS; never trim or place P4 by eye.",
]


def _teardrop_points(cx: float, cy: float, r: float, ox: float, oy: float, scale: float, n: int = 36) -> str:
    k = r / math.sqrt(2.0)
    pts: list[tuple[float, float]] = []
    for i in range(n + 1):
        a = math.radians(45.0 - 270.0 * i / n)
        pts.append((cx + r * math.cos(a), cy + r * math.sin(a)))
    pts.append((cx, cy + 2.0 * k))
    return " ".join(f"{ox + x * scale:.2f},{oy - (y - 12.9) * scale:.2f}" for x, y in pts)


def _crop_marks(x: float, y: float, w: float, h: float, ext: float = 2.0) -> list[str]:
    gap = 0.7
    return [
        f'<line class="crop" x1="{x:.2f}" y1="{y - gap:.2f}" x2="{x:.2f}" y2="{y - gap - ext:.2f}"/>',
        f'<line class="crop" x1="{x + w:.2f}" y1="{y - gap:.2f}" x2="{x + w:.2f}" y2="{y - gap - ext:.2f}"/>',
        f'<line class="crop" x1="{x:.2f}" y1="{y + h + gap:.2f}" x2="{x:.2f}" y2="{y + h + gap + ext:.2f}"/>',
        f'<line class="crop" x1="{x + w:.2f}" y1="{y + h + gap:.2f}" x2="{x + w:.2f}" y2="{y + h + gap + ext:.2f}"/>',
        f'<line class="crop" x1="{x - gap:.2f}" y1="{y:.2f}" x2="{x - gap - ext:.2f}" y2="{y:.2f}"/>',
        f'<line class="crop" x1="{x - gap:.2f}" y1="{y + h:.2f}" x2="{x - gap - ext:.2f}" y2="{y + h:.2f}"/>',
        f'<line class="crop" x1="{x + w + gap:.2f}" y1="{y:.2f}" x2="{x + w + gap + ext:.2f}" y2="{y:.2f}"/>',
        f'<line class="crop" x1="{x + w + gap:.2f}" y1="{y + h:.2f}" x2="{x + w + gap + ext:.2f}" y2="{y + h:.2f}"/>',
    ]


def write_template_svg(out_path: Path) -> None:
    """Write an A4/Letter-safe 1:1 mm SVG template (190 x 248 mm) with scale bars,
    true-size outlines for P1, P2, NEG1, and the precision-cut P4a (8.60x0.85) + P4b (5.20x0.55)
    unpowered trial (NEVER by eye; calibrated tooling only)."""
    W, H = 190.0, 248.0
    lines = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}mm" height="{H}mm" viewBox="0 0 {W} {H}">',
        f'<rect x="0" y="0" width="{W}" height="{H}" fill="#ffffff"/>',
        f'<rect x="2" y="2" width="{W - 4}" height="{H - 4}" fill="none" stroke="#cccccc" stroke-width="0.3"/>',
        "<style>"
        "text{font-family:Helvetica,Arial,sans-serif;fill:#111}"
        ".cut{fill:#eef6ff;stroke:#1d4ed8;stroke-width:0.25}"
        ".cut2{fill:#ecfdf5;stroke:#15803d;stroke-width:0.25}"
        ".neg{fill:#fff1f2;stroke:#be123c;stroke-width:0.35;stroke-dasharray:1.8,0.9}"
        ".crop{stroke:#666;stroke-width:0.18;stroke-dasharray:0.8,0.6}"
        ".bar{stroke:#111;stroke-width:0.45;fill:none}"
        ".bore{fill:#fecaca;stroke:#b91c1c;stroke-width:0.35}"
        ".pkt{fill:none;stroke:#334155;stroke-width:0.3;stroke-dasharray:1.2,0.8}"
        ".band{fill:#fef2f2;stroke:none}"
        ".sec{font-size:3.1px;font-weight:bold;fill:#0f172a}"
        "</style>",
        '<text x="8" y="9.5" font-size="4.2" font-weight="bold">HAND20 Plate 1:1 mm Unpowered Trial Cut &amp; Reference Sheet (A4 / Letter)</text>',
        '<text x="8" y="14.2" font-size="2.3">Print at 100% scale (NO Fit-to-Page). STILL HOLD: adhesive UNRESOLVED; check bare parts &amp; dry fit before any material.</text>',
        '<line class="bar" x1="8" y1="24" x2="108" y2="24"/>',
    ]
    for mm in range(0, 101, 5):
        th = 3.0 if mm % 10 == 0 else 1.8
        lines.append(f'<line class="bar" x1="{8 + mm}" y1="24" x2="{8 + mm}" y2="{24 - th:.1f}"/>')
        if mm % 20 == 0:
            lines.append(f'<text x="{8 + mm}" y="19.8" font-size="2.1" text-anchor="middle">{mm}</text>')
    lines += [
        '<text x="58" y="28.6" font-size="2.35" text-anchor="middle">100.0 mm registration bar (HOLD-5 if off &gt; 0.3 mm)</text>',
        '<rect class="bar" x="122" y="17.5" width="20" height="20"/>',
        '<text x="145" y="26.5" font-size="2.35" font-weight="bold">20.0 x 20.0 mm</text>',
        '<text x="145" y="30.5" font-size="2.2">XY square check</text>',
        '<line x1="8" y1="40.5" x2="182" y2="40.5" stroke="#cbd5e1" stroke-width="0.3"/>',
        '<text x="8" y="46.2" class="sec">1. TRUE 1:1 mm OUTLINES (P4 is precision-cut trial ONLY — NEVER trim or place P4 by eye)</text>',
    ]

    # P1: 3.5 x 6.0 mm
    x, y, w, h = 12.0, 52.0, 3.5, 6.0
    lines.extend(_crop_marks(x, y, w, h))
    lines.append(f'<rect class="cut" x="{x:.2f}" y="{y:.2f}" width="{w:.2f}" height="{h:.2f}"/>')
    lines.append('<text x="26" y="54.0" font-size="2.4" font-weight="bold">P1_finger_nail_center — 3.5 x 6.0 mm (21.0 mm²)</text>')
    lines.append('<text x="26" y="57.3" font-size="2.0">Integrated BRep 3D: min 0.111-0.115, med 0.131-0.137 (wings 0.018-0.019)</text>')
    lines.append('<text x="26" y="60.4" font-size="1.9" fill="#475569">Cuticle setback: idx+3.3, mid+3.3, ring+2.8, lit+1.5 | 0.132 film can preload</text>')

    # P2: 10.0 x 11.0 mm
    x, y, w, h = 12.0, 67.0, 10.0, 11.0
    lines.extend(_crop_marks(x, y, w, h))
    lines.append(f'<rect class="cut" x="{x:.2f}" y="{y:.2f}" width="{w:.2f}" height="{h:.2f}"/>')
    lines.append('<text x="26" y="70.2" font-size="2.4" font-weight="bold">P2_thumb_nail_center — 10.0 x 11.0 mm (110.0 mm²)</text>')
    lines.append('<text x="26" y="73.5" font-size="2.0">Center (1.00, 19.31), cut+2.6 mm; BRep 0.132-0.146 (med 0.138)</text>')
    lines.append('<text x="26" y="76.6" font-size="1.9" fill="#475569">PETG nail to TPU 95A cap; avoid 9731 silicone side</text>')

    # P4a precision-cut trial: 8.60 x 0.85 mm
    x, y, w, h = 12.0, 86.0, 8.60, 0.85
    lines.extend(_crop_marks(x, y, w, h))
    lines.append(f'<rect class="cut" x="{x:.2f}" y="{y:.2f}" width="{w:.2f}" height="{h:.2f}"/>')
    lines.append('<text x="26" y="86.5" font-size="2.4" font-weight="bold">P4a_precision_8p60x0p85 — 8.60 x 0.85 mm (7.31 / 6.84 mm²)</text>')
    lines.append('<text x="26" y="89.7" font-size="2.0">Center (+0.40, 13.625), Y[13.20, 14.05]; min margin +0.0481 mm (BRep 0.132-0.147)</text>')

    # P4b precision-cut trial: 5.20 x 0.55 mm
    x, y, w, h = 12.0, 97.5, 5.20, 0.55
    lines.extend(_crop_marks(x, y, w, h))
    lines.append(f'<rect class="cut2" x="{x:.2f}" y="{y:.2f}" width="{w:.2f}" height="{h:.2f}"/>')
    lines.append('<text x="26" y="97.8" font-size="2.4" font-weight="bold">P4b_precision_5p20x0p55 — 5.20 x 0.55 mm (2.86 / 2.58 mm²)</text>')
    lines.append('<text x="26" y="101.0" font-size="2.0">Center (+0.40, 21.100), Y[20.825, 21.375]; min margin +0.0536 mm (BRep 0.123-0.144)</text>')
    lines.append('<text x="26" y="104.2" font-size="1.9" fill="#475569">Combined 10.17 nom / 9.42 min mm² | c/c 7.475 mm | dry gap 6.775 mm</text>')

    # NEG1: 10.0 x 11.0 mm (right top)
    x, y, w, h = 124.0, 52.0, 10.0, 11.0
    lines.extend(_crop_marks(x, y, w, h))
    lines.append(f'<rect class="neg" x="{x:.2f}" y="{y:.2f}" width="{w:.2f}" height="{h:.2f}"/>')
    lines.append('<text x="138" y="54.8" font-size="2.3" font-weight="bold" fill="#9f1239">NEG1_liner_control</text>')
    lines.append('<text x="138" y="58.0" font-size="2.0" fill="#9f1239">10.0 x 11.0 mm (110.0 mm²)</text>')
    lines.append('<text x="138" y="61.2" font-size="1.9" fill="#881337">NO-CHEMICAL FAILED CONTROL</text>')
    lines.append('<text x="138" y="64.2" font-size="1.85">Leave PET release liner on face</text>')

    # Calibrated Tooling Warning Box (right bottom)
    lines += [
        '<rect x="120" y="70" width="64" height="39" fill="#fff7ed" stroke="#ea580c" stroke-width="0.35"/>',
        '<text x="122.5" y="74.2" font-size="2.15" font-weight="bold" fill="#9a3412">P4 CALIBRATED TOOLING ONLY</text>',
        '<text x="122.5" y="77.8" font-size="1.85" fill="#9a3412">NEVER trim or place P4 by eye.</text>',
        '<text x="122.5" y="81.2" font-size="1.85">Envelope: +-0.15 mm XY, +-1 deg,</text>',
        '<text x="122.5" y="84.4" font-size="1.85">+0.05 mm cut (common peg/distal).</text>',
        '<text x="122.5" y="88.0" font-size="1.85" fill="#991b1b">Uncalibrated FDM (+-0.40) FAILS.</text>',
        '<text x="122.5" y="91.6" font-size="1.85">Check bare parts &amp; dry fit first.</text>',
        '<text x="122.5" y="95.2" font-size="1.8">Unproven: cold-flow/squeeze-out,</text>',
        '<text x="122.5" y="98.4" font-size="1.8">mask compliance, transfer, 0.55 mm</text>',
        '<text x="122.5" y="101.6" font-size="1.8">sub-mm cutting &amp; peel retention.</text>',
        '<text x="122.5" y="105.4" font-size="1.8" fill="#475569">Mask windows aligned w/ thumb_stencil</text>',
        '<line x1="8" y1="113" x2="182" y2="113" stroke="#cbd5e1" stroke-width="0.3"/>',
    ]

    # Section 2: P4 Projected Placement on Real CBSST2-5 (M2x5) Tab Holes
    lines.append('<text x="8" y="118.8" class="sec">2. P4 PRECISION-CUT TRIAL MAP ON REAL CBSST2-5 (M2x5) TAB HOLES (dry band Y[14.35, 20.55] clear in 2D)</text>')

    # 2A: Exact 1:1 mm projected footprint (left)
    ox1, oy1, s1 = 26.0, 152.0, 1.0
    lines.append('<text x="8" y="124.5" font-size="2.3" font-weight="bold">A. Exact 1:1 mm Projected Map</text>')
    lines.append('<text x="8" y="127.8" font-size="1.95" fill="#475569">Reference only — use calibrated mask</text>')
    lines.append(f'<rect x="{ox1 - 5.8 * s1:.2f}" y="{oy1 - 10.5 * s1:.2f}" width="{12.4 * s1:.2f}" height="{10.5 * s1:.2f}" fill="none" stroke="#64748b" stroke-width="0.25" stroke-dasharray="1.0,0.6"/>')
    lines.append(f'<rect class="band" x="{ox1 - 5.6 * s1:.2f}" y="{oy1 - (20.55 - 12.9) * s1:.2f}" width="{12.0 * s1:.2f}" height="{6.20 * s1:.2f}"/>')
    for sx, sy in ((-2.40, 17.00), (3.20, 17.00)):
        pts = _teardrop_points(sx, sy, 2.15, ox1, oy1, s1)
        lines.append(f'<polygon class="bore" points="{pts}"/>')
    # P4a: Y in [13.20, 14.05], P4b: Y in [20.825, 21.375]
    lines.append(f'<rect class="cut" x="{ox1 - 3.90 * s1:.2f}" y="{oy1 - (14.05 - 12.9) * s1:.2f}" width="{8.60 * s1:.2f}" height="{0.85 * s1:.2f}"/>')
    lines.append(f'<rect class="cut2" x="{ox1 - 2.20 * s1:.2f}" y="{oy1 - (21.375 - 12.9) * s1:.2f}" width="{5.20 * s1:.2f}" height="{0.55 * s1:.2f}"/>')
    lines.append('<text x="41" y="139" font-size="2.0">Red: 2x M2x5 bores</text>')
    lines.append('<text x="41" y="142.3" font-size="2.0">(5.60 mm pitch, DRY)</text>')
    lines.append('<text x="41" y="146.2" font-size="2.0">Blue: P4a (8.60x0.85)</text>')
    lines.append('<text x="41" y="149.5" font-size="2.0">Green: P4b (5.20x0.55)</text>')
    lines.append('<text x="8" y="158.0" font-size="2.0">Center-to-center Y: 7.475 mm</text>')
    lines.append('<text x="8" y="161.3" font-size="2.0">Dry edge gap: 6.775 mm</text>')
    lines.append('<text x="8" y="164.6" font-size="2.0">Min margin: +0.0481 / +0.0536</text>')
    lines.append('<text x="8" y="167.9" font-size="2.0" fill="#991b1b">2D geometry only — STILL HOLD</text>')

    # 2B: 3.0x enlarged visual reference map (right)
    ox3, oy3, s3 = 122.0, 166.0, 3.0
    lines.append('<text x="86" y="124.5" font-size="2.3" font-weight="bold">B. 3x Enlarged Placement Reference (DO NOT CUT HERE)</text>')
    lines.append(f'<rect x="{ox3 - 5.8 * s3:.2f}" y="{oy3 - 10.5 * s3:.2f}" width="{12.4 * s3:.2f}" height="{10.5 * s3:.2f}" fill="none" stroke="#64748b" stroke-width="0.35" stroke-dasharray="1.5,1.0"/>')
    lines.append(f'<rect class="band" x="{ox3 - 5.6 * s3:.2f}" y="{oy3 - (20.55 - 12.9) * s3:.2f}" width="{12.0 * s3:.2f}" height="{6.20 * s3:.2f}"/>')
    lines.append(f'<rect class="pkt" x="{ox3 - 4.60 * s3:.2f}" y="{oy3 - (14.35 - 12.9) * s3:.2f}" width="{10.00 * s3:.2f}" height="{1.45 * s3:.2f}"/>')
    lines.append(f'<rect class="pkt" x="{ox3 - 3.80 * s3:.2f}" y="{oy3 - (21.65 - 12.9) * s3:.2f}" width="{8.40 * s3:.2f}" height="{1.10 * s3:.2f}"/>')
    for idx, (sx, sy) in enumerate(((-2.40, 17.00), (3.20, 17.00)), 1):
        pts = _teardrop_points(sx, sy, 2.15, ox3, oy3, s3)
        lines.append(f'<polygon class="bore" points="{pts}"/>')
        lines.append(f'<text x="{ox3 + sx * s3:.2f}" y="{oy3 - (sy - 12.9) * s3 + 0.8:.2f}" font-size="2.05" text-anchor="middle" font-weight="bold" fill="#7f1d1d">M2x5 #{idx}</text>')
    lines.append(f'<rect class="cut" x="{ox3 - 3.90 * s3:.2f}" y="{oy3 - (14.05 - 12.9) * s3:.2f}" width="{8.60 * s3:.2f}" height="{0.85 * s3:.2f}"/>')
    lines.append(f'<text x="{ox3 + 0.4 * s3:.2f}" y="{oy3 - (13.625 - 12.9) * s3 + 0.70:.2f}" font-size="1.95" text-anchor="middle" font-weight="bold" fill="#1e3a8a">P4a (8.60x0.85)</text>')
    lines.append(f'<rect class="cut2" x="{ox3 - 2.20 * s3:.2f}" y="{oy3 - (21.375 - 12.9) * s3:.2f}" width="{5.20 * s3:.2f}" height="{0.55 * s3:.2f}"/>')
    lines.append(f'<text x="{ox3 + 0.4 * s3:.2f}" y="{oy3 - (21.100 - 12.9) * s3 - 1.4:.2f}" font-size="1.85" text-anchor="middle" font-weight="bold" fill="#14532d">P4b (5.20x0.55)</text>')
    lines.append('<text x="145" y="139" font-size="1.95">Dashed = C1 pockets</text>')
    lines.append('<text x="145" y="142.3" font-size="1.95">(Y[12.90,14.35] &amp; [20.55,21.65])</text>')
    lines.append('<text x="145" y="146.3" font-size="1.95" fill="#991b1b">Pink = 0.28 mm</text>')
    lines.append('<text x="145" y="149.6" font-size="1.95" fill="#991b1b">DRY screw band</text>')
    lines.append('<text x="145" y="153.6" font-size="1.95">Bore clear (27-st):</text>')
    lines.append('<text x="145" y="156.9" font-size="1.95">P4a +0.73 / P4b +1.60</text>')
    lines.append('<text x="145" y="160.9" font-size="1.95">Screw head relief:</text>')
    lines.append('<text x="145" y="164.2" font-size="1.95">0.232 min / 0.382 med</text>')
    lines.append('<text x="80" y="172.2" font-size="1.85" fill="#475569">Common datums: peg (+0.40,17.00) &amp; distal (+0.40,23.40). Former 8.60x1.05 &amp; 6.00x0.75 REJECTED.</text>')
    lines.append('<line x1="8" y1="176.2" x2="182" y2="176.2" stroke="#cbd5e1" stroke-width="0.3"/>')

    # Section 3: Decisive Hold Conditions
    hy = 182.5
    lines.append(f'<text x="8" y="{hy:.1f}" class="sec">3. DECISIVE HOLD CONDITIONS (Still HOLD — No Hardware, Certification, or Retention Claims)</text>')
    short_holds = [
        "HOLD-1: Any visible edge lift or progressive peel during 10x manual base flex/roll or light nudge after 24 h RT dwell.",
        "HOLD-2: Check bare parts &amp; dry fit before any material; flat pass never qualifies curved fit, P1 preload (0.132 film",
        "        vs 0.111-0.115 min BRep gap), wing lift (0.018-0.019 mm), or P4 squeeze-out into Y[14.35, 20.55] dry band.",
        "HOLD-3: Any PETG crazing, white stress marks, substrate softening, or sticky residue after 24 h RT dwell.",
        "HOLD-4: NEG1_liner_control (non-adhering release liner, no chemicals) must separate effortlessly vs P1/P2, else stop.",
        "HOLD-5: Scale bar off &gt; 0.3 mm or P4 tooling uncalibrated (&gt; +-0.15 mm / +-1 deg / +0.05 cut) — never place P4 by eye.",
        "NOTE:   Cold-flow/squeeze-out, mask compliance, transfer, sub-mm cutting &amp; peel strength are unproven. Adhesive UNRESOLVED.",
    ]
    for sh in short_holds:
        hy += 6.2
        lines.append(f'<text x="8" y="{hy:.1f}" font-size="2.1">{sh}</text>')

    lines.append("</svg>")
    out_path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def write_blank_csv(out_path: Path) -> None:
    fields = [
        "coupon_id",
        "interface",
        "is_negative_control",
        "requires_calibrated_tooling",
        "date",
        "tester",
        "scale_100mm_measured_mm",
        "scale_20mm_measured_mm",
        "bare_dry_fit_verified_yn",
        "tooling_caliper_verified_yn",
        "top_stock_actual",
        "base_stock_actual",
        "adhesive_sku_and_orientation",
        "cut_width_measured_mm",
        "cut_length_measured_mm",
        "p4_squeeze_out_or_overhang_into_dry_band_yn",
        "stack_before_mm",
        "stack_after_mm",
        "inferred_bondline_mm",
        "dwell_hours",
        "ambient_temp_c",
        "edge_lift_observed_yn",
        "substrate_damage_or_residue_yn",
        "manual_flex_10x_outcome",
        "real_curved_piece_two_sided_contact_verified_yn",
        "hold_triggered_id_or_none",
        "notes",
    ]
    with out_path.open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=fields)
        w.writeheader()
        for c in COUPONS:
            w.writerow(
                {
                    "coupon_id": c["coupon_id"],
                    "interface": c["interface"],
                    "is_negative_control": "YES" if c["is_negative_control"] else "NO",
                    "requires_calibrated_tooling": "YES" if c["requires_calibrated_tooling"] else "NO",
                    "top_stock_actual": c["top_stock"],
                    "base_stock_actual": c["base_stock"],
                    "adhesive_sku_and_orientation": c["bond_method"],
                }
            )


def generate_kit(out_dir: Path) -> dict[str, str]:
    out_dir.mkdir(parents=True, exist_ok=True)
    svg_p = out_dir / "nail_retention_template_1to1.svg"
    csv_p = out_dir / "nail_retention_measurements_blank.csv"
    json_p = out_dir / "bond_stack_audit.json"

    write_template_svg(svg_p)
    write_blank_csv(csv_p)
    json_p.write_text(
        json.dumps(
            {
                "schema": "hand20.nail_retention_audit.v6",
                "scope": (
                    "Unpowered flat material-compatibility & precision-cut trial kit (STILL HOLD). "
                    "Reconciled integrated BRep P1 gaps, P2 thumb nail patch, and calibrated-tooling-only "
                    "P4a (8.60x0.85) + P4b (5.20x0.55) replacing rejected 8.60x1.05 & 6.00x0.75 trims. "
                    "No adhesive selected; no hardware, certification, manufacturing, or retention claims."
                ),
                "oem_psa_references": OEM_PSA_REFERENCES,
                "p1_brep_metrology": P1_BREP_METROLOGY,
                "p2_brep_metrology": P2_BREP_METROLOGY,
                "p4_c1_precision_trial": P4_C1_PRECISION_TRIAL,
                "bond_stacks": BOND_STACKS,
                "coupons": COUPONS,
                "hold_conditions": HOLD_CONDITIONS,
            },
            indent=2,
        )
        + "\n",
        encoding="utf-8",
    )
    return {"svg": str(svg_p), "csv": str(csv_p), "json": str(json_p)}


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--out", type=Path, required=True)
    args = ap.parse_args()
    paths = generate_kit(args.out)
    print(json.dumps(paths, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
