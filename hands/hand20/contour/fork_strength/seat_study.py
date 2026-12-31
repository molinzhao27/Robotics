#!/usr/bin/env python3
"""Reconciled local cap screw-seat & material review (seat-review92) for Contour fork_revision.

Reconciles fork-strength82 vs seat-reinforce91 on all 4 actual Opus cap B-Reps:
  - Fixes the 39.4 N vs 41.5 N contradiction from fork-strength82 prose.
  - Explicitly evaluates BOTH palmar press (46.47 N ext / 86.47 N @ 40 N clamp on middle) AND the
    previously omitted 132.83 N (~133 N) reverse dorsal pull (132.83 N @ 0 N clamp / 172.83 N @ 40 N
    clamp on middle, plus 40.41 N post-nose-contact).
  - Clearly distinguishes no-load geometric fit (PETG) vs unproven SLS PA12, custom-washer spreader
    (not sourced/not existing), POM-H (FAILS 133 N reverse pull!), PEEK, and 7075-T6 options.
  - Explicitly labels ALL material properties as ASSUMED DESIGN INPUTS ONLY (no vendor datasheet,
    no manufacturing approval, no guaranteed creep/machinability, no lab validation, NO 10 N rating,
    and NO presumption that machined pieces or custom washers exist).
  - Consumes exact prior 3D FEA results from fork-strength82 without redundant heavy FEA reruns.

Zero hardcoded host paths.
"""

from __future__ import annotations

import argparse
import json
import math
import time
from pathlib import Path
from typing import Any

import cadquery as cq
import numpy as np

from .brackets import (
    BEARING_AREA_MM2,
    CAP_FLOOR_T,
    DIGITS,
    DW_MIN,
    ENGAGED_MIN_MM,
    FLOOR_Z,
    POCKET_R,
    SCREW_Y,
    SEAT_Z,
    SLOT_X,
    TANG_AIR,
    compute_all_brackets,
)

HEAD_K = 1.60         # ISO 4762 M1.6 max head height -> top Z = 5.40
HOLE_MOUTH = 2.20     # Ø1.80 + 0.20x45° CSK

# Exact reconciled loads on middle (worst lever arm, y_end = 24.170 mm) at 10 N uncertified sensitivity load:
F_PALMAR_MID_0N = 46.47
F_PALMAR_MID_40N = 86.47
F_PALMAR_LIT_40N = 69.96
F_REVERSE_MID_PRE_0N = 132.83     # ~133 N reverse dorsal pull (y_fulcrum=16.20, 0.60 mm back arm, 0 N preload)
F_REVERSE_MID_PRE_40N = 172.83    # ~173 N reverse dorsal pull + 40 N assumed clamp
F_REVERSE_MID_POST_40N = 80.41    # 40.41 N post-nose-contact (y_fulcrum=17.30) + 40 N assumed clamp


def measure_cap_breps(brep_dir: Path) -> dict[str, dict[str, float]]:
    """Measure exact B-Rep dorsal skin Z around screw pocket and volume on all 4 caps."""
    out = {}
    for d in DIGITS:
        cap = cq.Shape.importBrep(str(brep_dir / f'metal_{d}_distal_tip.brep'))
        v, _ = cap.tessellate(0.02, 0.1)
        pts = np.array([p.toTuple() for p in v], dtype=float)
        r = np.hypot(pts[:, 0], pts[:, 1] - SCREW_Y)
        rim33 = pts[(r >= 1.60) & (r <= 1.75) & (pts[:, 2] > 4.5)]
        rim42 = pts[(r >= 2.00) & (r <= 2.20) & (pts[:, 2] > 4.5)]
        z33_min = float(rim33[:, 2].min())
        z42_min = float(rim42[:, 2].min())
        out[d] = {
            'volume_mm3': round(float(cap.Volume()), 2),
            'dorsal_Z_at_r1p65_min_mm': round(z33_min, 3),
            'dorsal_Z_at_r2p10_min_mm': round(z42_min, 3),
            'stock_head_5p40_clearance_mm': round(z33_min - (SEAT_Z + HEAD_K), 3),
            'unrecessed_0p30_head_5p70_clearance_mm': round(z33_min - (SEAT_Z + 0.30 + HEAD_K), 3),
            'wide_4p15_pocket_head_5p40_clearance_mm': round(z42_min - (SEAT_Z + HEAD_K), 3),
        }
    return out


def evaluate_options(brep_geom: dict[str, dict[str, float]]) -> dict[str, Any]:
    """Reconcile no-load fit vs unproven SLS, custom spreaders, POM-H, PEEK, and 7075-T6 under palmar + 133 N reverse pull."""
    A_stock = BEARING_AREA_MM2                                         # 2.0094 mm^2
    A_w325 = math.pi / 4.0 * (3.25 ** 2 - HOLE_MOUTH ** 2)             # 4.4944 mm^2
    A_w400 = math.pi / 4.0 * (4.00 ** 2 - HOLE_MOUTH ** 2)             # 8.7650 mm^2

    vol_tot = sum(brep_geom[d]['volume_mm3'] for d in DIGITS)
    vol_mid = brep_geom['middle']['volume_mm3']
    vol_lit = brep_geom['little']['volume_mm3']
    rho_pa12 = 1.02e-3

    options = []

    def add_opt(
        opt_id: str,
        label: str,
        cap_mat: str,
        comp_yield_assumed_MPa: float,
        shear_assumed_MPa: float,
        rho_g_mm3: float,
        A_bear_mm2: float,
        floor_mm: float,
        punch_dia_mm: float,
        pocket_dia_mm: float,
        head_top_z_mm: float,
        engaged_min_mm: float,
        extra_part_mass_g: float,
        hardware_exists: bool,
        use_class: str,
        notes: str,
    ):
        sidewall = (SLOT_X - TANG_AIR) - pocket_dia_mm / 2.0
        z_skin_lit = (
            brep_geom['little']['dorsal_Z_at_r2p10_min_mm']
            if pocket_dia_mm > 3.5
            else brep_geom['little']['dorsal_Z_at_r1p65_min_mm']
        )
        head_clr_lit = z_skin_lit - head_top_z_mm

        sig_pal_mid_40 = F_PALMAR_MID_40N / A_bear_mm2
        sig_pal_lit_40 = F_PALMAR_LIT_40N / A_bear_mm2
        sig_rev_mid_0 = F_REVERSE_MID_PRE_0N / A_bear_mm2
        sig_rev_mid_40 = F_REVERSE_MID_PRE_40N / A_bear_mm2
        sig_rev_post_40 = F_REVERSE_MID_POST_40N / A_bear_mm2

        A_punch = math.pi * punch_dia_mm * floor_mm
        tau_pal_mid_40 = F_PALMAR_MID_40N / A_punch
        tau_rev_mid_0 = F_REVERSE_MID_PRE_0N / A_punch
        tau_rev_mid_40 = F_REVERSE_MID_PRE_40N / A_punch

        mass_delta_4caps_g = (rho_g_mm3 - rho_pa12) * vol_tot + 4.0 * extra_part_mass_g
        mass_delta_mid_g = (rho_g_mm3 - rho_pa12) * vol_mid + extra_part_mass_g
        mass_delta_lit_g = (rho_g_mm3 - rho_pa12) * vol_lit + extra_part_mass_g

        checks = {
            'palmar_86p5N_under_80pct_assumed_yield': bool(sig_pal_mid_40 <= 0.80 * comp_yield_assumed_MPa),
            'reverse_132p8N_0N_clamp_under_80pct_assumed_yield': bool(sig_rev_mid_0 <= 0.80 * comp_yield_assumed_MPa),
            'reverse_172p8N_40N_clamp_under_80pct_assumed_yield': bool(sig_rev_mid_40 <= 0.80 * comp_yield_assumed_MPa),
            'punch_shear_reverse_172p8N_under_80pct_assumed_shear': bool(tau_rev_mid_40 <= 0.80 * shear_assumed_MPa),
            'little_head_flush_ge_0p15mm': bool(head_clr_lit >= 0.15),
            'thread_engage_ge_1p35mm': bool(engaged_min_mm >= 1.35),
            'sidewall_ge_1p15mm': bool(sidewall >= 1.15),
        }

        if use_class == 'NO_LOAD_FIT_ONLY':
            verdict = 'NO_LOAD_GEOMETRIC_FIT_ONLY_FAILS_STRUCTURAL'
        elif not (checks['little_head_flush_ge_0p15mm'] and checks['thread_engage_ge_1p35mm'] and checks['sidewall_ge_1p15mm']):
            verdict = 'FAILS_GEOMETRY_OR_ENGAGEMENT'
        elif not checks['palmar_86p5N_under_80pct_assumed_yield']:
            verdict = 'FAILS_PALMAR_AND_133N_REVERSE_PULL'
        elif not checks['reverse_132p8N_0N_clamp_under_80pct_assumed_yield'] or not checks['reverse_172p8N_40N_clamp_under_80pct_assumed_yield']:
            verdict = 'FAILS_133N_REVERSE_PULL_SCREEN'
        elif not checks['punch_shear_reverse_172p8N_under_80pct_assumed_shear']:
            verdict = 'FAILS_FLOOR_PUNCH_SHEAR_AT_133N_REVERSE_PULL'
        else:
            verdict = 'ANALYTICAL_SCREEN_PASS_UNPROVEN_ASSUMED_INPUTS_ONLY'

        options.append({
            'id': opt_id,
            'label': label,
            'cap_material_assumed': cap_mat,
            'assumed_design_input_only': True,
            'lab_validated': False,
            'creep_verified': False,
            'machinability_verified': False,
            'manufacturing_approved': False,
            'hardware_exists': hardware_exists,
            'bearing_area_mm2': round(A_bear_mm2, 3),
            'comp_yield_assumed_MPa': comp_yield_assumed_MPa,
            'shear_assumed_MPa': shear_assumed_MPa,
            'bearing_MPa': {
                'middle_palmar_86p5N_40N_clamp': round(sig_pal_mid_40, 1),
                'little_palmar_70p0N_40N_clamp': round(sig_pal_lit_40, 1),
                'middle_reverse_132p8N_0N_clamp': round(sig_rev_mid_0, 1),
                'middle_reverse_172p8N_40N_clamp': round(sig_rev_mid_40, 1),
                'middle_reverse_post_nose_80p4N_40N_clamp': round(sig_rev_post_40, 1),
            },
            'utilization_pct_of_assumed_yield': {
                'palmar_86p5N': round(100.0 * sig_pal_mid_40 / comp_yield_assumed_MPa, 1),
                'reverse_132p8N_0N_clamp': round(100.0 * sig_rev_mid_0 / comp_yield_assumed_MPa, 1),
                'reverse_172p8N_40N_clamp': round(100.0 * sig_rev_mid_40 / comp_yield_assumed_MPa, 1),
            },
            'floor_mm': floor_mm,
            'punch_shear_MPa': {
                'palmar_86p5N': round(tau_pal_mid_40, 1),
                'reverse_132p8N_0N_clamp': round(tau_rev_mid_0, 1),
                'reverse_172p8N_40N_clamp': round(tau_rev_mid_40, 1),
            },
            'pocket_dia_mm': pocket_dia_mm,
            'pocket_sidewall_mm': round(sidewall, 3),
            'little_head_to_dorsal_skin_mm': round(head_clr_lit, 3),
            'thread_engagement_min_mm': round(engaged_min_mm, 2),
            'mass_delta_vs_PA12_4caps_g': round(mass_delta_4caps_g, 2),
            'mass_delta_middle_g': round(mass_delta_mid_g, 2),
            'mass_delta_little_g': round(mass_delta_lit_g, 2),
            'checks': checks,
            'verdict': verdict,
            'notes': notes,
        })

    # 0a. No-load geometric fit only (FDM PETG)
    add_opt(
        'opt0_noload_fit_PETG', 'No-load geometric fit only (FDM PETG, Ø3.30 pocket)', 'PETG FDM (assumed)',
        35.0, 15.0, 1.23e-3, A_stock, CAP_FLOOR_T, DW_MIN, 3.30, 5.40, ENGAGED_MIN_MM, 0.0,
        False, 'NO_LOAD_FIT_ONLY',
        'No-load geometric fit rehearsal only. Fails palmar (43.0 MPa > 35 MPa) and 133 N reverse pull (66.1–86.0 MPa); strong Z-layer peel risk.',
    )
    # 0b. Stock SLS PA12 (unproven)
    add_opt(
        'opt0_stock_PA12_SLS', 'Stock geometry (unproven SLS PA12, Ø3.30 pocket)', 'PA12 SLS (assumed)',
        40.0, 24.0, 1.02e-3, A_stock, CAP_FLOOR_T, DW_MIN, 3.30, 5.40, ENGAGED_MIN_MM, 0.0,
        False, 'STRUCTURAL_SCREEN',
        'Fails palmar (43.0 MPa = 107.6% of assumed 40 MPa yield) AND severely fails 133 N reverse pull (66.1 MPa @ 0 N / 86.0 MPa @ 40 N clamp); creep unmeasured.',
    )
    # A1. Un-recessed custom 0.30 mm washer (not existing)
    add_opt(
        'optA1_unrecessed_3p25', 'Un-recessed 0.30 mm custom washer (Ø3.25, NOT EXISTING)', 'PA12 SLS (assumed)',
        40.0, 24.0, 1.02e-3, A_w325, CAP_FLOOR_T, 3.25, 3.30, 5.70, ENGAGED_MIN_MM - 0.30, 0.015,
        False, 'STRUCTURAL_SCREEN',
        'Fails geometry: screw head protrudes +0.031 mm above little dorsal skin (Z=5.669) and cuts min engagement to 1.10 mm; custom washer does not exist.',
    )
    # A2. Recessed 0.30 mm custom spreader washer (not existing) — NOW FAILS 133 N reverse pull @ 40 N clamp!
    add_opt(
        'optA2_recessed_3p25_PA12', 'Recessed 0.30 mm custom spreader (Ø3.25 in Ø3.30, PA12, NOT EXISTING)', 'PA12 SLS (assumed)',
        40.0, 24.0, 1.02e-3, A_w325, 0.80, 3.25, 3.30, 5.40, ENGAGED_MIN_MM, 0.015,
        False, 'STRUCTURAL_SCREEN',
        'Passes palmar (19.2 MPa), but under 133 N reverse pull hits 29.6 MPa (0 N clamp) / 38.5 MPa (96.1% of assumed 40 MPa yield @ 40 N clamp) AND 21.2 MPa punch shear (88% of 24 MPa) on 0.80 mm floor. Custom washer & modified cap do NOT exist.',
    )
    # A3. Recessed ISO 7089 M1.6 washer (Ø4.0 in Ø4.15)
    add_opt(
        'optA3_recessed_DIN125_4p0', 'Recessed ISO 7089 M1.6 washer (Ø4.0 in Ø4.15)', 'PA12 SLS (assumed)',
        40.0, 24.0, 1.02e-3, A_w400, 0.80, 4.00, 4.15, 5.40, ENGAGED_MIN_MM, 0.024,
        False, 'STRUCTURAL_SCREEN',
        'Fails sidewall (1.045 < 1.15 mm) and little rim clearance (0.144 < 0.15 mm); requires wider pocket CAD change.',
    )
    # C1. CNC POM-H (stock geometry, NOT machined) — NOW FAILS 133 N reverse pull!
    add_opt(
        'optC1_CNC_POM', 'Stock geometry CNC POM-H cap (NOT MACHINED / UNPROVEN)', 'POM-H (assumed)',
        65.0, 40.0, 1.41e-3, A_stock, CAP_FLOOR_T, DW_MIN, 3.30, 5.40, ENGAGED_MIN_MM, 0.0,
        False, 'STRUCTURAL_SCREEN',
        'seat-reinforce91 marked VIABLE under palmar only (43.0 MPa), but FAILS 133 N reverse pull (66.1 MPa = 101.7% @ 0 N clamp; 86.0 MPa = 132.3% @ 40 N clamp). Not machined; creep unverified.',
    )
    # C2. CNC PEEK (stock geometry, NOT machined / UNPROVEN)
    add_opt(
        'optC2_CNC_PEEK', 'Stock geometry CNC PEEK cap (NOT MACHINED / UNPROVEN)', 'PEEK unfilled (assumed)',
        118.0, 55.0, 1.32e-3, A_stock, CAP_FLOOR_T, DW_MIN, 3.30, 5.40, ENGAGED_MIN_MM, 0.0,
        False, 'STRUCTURAL_SCREEN',
        'Clears 80% assumed yield screen under palmar (36.5%) and 133 N reverse pull (56.0% @ 0 N / 72.9% @ 40 N clamp), but material numbers are UNVERIFIED design inputs; part not machined, creep/machinability/screw-torque/fork-tap unvalidated. NOT a 10 N rating.',
    )
    # C3. CNC 7075-T6 (stock geometry, NOT machined / UNPROVEN)
    add_opt(
        'optC3_CNC_7075', 'Stock geometry CNC 7075-T6 cap (NOT MACHINED / UNPROVEN)', '7075-T6 Al (assumed)',
        372.0, 280.0, 2.81e-3, A_stock, CAP_FLOOR_T, DW_MIN, 3.30, 5.40, ENGAGED_MIN_MM, 0.0,
        False, 'STRUCTURAL_SCREEN',
        'Lowest seat utilization (11.6% palmar, 17.8%–23.1% @ 133 N reverse pull) with +3.07 g total mass; however part is NOT machined, 0.443 mm blind-tap web & screw torque remain unvalidated. NOT a 10 N rating.',
    )

    return {
        'options': options,
        'rejected_tophat_bushing_control': {
            'sleeve_od_mm': 2.20,
            'sleeve_id_mm': 1.65,
            'sleeve_wall_mm': 0.275,
            'fails_min_0p40mm_machinable_wall': True,
            'verdict': 'REJECTED (0.275 mm sleeve wall unmachinable/fragile without enlarging bore & destroying seat)',
        },
    }


def run_reconciled_study(brep_dir: Path, out_dir: Path, fea_report_path: Path | None = None) -> dict[str, Any]:
    t0 = time.time()
    out_dir.mkdir(parents=True, exist_ok=True)
    brackets = compute_all_brackets(10.0)
    cap_geom = measure_cap_breps(brep_dir)
    seat_eval = evaluate_options(cap_geom)

    fea_reused = None
    if fea_report_path is not None and fea_report_path.exists():
        prev = json.loads(fea_report_path.read_text())
        fea_reused = prev.get('fea_metal_forks')

    report = {
        'schema': 'contour.fork_strength.seat_review92.v1',
        'claim_boundary': (
            'INDEPENDENT RECONCILIATION & ANALYTICAL SENSITIVITY STUDY ONLY. '
            'All material strengths are ASSUMED DESIGN INPUTS without direct vendor datasheets, '
            'lab validation, creep verification, machinability confirmation, or manufacturing approval. '
            'NO 10 N RATING IS ISSUED. No machined caps or custom washers are presumed to exist. '
            'No shared CAD or BOM files were modified.'
        ),
        'contradictions_reconciled': [
            {
                'id': 'C1_middle_pad_39p4_vs_41p5',
                'source': 'fork-strength82 key_finding prose vs computed JSON',
                'old_claim': '41.5 N (+61%) at middle pad y=22.50 mm',
                'corrected_value': '39.36 N (~39.4 N, +52.9% vs 25.74 N) at y=22.50 mm; 46.47 N (+80.5%) at cap end y=24.17 mm',
            },
            {
                'id': 'C2_133N_reverse_dorsal_pull_omitted_in_seat_reinforce91',
                'source': 'seat-reinforce91 evaluated palmar 86.5 N only',
                'old_claim': 'POM-H marked VIABLE_MODERATE_MARGIN; optA2 marked VIABLE_CONDITIONAL_PA12',
                'corrected_value': (
                    '132.83 N (~133 N) reverse dorsal pull (middle end, y_fulcrum=16.20 pre-contact) drives '
                    '66.1 MPa (@ 0 N clamp) / 86.0 MPa (@ 40 N clamp) on stock 2.009 mm2 seat — FAILS stock PA12, '
                    'stock PETG, AND POM-H (102%–132% assumed yield), and pushes optA2 recessed spreader to '
                    '38.5 MPa (96% yield) + 21.2 MPa (88% punch shear) @ 40 N clamp.'
                ),
            },
            {
                'id': 'C3_no_10N_rating_and_unverified_materials',
                'source': 'seat-reinforce91 RECOMMENDED_* verdicts & unflagged literature numbers',
                'old_claim': 'RECOMMENDED_POLYMER / RECOMMENDED_ROBUST_METAL without explicit non-existence & assumed-input tags',
                'corrected_value': (
                    'All verdicts downgraded to analytical screening status with explicit assumed_design_input_only=True, '
                    'lab_validated=False, manufacturing_approved=False, hardware_exists=False. NO 10 N rating.'
                ),
            },
            {
                'id': 'C4_fork_bom90_load_screen_status',
                'source': 'snapshots/k30/fork-bom90/out/load_screen.json',
                'old_claim': 'Check if arrived',
                'corrected_value': 'Not present on disk at time of seat-review92; reconciliation performed against fork-strength82 + seat-reinforce91 + actual opus-fork B-Reps.',
            },
        ],
        'analytic_brackets_4digits': brackets,
        'cap_brep_measurements': cap_geom,
        'seat_options_reconciled': seat_eval,
        'reused_3d_fea_metal_forks_from_fork_strength82': fea_reused,
        'elapsed_s': round(time.time() - t0, 2),
    }

    (out_dir / 'seat_review92_report.json').write_text(json.dumps(report, indent=2))
    print(f'Reconciled middle pad={brackets["digits"]["middle"]["palmar_press_sensitivity_pad"]["F_screw_N"]}N (end={brackets["digits"]["middle"]["palmar_press_sensitivity_end"]["F_screw_N"]}N, rev_pull={brackets["digits"]["middle"]["dorsal_pull_sensitivity_end"]["split_face_16p20_pre_contact"]["F_screw_N"]}N)')
    for opt in seat_eval['options']:
        b = opt['bearing_MPa']
        print(f'  {opt["id"]:26s} | pal86.5={b["middle_palmar_86p5N_40N_clamp"]:5.1f} | rev133={b["middle_reverse_132p8N_0N_clamp"]:5.1f} | rev173={b["middle_reverse_172p8N_40N_clamp"]:5.1f} MPa (ref={opt["comp_yield_assumed_MPa"]:5.1f}) | {opt["verdict"]}')
    print(f'Wrote seat_review92_report.json ({report["elapsed_s"]}s)')
    return report


def main():
    ap = argparse.ArgumentParser(description='Reconciled 4-digit fork_strength & seat_review92 study')
    ap.add_argument('--brep-dir', required=True, type=Path, help='Directory with metal_*_distal_tip.brep')
    ap.add_argument('--out-dir', required=True, type=Path)
    ap.add_argument('--fea-report', default='', type=str, help='Optional prior fork_strength_report.json to carry exact 3D FEA data')
    o = ap.parse_args()
    run_reconciled_study(o.brep_dir, o.out_dir, Path(o.fea_report) if o.fea_report else None)


if __name__ == '__main__':
    main()
