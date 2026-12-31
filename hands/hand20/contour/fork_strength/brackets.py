"""Reconciled analytic cross-section, fulcrum equilibrium & material susceptibility brackets (4 digits).

Evaluates the revised distal_fork + distal_tip + ISO 4762 M1.6x3 joint in DIP joint-local
coordinates (+Y distal, +Z dorsal, +X tensioner side) across ALL 4 digits:
  - little (L_cap = 20.291 mm, pad_y = 19.30 mm, 1.027 mm skin-to-nose-socket wall)
  - ring   (L_cap = 22.097 mm, pad_y = 20.50 mm, 2.779 mm skin-to-nose-socket wall)
  - index  (L_cap = 22.746 mm, pad_y = 21.10 mm, 2.948 mm skin-to-nose-socket wall)
  - middle (L_cap = 24.170 mm, pad_y = 22.50 mm, 3.030 mm skin-to-nose-socket wall)

Corrections applied in seat-review92:
  1. Fixes the fork-strength82 prose contradiction: middle pad (y=22.50 mm) at 10 N sensitivity load
     gives 39.36 N (~39.4 N, +52.9% vs 25.74 N), NOT 41.5 N (+61%).
  2. Explicitly propagates the 132.83 N (~133 N) reverse dorsal pull (middle end, split-face fulcrum
     y=16.20 before 0.10 mm nose clearance closes) into seat bearing, punch shear, screw axial, and
     fork thread-shear brackets.
  3. Explicitly tags ALL material properties as ASSUMED DESIGN INPUTS ONLY (no vendor datasheet, no
     lab validation, no creep/machinability guarantee, no manufacturing approval, NO 10 N rating).

Units: mm, N, MPa, N*mm. Analytical sensitivity bounds only — zero host paths embedded.
"""

from __future__ import annotations

import math
from typing import Any

DIGITS = ('little', 'ring', 'index', 'middle')

# Exact B-Rep interface constants from contour/fork_revision/parts.py & parts_{index,middle,ring,little}.json
SPLIT_Y = 16.20
SCREW_Y = 15.60
SLOT_Y = 12.70
TANG_END_Y = SLOT_Y + 0.15       # 12.85 mm (proximal tang end)
OPUS_HEEL_Y = TANG_END_Y + 0.40  # 13.25 mm (assumed heel fulcrum)
NOSE_END_Y = 17.30               # distal nose end
SLOT_X = 3.20
TANG_AIR = 0.08
POCKET_R = 1.65                  # Ø3.30 counterbore
HOLE_R = 0.90                    # Ø1.80 clearance hole
MOUTH_CSK = 0.20                 # 0.20x45° -> Ø2.20 mouth
FLOOR_Z = 2.70
SEAT_Z = 3.80
CAP_FLOOR_T = SEAT_Z - FLOOR_Z   # 1.10 mm under head
DW_MIN = 2.72                    # ISO 4762 M1.6 min washer bearing diameter
DA_MAX = 2.00                    # ISO 4762 M1.6 max under-head fillet diameter
AS_M16_MM2 = 1.27                # ISO 898-1 M1.6x0.35 tensile stress area
D_NOM_M16 = 1.60
ENGAGED_NOM_MM = 1.70            # nominal thread engagement (1.40 short-thick .. 2.00 long-thin)
ENGAGED_MIN_MM = 1.40
BEARING_AREA_MM2 = math.pi / 4.0 * (DW_MIN ** 2 - (2.0 * (HOLE_R + MOUTH_CSK)) ** 2)  # 2.0094 mm^2
CAP_POCKET_SIDE_WALL = SLOT_X - TANG_AIR - POCKET_R  # 1.47 mm per side

FORK_WALLS = {
    'fork_thread_to_bay_mm': 0.624,
    'fork_pilot_to_bay_mm': 0.443,
    'fork_slot_to_bay_mm': 1.169,
    'fork_thread_to_nose_end_mm': 0.900,
    'land_mm2': 19.27,
}

# ALL material numbers below are ASSUMED DESIGN INPUTS ONLY (no lot datasheet, no lab validation, no approval).
MATERIALS = {
    'fork_7075_T651': {
        'yield_MPa': 372.0,
        'shear_ult_MPa': 280.0,
        'assumed_design_input_only': True,
        'lab_validated': False,
        'creep_verified': False,
        'manufacturing_approved': False,
        'basis': 'ASSUMED DESIGN INPUT ONLY (generic 7075-T651 literature ref; not lot-tested; blind tap on 0.443 mm web unverified)',
    },
    'cap_PA12_SLS': {
        'comp_yield_MPa': 40.0,
        'tensile_xy_MPa': 45.0,
        'tensile_z_MPa': 36.0,
        'shear_MPa': 24.0,
        'assumed_design_input_only': True,
        'lab_validated': False,
        'creep_verified': False,
        'manufacturing_approved': False,
        'basis': 'ASSUMED DESIGN INPUT ONLY (unproven SLS PA12 generic range; creep, anisotropy & bolt relaxation unmeasured)',
    },
    'cap_PETG_FDM': {
        'comp_yield_MPa': 35.0,
        'tensile_xy_MPa': 42.0,
        'tensile_z_MPa': 18.0,
        'shear_MPa': 15.0,
        'assumed_design_input_only': True,
        'lab_validated': False,
        'creep_verified': False,
        'manufacturing_approved': False,
        'basis': 'ASSUMED DESIGN INPUT ONLY (no-load geometric fit check only; strong Z-layer peel & creep unmeasured)',
    },
    'cap_POM_H_CNC': {
        'comp_yield_MPa': 65.0,
        'shear_MPa': 40.0,
        'assumed_design_input_only': True,
        'lab_validated': False,
        'creep_verified': False,
        'manufacturing_approved': False,
        'basis': 'ASSUMED DESIGN INPUT ONLY (generic POM-H range; part not machined, creep & machinability unverified)',
    },
    'cap_PEEK_CNC': {
        'comp_yield_MPa': 118.0,
        'shear_MPa': 55.0,
        'assumed_design_input_only': True,
        'lab_validated': False,
        'creep_verified': False,
        'manufacturing_approved': False,
        'basis': 'ASSUMED DESIGN INPUT ONLY (generic unfilled PEEK range; part not machined, creep & machinability unverified)',
    },
    'screw_A4_70': {
        'proof_MPa': 450.0,
        'ult_MPa': 700.0,
        'assumed_design_input_only': True,
        'lab_validated': False,
        'creep_verified': False,
        'manufacturing_approved': False,
        'basis': 'ASSUMED DESIGN INPUT ONLY (generic ISO 3506-1 A4-70 ref; x3 stock, torque & threadlocker unqualified)',
    },
}

DIGIT_GEOM = {
    'little': {
        'cap_end_y_mm': 20.291,
        'pad_center_y_mm': 19.30,
        'cap_skin_to_nose_socket_mm': 1.027,
        'tang_depth_mm': 3.00,
    },
    'ring': {
        'cap_end_y_mm': 22.097,
        'pad_center_y_mm': 20.50,
        'cap_skin_to_nose_socket_mm': 2.779,
        'tang_depth_mm': 3.20,
    },
    'index': {
        'cap_end_y_mm': 22.746,
        'pad_center_y_mm': 21.10,
        'cap_skin_to_nose_socket_mm': 2.948,
        'tang_depth_mm': 3.20,
    },
    'middle': {
        'cap_end_y_mm': 24.170,
        'pad_center_y_mm': 22.50,
        'cap_skin_to_nose_socket_mm': 3.030,
        'tang_depth_mm': 3.20,
    },
}


def screw_reaction_palmar_press(F_N: float, y_load: float, y_fulcrum: float = OPUS_HEEL_Y) -> dict[str, float]:
    """External screw tension & fulcrum compression for +Z palmar press (no nose credit)."""
    back = SCREW_Y - y_fulcrum
    lever = y_load - y_fulcrum
    F_screw = F_N * lever / back
    F_fulcrum = F_screw - F_N
    eq_M = abs(F_N * (y_load - SCREW_Y) - F_fulcrum * back)
    return {
        'y_load_mm': round(y_load, 3),
        'y_fulcrum_mm': round(y_fulcrum, 3),
        'F_screw_N': round(F_screw, 2),
        'F_fulcrum_N': round(F_fulcrum, 2),
        'ratio_Fscrew_over_F': round(F_screw / F_N, 3) if F_N > 0 else 0.0,
        'eq_M_err_Nmm': eq_M,
    }


def screw_reaction_dorsal_pull(F_N: float, y_load: float) -> dict[str, Any]:
    """External screw tension for -Z reverse dorsal pull/hook under two bounding fulcrums.

    - Split-face fulcrum (y=16.20, before 0.10 mm nose clearance closes): back arm = 0.60 mm!
      On middle end (y=24.17) at 10 N sensitivity load -> 132.83 N (~133 N)!
    - Nose-tip fulcrum (y=17.30, after 0.10 mm nose socket clearance closes): back arm = 1.70 mm.
    """
    out = {}
    for label, y_piv in (('split_face_16p20_pre_contact', SPLIT_Y), ('nose_end_17p30_post_contact', NOSE_END_Y)):
        back = y_piv - SCREW_Y
        arm = max(0.0, y_load - y_piv)
        F_screw = F_N * arm / back
        F_piv = F_screw + F_N
        eq_M = abs(F_N * (y_load - SCREW_Y) - F_piv * back)
        out[label] = {
            'y_fulcrum_mm': y_piv,
            'back_arm_mm': round(back, 3),
            'F_screw_N': round(F_screw, 2),
            'F_fulcrum_N': round(F_piv, 2),
            'eq_M_err_Nmm': eq_M,
        }
    return out


def lateral_shear_brackets(F_side_N: float, y_load: float) -> dict[str, Any]:
    """+/-X lateral shear brackets on tang cheeks, pocket side walls, and M1.6 screw."""
    arm_split = max(0.0, y_load - SPLIT_Y)
    tang_len = SPLIT_Y - TANG_END_Y  # 3.35 mm
    F_couple = F_side_N * arm_split / tang_len
    F_split_cheek = F_couple + F_side_N
    A_side_walls = 2.0 * CAP_POCKET_SIDE_WALL * 3.0
    tau_side_wall = F_side_N / A_side_walls
    M_lat = F_side_N * (y_load - SCREW_Y)
    I_z = 2.0 * (3.0 * (CAP_POCKET_SIDE_WALL ** 3) / 12.0 + 3.0 * CAP_POCKET_SIDE_WALL * (2.385 ** 2))
    sigma_lat_wall = M_lat * 3.12 / I_z
    tau_screw_if_slip = F_side_N / AS_M16_MM2
    sigma_hole_bear = F_side_N / (1.80 * CAP_FLOOR_T)
    return {
        'F_side_N': F_side_N,
        'y_load_mm': round(y_load, 3),
        'M_lat_at_screw_Nmm': round(M_lat, 2),
        'tang_side_couple_N': round(F_couple, 2),
        'tang_split_cheek_reaction_N': round(F_split_cheek, 2),
        'cap_side_wall_bending_MPa': round(sigma_lat_wall, 2),
        'cap_side_wall_avg_shear_MPa': round(tau_side_wall, 2),
        'screw_shear_if_tang_slips_MPa': round(tau_screw_if_slip, 2),
        'cap_hole_bearing_if_tang_slips_MPa': round(sigma_hole_bear, 2),
    }


def seat_and_thread_stresses(F_ext_N: float, F_preload_N: float) -> dict[str, float]:
    """Upper-bound seat bearing, floor punch shear, screw axial, and fork thread shear at F_ext + F_preload."""
    F_tot = F_ext_N + F_preload_N
    A_punch = math.pi * DW_MIN * CAP_FLOOR_T
    A_th_170 = 0.75 * math.pi * D_NOM_M16 * ENGAGED_NOM_MM
    A_th_140 = 0.75 * math.pi * D_NOM_M16 * ENGAGED_MIN_MM
    A_nose_tear = 2.0 * 0.90 * 2.00  # 3.60 mm^2 nominal shear-out
    return {
        'F_ext_N': round(F_ext_N, 2),
        'F_preload_N': round(F_preload_N, 2),
        'F_total_upper_N': round(F_tot, 2),
        'seat_bearing_2p009mm2_MPa': round(F_tot / BEARING_AREA_MM2, 2),
        'cap_floor_1p10mm_punch_shear_MPa': round(F_tot / A_punch, 2),
        'screw_axial_MPa': round(F_tot / AS_M16_MM2, 2),
        'fork_thread_shear_1p70mm_MPa': round(F_tot / A_th_170, 2),
        'fork_thread_shear_1p40mm_MPa': round(F_tot / A_th_140, 2),
        'fork_nose_tearout_MPa': round(F_tot / A_nose_tear, 2),
    }


def compute_all_brackets(F_sens_N: float = 10.0) -> dict[str, Any]:
    """Compute reconciled 4-digit lever, palmar, reverse-pull (~133 N), lateral, and seat/thread brackets.

    Note: F_sens_N = 10.0 N is an UNCERTIFIED ANALYTICAL SENSITIVITY LOAD ONLY, NOT a 10 N rating.
    """
    ref_opus = screw_reaction_palmar_press(F_sens_N, 19.30)
    mid_pad = screw_reaction_palmar_press(F_sens_N, DIGIT_GEOM['middle']['pad_center_y_mm'])
    mid_end = screw_reaction_palmar_press(F_sens_N, DIGIT_GEOM['middle']['cap_end_y_mm'])
    mid_rev_end = screw_reaction_dorsal_pull(F_sens_N, DIGIT_GEOM['middle']['cap_end_y_mm'])
    pct_pad = round((mid_pad['F_screw_N'] / ref_opus['F_screw_N'] - 1.0) * 100.0, 1)
    pct_end = round((mid_end['F_screw_N'] / ref_opus['F_screw_N'] - 1.0) * 100.0, 1)

    digits_out = {}
    for d in DIGITS:
        g = DIGIT_GEOM[d]
        pp_pad = screw_reaction_palmar_press(F_sens_N, g['pad_center_y_mm'])
        pp_end = screw_reaction_palmar_press(F_sens_N, g['cap_end_y_mm'])
        dp_pad = screw_reaction_dorsal_pull(F_sens_N, g['pad_center_y_mm'])
        dp_end = screw_reaction_dorsal_pull(F_sens_N, g['cap_end_y_mm'])
        lat_end = lateral_shear_brackets(F_sens_N, g['cap_end_y_mm'])
        digits_out[d] = {
            'geom': g,
            'palmar_press_sensitivity_pad': pp_pad,
            'palmar_press_sensitivity_end': pp_end,
            'dorsal_pull_sensitivity_pad': dp_pad,
            'dorsal_pull_sensitivity_end': dp_end,
            'lateral_shear_sensitivity_end': lat_end,
            'seat_and_thread_palmar_end': {
                'preload_0N': seat_and_thread_stresses(pp_end['F_screw_N'], 0.0),
                'preload_40N_assumed': seat_and_thread_stresses(pp_end['F_screw_N'], 40.0),
                'preload_80N_ref': seat_and_thread_stresses(pp_end['F_screw_N'], 80.0),
            },
            'seat_and_thread_reverse_dorsal_pull_end_pre_contact': {
                'preload_0N': seat_and_thread_stresses(dp_end['split_face_16p20_pre_contact']['F_screw_N'], 0.0),
                'preload_40N_assumed': seat_and_thread_stresses(dp_end['split_face_16p20_pre_contact']['F_screw_N'], 40.0),
            },
            'seat_and_thread_reverse_dorsal_pull_end_post_contact': {
                'preload_0N': seat_and_thread_stresses(dp_end['nose_end_17p30_post_contact']['F_screw_N'], 0.0),
                'preload_40N_assumed': seat_and_thread_stresses(dp_end['nose_end_17p30_post_contact']['F_screw_N'], 40.0),
            },
            'unit_scaling_1N_palmar_end_Fscrew_N': pp_end['ratio_Fscrew_over_F'],
            'unit_scaling_1N_reverse_pull_end_pre_contact_Fscrew_N': round(
                dp_end['split_face_16p20_pre_contact']['F_screw_N'] / F_sens_N, 3
            ),
        }

    return {
        'sensitivity_load_N': F_sens_N,
        'rating_disclaimer': 'NO 10 N RATING ISSUED. 10 N is an uncertified analytical sensitivity load only.',
        'reconciled_lever_summary': {
            'opus_formula': 'F_screw = F * (y_load - 13.25) / (15.60 - 13.25) = F * (y_load - 13.25) / 2.35',
            'at_little_pad_y19p30': ref_opus,
            'at_middle_pad_y22p50': mid_pad,
            'at_middle_end_y24p17': mid_end,
            'at_middle_reverse_dorsal_pull_end_y24p17': mid_rev_end,
            'corrected_finding': (
                f'Reconciled against fork-strength82 prose typo: at y=22.50 mm (middle pad), 10 N palmar sensitivity load '
                f'drives {mid_pad["F_screw_N"]:.2f} N (~39.4 N, +{pct_pad}% vs 25.74 N) — NOT 41.5 N (+61%). '
                f'At middle cap end (y=24.17 mm), palmar press drives {mid_end["F_screw_N"]:.2f} N (+{pct_end}%), '
                f'while reverse dorsal pull before nose contact (y_fulcrum=16.20, 0.60 mm back arm) drives '
                f'{mid_rev_end["split_face_16p20_pre_contact"]["F_screw_N"]:.2f} N (~133 N) — governing the seat!'
            ),
        },
        'digits': digits_out,
        'materials_assumed_inputs_only': MATERIALS,
        'fork_walls_mm': FORK_WALLS,
        'bearing_area_mm2': round(BEARING_AREA_MM2, 4),
    }
