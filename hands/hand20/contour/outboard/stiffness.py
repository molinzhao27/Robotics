"""Elastic shaft + finite bearing/bridge stiffness & misalignment overconstraint model.

Never assumes 100% moment relief on a rigid shaft. Models the cantilevered DIP drum +
J1506 internal rotor support + optional recessed outboard bearing (e.g. MR63ZZ 3x6x2.5)
as a 2-support statically indeterminate elastic system with:
  - finite J1506 internal radial stiffness k_mot_r and tilting stiffness k_mot_th (swept,
    because J1506 internal stiffness/ratings are UNKNOWN),
  - finite outboard support series stiffness k_out (pin bending + bearing Hertzian + wall/bridge),
  - radial coaxiality misalignment delta_mis (0..0.15 mm) and radial slip clearance c_rad,
  - separate evaluation of the 12 N/strand lower-preload alternative (zero overconstraint).

Units: mm, N, N*mm, rad. Static model bounds only — not a safety or bearing-life certification.
"""

from __future__ import annotations

import math
from typing import Any

import numpy as np

# Candidate miniature bearing requirement envelopes (catalog-nominal dimensions & static C0r;
# NOT verified for J1506 internal bearing, which is UNKNOWN).
BEARING_CANDIDATES = {
    "MR63_open": {"id_mm": 3.0, "od_mm": 6.0, "width_mm": 2.0, "C0r_N": 65.0, "label": "3x6x2.0 open (unshielded, dust risk)"},
    "MR63ZZ": {"id_mm": 3.0, "od_mm": 6.0, "width_mm": 2.5, "C0r_N": 71.0, "label": "3x6x2.5 shielded (fits R=3.0 inside M1.6 BC w/ 0.60 mm wall)"},
    "MR52ZZ": {"id_mm": 2.0, "od_mm": 5.0, "width_mm": 2.5, "C0r_N": 42.0, "label": "2x5x2.5 shielded (1.10 mm wall to M1.6, lower C0r=42 N)"},
    "MR74ZZ": {"id_mm": 4.0, "od_mm": 7.0, "width_mm": 2.5, "C0r_N": 102.0, "label": "4x7x2.5 shielded (FAILS drum M1.6 head clearance: 0.10 mm wall)"},
    "683ZZ": {"id_mm": 3.0, "od_mm": 7.0, "width_mm": 3.0, "C0r_N": 137.0, "label": "3x7x3.0 shielded (FAILS drum M1.6 head clearance: 0.10 mm wall)"},
}

# Drum geometry (from contour/cable/src/params.py & parts.py)
DRUM_FACE_TO_NEAR_MM = 0.95    # motor-side groove from J1506 output face
DRUM_FACE_TO_FAR_MM = 2.15     # open-side groove from J1506 output face
DRUM_FACE_TO_OPEN_MM = 3.10    # open drum face from J1506 output face
M16_BC_RADIUS_MM = 5.10        # 5x M1.6 bolt circle radius
M16_HEAD_RADIUS_MM = 1.50      # ISO 4762 M1.6 SHCS head radius (OD 3.0 mm)
M16_CLEAR_RADIUS_MM = 0.85     # M1.6 clearance hole radius (Ø1.7 mm)
INTERNAL_PIVOT_MM = 3.00       # assumed internal motor bearing plane inside output face


def drum_hub_ligament_check() -> dict[str, Any]:
    """Check radial wall thickness between recessed bearing OD and 5x M1.6 screw heads."""
    out = {}
    for name, b in BEARING_CANDIDATES.items():
        r_od = b["od_mm"] / 2.0
        wall_to_head = (M16_BC_RADIUS_MM - M16_HEAD_RADIUS_MM) - r_od
        wall_to_bore = (M16_BC_RADIUS_MM - M16_CLEAR_RADIUS_MM) - r_od
        out[name] = {
            **b,
            "radial_wall_to_M16_head_mm": round(wall_to_head, 3),
            "radial_wall_to_M16_bore_mm": round(wall_to_bore, 3),
            "fits_inside_5xM16_BC": wall_to_head >= 0.50,
        }
    return out


def solve_elastic_support(
    F_near: float,
    F_far: float,
    k_mot_r: float,
    k_mot_th: float,
    k_out: float,
    x_out_from_face: float = 1.85,
    delta_mis: float = 0.0,
    radial_clearance: float = 0.0,
    E_pin_MPa: float = 200e3,
    d_pin_mm: float = 3.0,
) -> dict[str, Any]:
    """Solve 2-DOF rigid-drum-on-elastic-supports equilibrium (w0, theta) at internal motor pivot.

    Coordinates x measured from internal motor pivot (x=0) toward open drum face:
      x_face = INTERNAL_PIVOT_MM (3.0 mm)
      x_near = x_face + 0.95 = 3.95 mm
      x_far  = x_face + 2.15 = 5.15 mm
      x_out  = x_face + x_out_from_face (e.g. 4.85 mm for recessed MR63ZZ centre)

    Stiffness matrix for [w_piv (mm), theta (rad)] with outboard reaction R_out = k_out * (w(x_out) - delta_eff):
      k_mot_r * w + R_out = F_near + F_far
      k_mot_th * theta + x_out * R_out = F_near * x_near + F_far * x_far

    Accounts for deadband radial clearance `radial_clearance` (e.g., H7/g6 slip fit):
    outboard bearing engages only when |w(x_out) - delta_mis| > radial_clearance.
    """
    x_face = INTERNAL_PIVOT_MM
    x_near = x_face + DRUM_FACE_TO_NEAR_MM
    x_far = x_face + DRUM_FACE_TO_FAR_MM
    x_out = x_face + x_out_from_face

    F_tot = F_near + F_far
    M_piv_ext = F_near * x_near + F_far * x_far
    M_face_ext = F_near * DRUM_FACE_TO_NEAR_MM + F_far * DRUM_FACE_TO_FAR_MM

    # First check unengaged (pure cantilever) deflection at x_out
    w0_cant = F_tot / k_mot_r
    th_cant = M_piv_ext / k_mot_th
    w_out_cant = w0_cant + x_out * th_cant

    # Effective misalignment with sign: +delta_mis pushes in load direction (reduces support),
    # -delta_mis pushes AGAINST load direction (preloads/fights motor bearing!).
    # Evaluate engaged state when k_out > 0 and |w_out_cant - delta_mis| > radial_clearance.
    if k_out <= 0.0 or abs(w_out_cant - delta_mis) <= radial_clearance:
        w0, th, R_out = w0_cant, th_cant, 0.0
    else:
        # Sign of contact gap
        sgn = 1.0 if (w_out_cant - delta_mis) > 0 else -1.0
        d_eff = delta_mis + sgn * radial_clearance
        K = np.array([
            [k_mot_r + k_out, k_out * x_out],
            [k_out * x_out, k_mot_th + k_out * x_out * x_out],
        ], dtype=float)
        rhs = np.array([F_tot + k_out * d_eff, M_piv_ext + k_out * x_out * d_eff], dtype=float)
        w0, th = np.linalg.solve(K, rhs)
        R_out = float(k_out * (w0 + x_out * th - d_eff))

    R_mot = float(k_mot_r * w0)
    M_mot_piv = float(k_mot_th * th)
    M_mot_face = float(M_face_ext - R_out * x_out_from_face)

    # Exact static equilibrium residual checks
    eq_F = abs((R_mot + R_out) - F_tot)
    eq_M = abs((M_mot_piv + R_out * x_out) - M_piv_ext)

    # Outboard pin bending stress (cantilever pin length L_pin = 2.5 mm from wall to bearing midplane)
    L_pin = 2.5
    Z_pin = math.pi * (d_pin_mm ** 3) / 32.0
    sigma_pin_MPa = abs(R_out) * L_pin / Z_pin

    return {
        "F_tot_N": round(F_tot, 3),
        "R_mot_N": round(R_mot, 3),
        "R_outboard_N": round(R_out, 3),
        "M_mot_face_Nmm": round(M_mot_face, 3),
        "M_mot_pivot3mm_Nmm": round(M_mot_piv, 3),
        "cantilever_M_face_Nmm": round(M_face_ext, 3),
        "cantilever_M_pivot3mm_Nmm": round(M_piv_ext, 3),
        "radial_relief_pct": round(100.0 * (1.0 - abs(R_mot) / F_tot), 1) if F_tot > 1e-9 else 0.0,
        "moment_pivot_relief_pct": round(100.0 * (1.0 - abs(M_mot_piv) / M_piv_ext), 1) if M_piv_ext > 1e-9 else 0.0,
        "w_out_mm": round(float(w0 + x_out * th), 5),
        "pin_bending_MPa": round(sigma_pin_MPa, 1),
        "eq_F_err_N": eq_F,
        "eq_M_err_Nmm": eq_M,
    }


def run_stiffness_study() -> dict[str, Any]:
    """Sweep motor stiffness, outboard bridge stiffness, misalignment, and 12 N preload alternative."""
    # Baseline 25 N/strand static load (F_near = 25, F_far = 25 -> F_tot = 50 N)
    # Also 12 N/strand alternative (F_near = 12, F_far = 12 -> F_tot = 24 N)
    # Plausible stiffnesses (N/mm and N*mm/rad):
    #   k_mot_r in {5e3, 15e3, 50e3} N/mm; k_mot_th in {5e6, 20e6, 100e6} N*mm/rad (5..100 N*m/rad)
    #   k_out_wall (rigid palm_frame / thumb_seat + Ø3 steel pin + MR63ZZ) ~ 4e3 N/mm
    #   k_out_thin_strap (1.0 mm cantilevered strap on middle_dip if forced into 1.4 mm gap) ~ 0.3e3 N/mm

    nominal_cases = {}
    for label, k_mr, k_mth, k_o in (
        ("cantilever_25N_baseline", 15e3, 20e6, 0.0),
        ("cantilever_12N_lower_preload", 15e3, 20e6, 0.0),
        ("outboard_rigid_wall_25N_aligned", 15e3, 20e6, 4e3),
        ("outboard_rigid_wall_25N_soft_motor", 5e3, 5e6, 4e3),
        ("outboard_rigid_wall_25N_stiff_motor", 50e3, 100e6, 4e3),
        ("outboard_thin_strap_middle_25N", 15e3, 20e6, 0.3e3),
        ("outboard_rigid_wall_12N_combined", 15e3, 20e6, 4e3),
    ):
        T = 12.0 if "12N" in label else 25.0
        nominal_cases[label] = solve_elastic_support(T, T, k_mr, k_mth, k_o, delta_mis=0.0)

    # Misalignment overconstraint sweep (negative delta_mis = worst-case fighting motor bearing!)
    misalignment_sweep = []
    for d_mis in (0.0, -0.02, -0.05, -0.10, -0.15):
        r_zero_clr = solve_elastic_support(25.0, 25.0, 15e3, 20e6, 4e3, delta_mis=d_mis, radial_clearance=0.0)
        r_slip_20um = solve_elastic_support(25.0, 25.0, 15e3, 20e6, 4e3, delta_mis=d_mis, radial_clearance=0.020)
        # Negative control: stiff motor + stiff outboard bearing (15 kN/mm) at d_mis -> severe overconstraint!
        r_overcon = solve_elastic_support(25.0, 25.0, 50e3, 100e6, 15e3, delta_mis=d_mis, radial_clearance=0.0)
        misalignment_sweep.append({
            "delta_mis_mm": d_mis,
            "zero_clearance_R_mot_N": r_zero_clr["R_mot_N"],
            "zero_clearance_R_out_N": r_zero_clr["R_outboard_N"],
            "zero_clearance_M_piv_Nmm": r_zero_clr["M_mot_pivot3mm_Nmm"],
            "slip_20um_R_mot_N": r_slip_20um["R_mot_N"],
            "slip_20um_R_out_N": r_slip_20um["R_outboard_N"],
            "stiff_overconstrained_R_mot_N": r_overcon["R_mot_N"],
            "stiff_overconstrained_R_out_N": r_overcon["R_outboard_N"],
        })

    # Negative controls
    ctrl_cant = solve_elastic_support(25.0, 25.0, 15e3, 20e6, 0.0)
    ctrl_mis_spike = solve_elastic_support(25.0, 25.0, 50e3, 100e6, 15e3, delta_mis=-0.10)
    return {
        "drum_hub_ligament_check": drum_hub_ligament_check(),
        "nominal_cases": nominal_cases,
        "misalignment_sweep": misalignment_sweep,
        "negative_controls": {
            "ctrl_zero_kout_gives_zero_relief": ctrl_cant["R_outboard_N"] == 0.0 and ctrl_cant["radial_relief_pct"] == 0.0,
            "ctrl_misaligned_stiff_increases_bearing_load": abs(ctrl_mis_spike["R_outboard_N"]) > 100.0,
            "ctrl_misaligned_stiff_R_out_N": ctrl_mis_spike["R_outboard_N"],
            "ctrl_misaligned_stiff_R_mot_N": ctrl_mis_spike["R_mot_N"],
        },
    }
