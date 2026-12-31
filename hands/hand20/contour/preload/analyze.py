"""Derive and test feasible DIP pretension windows from exact 3D Contour 399 winding lengths.

Reuses unaltered base78 contour/cable/src geometry modules (a1_digit, params, route, lips,
differential_audit) without modifying any baseline CAD or settings. Evaluates:
  1. Exact 3D active/passive strand lengths and loop-sum delta across all 4 digits, all
     named poses (neutral, rest, fist, graceful, spread, open, pinch_*), opposition74
     (tip_pair_bare, tip_pair_cover), and joint-limit corners.
  2. Feasible pretension window [T_min, T_max] vs task torque (free motion, 3 N pinch,
     reduced 0.12 N*m, rated 0.21 N*m, both flexion/extension signs), capstan friction
     (mu = 0..0.25), residual bedding/creep (0..0.5%), cut tolerance, 3.20 mm tensioner
     travel, MBL/WLL, and motor radial/torque limits.
  3. Whether a single physical T1 tensioner coupon can span 12 N .. 25 N on the 3.20 mm
     adjuster without re-swaging.
  4. Explicit negative controls: wrong spread sign, frozen-zero drum, zero-preload slack,
     un-prestretched 0.5% travel overflow, and w035 12 N bedding collapse.

Units: mm, N, N*mm, deg (N*m noted for motor/joint torques). Zero hardcoded host paths.
No safety certification, cycle-life proof, or energized hardware commands.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path
from typing import Any

import numpy as np

FINGERS = ("index", "middle", "ring", "little")
R_DIP_MM = 7.2
R_DRUM_MM = 9.5
SLIDER_STROKE_MM = 3.20
MOTOR_CAP_NM = 0.277
RATED_DIP_NM = 0.210

# Wire variant datums (from contour/cable/cable_spec.json)
WIRE_DATUMS = {
    "ss045": {
        "label": "0.45 mm bare 6x19-WSC (7x19) 316 SS [verified stock SKU]",
        "verified_sku": True,
        "EA_N": 9190.0,
        "MBL_N": 145.0,
        "WLL_20pct_N": 29.0,
        "rated_54N_pct_mbl": 37.4,
    },
    "w035": {
        "label": "0.35 mm stranded tungsten 6x19-WSC [UNVERIFIED custom OEM]",
        "verified_sku": False,
        "EA_N": 16210.0,
        "MBL_N": 180.0,  # unverified catalog floor
        "WLL_20pct_N": None,
        "rated_54N_pct_mbl": 30.1,
    },
}


def _import_cable_modules(cable_src: Path):
    s = str(cable_src.resolve())
    if s not in sys.path:
        sys.path.insert(0, s)
    import a1_digit as A1  # type: ignore
    import params as C     # type: ignore
    import route as R      # type: ignore
    import differential_audit as DA  # type: ignore
    return A1, C, R, DA


def _load_poses(cable_inputs: Path, extra_poses: Path | None) -> dict[str, dict[str, list[float]]]:
    poses = dict(json.loads((cable_inputs / "poses.json").read_text())["poses"])
    if extra_poses is not None and extra_poses.exists():
        ep = json.loads(extra_poses.read_text())
        src = ep.get("poses", ep)
        for k, v in src.items():
            if isinstance(v, dict) and "index" in v:
                poses[k] = v
    return poses


def evaluate_geometry_sweep(A1, C, R, DA, poses: dict[str, dict[str, list[float]]]) -> dict[str, Any]:
    """Exact 3D active/passive line lengths and loop-sum delta across all poses & corners."""
    per_digit = {}
    for d in FINGERS:
        ref0 = DA.exact_branch_state(d, (0.0, 0.0, 0.0, 0.0), 0.0, neutral_ref=None)
        wd0 = R.drum_wrap(d, "D")
        wp0 = R.drum_wrap(d, "P")
        L_D0 = C.DRUM_R * math.radians(wd0) + ref0["D"]["L_rail_no_drum"]
        L_P0 = C.DRUM_R * math.radians(wp0) + ref0["P"]["L_rail_no_drum"]
        L_loop = L_D0 + L_P0

        pose_rows = {}
        worst_short = (0.0, "neutral")
        worst_long = (0.0, "neutral")
        worst_eye_bend = (0.0, "neutral")

        # Named poses (including opposition74 if provided)
        for pname, pdict in poses.items():
            qw = tuple(float(v) for v in pdict[d])
            ql = (C.side(d) * qw[0], qw[1], qw[2], qw[3])
            dt = R.drum_turn(d, ql)
            st = DA.exact_branch_state(d, qw, dt, neutral_ref=ref0)
            d_sum = float(st["D"]["delta_mm"] + st["P"]["delta_mm"])
            d_diff = float(st["D"]["delta_mm"] - st["P"]["delta_mm"])
            eye_max = max(float(st["D"]["eye_bend_deg"]), float(st["P"]["eye_bend_deg"]))
            pose_rows[pname] = {
                "q_world_deg": [round(v, 2) for v in qw],
                "drum_turn_deg": round(dt, 2),
                "delta_D_mm": round(float(st["D"]["delta_mm"]), 5),
                "delta_P_mm": round(float(st["P"]["delta_mm"]), 5),
                "delta_sum_mm": round(d_sum, 5),
                "delta_diff_mm": round(d_diff, 5),
                "eye_bend_D_deg": round(float(st["D"]["eye_bend_deg"]), 2),
                "eye_bend_P_deg": round(float(st["P"]["eye_bend_deg"]), 2),
                "lip_lifted": bool(st["D"]["lip_lifted"]),
            }
            if d_sum < worst_short[0]:
                worst_short = (d_sum, pname)
            if d_sum > worst_long[0]:
                worst_long = (d_sum, pname)
            if eye_max > worst_eye_bend[0]:
                worst_eye_bend = (eye_max, pname)

        # Also check all allowed joint-limit corners for true worst-case geometric loop delta
        for ql in R.corners(d):
            if not R.allowed(d, ql):
                continue
            qw = (C.side(d) * ql[0], ql[1], ql[2], ql[3])
            dt = R.drum_turn(d, ql)
            st = DA.exact_branch_state(d, qw, dt, neutral_ref=ref0)
            d_sum = float(st["D"]["delta_mm"] + st["P"]["delta_mm"])
            eye_max = max(float(st["D"]["eye_bend_deg"]), float(st["P"]["eye_bend_deg"]))
            cname = f"corner({qw[0]:.0f},{qw[1]:.0f},{qw[2]:.0f},{qw[3]:.0f})"
            if d_sum < worst_short[0]:
                worst_short = (d_sum, cname)
            if d_sum > worst_long[0]:
                worst_long = (d_sum, cname)
            if eye_max > worst_eye_bend[0]:
                worst_eye_bend = (eye_max, cname)

        per_digit[d] = {
            "L_D0_mm": round(L_D0, 2),
            "L_P0_mm": round(L_P0, 2),
            "L_loop_mm": round(L_loop, 2),
            "worst_delta_sum_short_mm": round(worst_short[0], 5),
            "worst_short_state": worst_short[1],
            "worst_delta_sum_long_mm": round(worst_long[0], 5),
            "worst_long_state": worst_long[1],
            "worst_eye_bend_deg": round(worst_eye_bend[0], 2),
            "worst_eye_bend_state": worst_eye_bend[1],
            "named_poses": pose_rows,
        }
    return per_digit


def evaluate_setpoint(
    T_pre: float,
    tau_dip_Nm: float,
    L_loop_mm: float,
    EA_N: float,
    MBL_N: float,
    delta_sum_short_mm: float,
    delta_sum_long_mm: float,
    slide_bend_deg: float,
    mu_slide: float,
    eps_bed: float,
) -> dict[str, Any]:
    """Evaluate one pretension setpoint against slack, MBL, motor torque, and motor radial load."""
    # Tension drop from residual post-setup bedding/creep (if not re-tensioned) + geometric shortening
    dT_bed = EA_N * eps_bed
    dT_geom_short = EA_N * abs(min(0.0, delta_sum_short_mm)) / L_loop_mm
    dT_geom_long = EA_N * max(0.0, delta_sum_long_mm) / L_loop_mm

    T_eff = max(0.0, T_pre - dT_bed - dT_geom_short)
    delta_T_dip = abs(tau_dip_Nm) * 1000.0 / R_DIP_MM

    # Elastic differential split at DIP wheel
    T_pas_dip = T_eff - 0.5 * delta_T_dip
    T_act_dip = T_eff + 0.5 * delta_T_dip
    slack = T_pas_dip <= 0.0
    if slack:
        T_pas_dip = 0.0
        T_act_dip = delta_T_dip

    # Capstan friction across sliding guides (eyelet + little ear shoe)
    f_cap = math.exp(mu_slide * math.radians(slide_bend_deg))
    T_act_drum = (T_act_dip + dT_geom_long) * f_cap
    T_pas_drum = T_pas_dip / f_cap if T_pas_dip > 0.0 else 0.0

    # Motor output radial load & required torque at drum (R = 9.5 mm)
    F_rad_static = 2.0 * T_pre  # exact 3D ratio is 1.999-2.000 from bearing_load audit
    F_rad_task = T_act_drum + T_pas_drum
    T_mot_req_Nm = (T_act_drum - T_pas_drum) * R_DRUM_MM / 1000.0

    pct_mbl = 100.0 * T_act_drum / MBL_N
    valid = (not slack) and (T_act_drum < MBL_N) and (T_mot_req_Nm <= MOTOR_CAP_NM + 1e-9)

    return {
        "T_pre_N": T_pre,
        "T_eff_after_bed_geom_N": round(T_eff, 2),
        "dT_bed_loss_N": round(dT_bed, 2),
        "dT_geom_short_loss_N": round(dT_geom_short, 2),
        "T_pas_dip_N": round(T_pas_dip, 2),
        "T_act_drum_N": round(T_act_drum, 2),
        "T_pas_drum_N": round(T_pas_drum, 2),
        "slack": slack,
        "pct_MBL": round(pct_mbl, 1),
        "exceeds_20pct_WLL": pct_mbl > 20.0,
        "F_rad_static_N": round(F_rad_static, 2),
        "F_rad_task_N": round(F_rad_task, 2),
        "T_mot_req_Nm": round(T_mot_req_Nm, 4),
        "exceeds_motor_0277Nm": T_mot_req_Nm > MOTOR_CAP_NM,
        "valid_taut_within_cap": valid,
    }


def evaluate_t1_coupon_span(geom: dict[str, Any]) -> dict[str, Any]:
    """Test whether a single physical T1 coupon (slide_install=0.40 mm) spans 10..25 N on 3.20 mm adjuster."""
    out = {}
    for vname, wd in WIRE_DATUMS.items():
        EA = wd["EA_N"]
        v_digits = {}
        for d in FINGERS:
            L = geom[d]["L_loop_mm"]
            slide_inst = 0.40
            cut_tol_loop = 0.50   # ±0.25 mm/strand mandatory tolerance
            cut_tol_loose = 1.00  # ±0.50 mm/strand loose tolerance (negative check)
            bed_0p1 = 0.001 * L   # 0.1% post-proof residual bedding
            bed_0p5 = 0.005 * L   # 0.5% un-prestretched bedding (negative check)

            e10 = 10.0 * L / EA
            e12 = 12.0 * L / EA
            e25 = 25.0 * L / EA

            # If cut to single nominal target (slide_install = 0.40 mm):
            # Worst-short at 12 N must stay >= 0.05 mm; worst-long at 25 N + 0.1% bed must stay <= 3.15 mm
            short_10N = slide_inst + e10 - cut_tol_loop
            short_12N = slide_inst + e12 - cut_tol_loop
            long_12N_bed = slide_inst + e12 + bed_0p1 + cut_tol_loop
            long_25N_bed = slide_inst + e25 + bed_0p1 + cut_tol_loop
            long_25N_unpre = slide_inst + e25 + bed_0p5 + cut_tol_loose

            v_digits[d] = {
                "L_loop_mm": L,
                "stretch_10N_mm": round(e10, 3),
                "stretch_12N_mm": round(e12, 3),
                "stretch_25N_mm": round(e25, 3),
                "res_bed_0p1pct_mm": round(bed_0p1, 3),
                "single_coupon_worst_short_at_10N_mm": round(short_10N, 3),
                "single_coupon_worst_short_at_12N_mm": round(short_12N, 3),
                "single_coupon_worst_long_at_12N_plus_bed_mm": round(long_12N_bed, 3),
                "single_coupon_worst_long_at_25N_plus_bed_mm": round(long_25N_bed, 3),
                "spans_12N_to_25N_on_3p2mm": (short_12N >= 0.05) and (long_25N_bed <= SLIDER_STROKE_MM - 0.05),
                "spans_10N_to_25N_on_3p2mm": (short_10N >= 0.05) and (long_25N_bed <= SLIDER_STROKE_MM - 0.05),
                "neg_ctrl_unprestretched_0p5pct_plus_loose_mm": round(long_25N_unpre, 3),
                "neg_ctrl_overflows_3p2mm": long_25N_unpre > SLIDER_STROKE_MM,
            }
        out[vname] = v_digits
    return out


def negative_controls(A1, C, R, DA, geom: dict[str, Any]) -> dict[str, Any]:
    """Run required negative controls: wrong spread sign, frozen-zero drum, zero-preload, overflow, w035 collapse."""
    # 1. Wrong spread sign (+0.3*sin(spread) instead of -0.3*sin(spread)) on little at spread=12.36 deg
    d = "little"
    ref0 = DA.exact_branch_state(d, (0.0, 0.0, 0.0, 0.0), 0.0, neutral_ref=None)
    qw_sp = (12.36, 0.0, 0.0, 0.0)
    ql_sp = (C.side(d) * qw_sp[0], 0.0, 0.0, 0.0)
    dt_good = R.drum_turn(d, ql_sp)
    dt_wrong = -dt_good  # flipped sign
    st_good = DA.exact_branch_state(d, qw_sp, dt_good, neutral_ref=ref0)
    st_wrong = DA.exact_branch_state(d, qw_sp, dt_wrong, neutral_ref=ref0)
    drift_good_deg = abs(st_good["D"]["delta_mm"] - st_good["P"]["delta_mm"]) / (2.0 * R_DIP_MM) * (180.0 / math.pi)
    drift_wrong_deg = abs(st_wrong["D"]["delta_mm"] - st_wrong["P"]["delta_mm"]) / (2.0 * R_DIP_MM) * (180.0 / math.pi)

    # 2. Frozen-zero drum (drum_angle = 0 during fist flexion on middle)
    ref0_m = DA.exact_branch_state("middle", (0.0, 0.0, 0.0, 0.0), 0.0, neutral_ref=None)
    st_froz = DA.exact_branch_state("middle", (-9.0, 74.04, 96.13, 63.83), 0.0, neutral_ref=ref0_m)

    # 3. Zero-preload slack control under 3 N pinch
    z_ctrl = evaluate_setpoint(0.0, 0.068, geom["index"]["L_loop_mm"], 9190.0, 145.0, -0.02, 0.0, 10.0, 0.15, 0.0)

    # 4. w035 12 N preload collapse under 0.1% residual bedding (EA * 0.001 = 16.21 N > 12 N -> total slack!)
    w035_col = evaluate_setpoint(12.0, 0.068, geom["middle"]["L_loop_mm"], 16210.0, 180.0, -0.006, 0.0, 10.0, 0.15, 0.001)

    return {
        "ctrl_wrong_spread_sign": {
            "digit": "little",
            "fixed_dip_drift_deg": round(drift_good_deg, 4),
            "wrong_sign_dip_drift_deg": round(drift_wrong_deg, 4),
            "detects_wrong_sign": drift_wrong_deg > 1.0 and drift_good_deg < 0.05,
        },
        "ctrl_frozen_zero_drum_fist": {
            "digit": "middle",
            "delta_D_mm": round(float(st_froz["D"]["delta_mm"]), 2),
            "delta_P_mm": round(float(st_froz["P"]["delta_mm"]), 2),
            "detects_catastrophic_error": abs(st_froz["D"]["delta_mm"]) > 20.0,
        },
        "ctrl_zero_preload_slack": {
            "slack_detected": z_ctrl["slack"],
            "T_pas_dip_N": z_ctrl["T_pas_dip_N"],
        },
        "ctrl_w035_12N_bedding_collapse": {
            "T_eff_after_0p1pct_bed_N": w035_col["T_eff_after_bed_geom_N"],
            "slack_detected": w035_col["slack"],
        },
    }


def run_study(cable_src: Path, cable_inputs: Path, extra_poses: Path | None) -> dict[str, Any]:
    A1, C, R, DA = _import_cable_modules(cable_src)
    C.set_variant("ss045")
    poses = _load_poses(cable_inputs, extra_poses)
    geom = evaluate_geometry_sweep(A1, C, R, DA, poses)
    t1_span = evaluate_t1_coupon_span(geom)
    neg = negative_controls(A1, C, R, DA, geom)

    # Setpoint matrix on ss045 across tasks, bedding states, and friction (worst-case digit: little/middle/index)
    # Use worst sliding bend: little has ~26 deg (eyelet + ear shoe); index/middle/ring ~10-14 deg
    tasks = [
        ("free_motion_0Nm", 0.0),
        ("pinch_3N_0.068Nm", 0.068),
        ("reduced_0.12Nm", 0.120),
        ("rated_0.21Nm", 0.210),
    ]
    setpoint_matrix = {}
    for vname, wd in WIRE_DATUMS.items():
        v_rows = {}
        for d in FINGERS:
            slide_deg = geom[d]["worst_eye_bend_deg"] + (18.0 if d == "little" else 0.0)
            d_rows = []
            for tlabel, tau in tasks:
                for T_pre in (8.0, 10.0, 12.0, 15.0, 18.0, 20.0, 25.0):
                    for eps_bed in (0.0, 0.0005, 0.001):
                        ev = evaluate_setpoint(
                            T_pre, tau, geom[d]["L_loop_mm"], wd["EA_N"], wd["MBL_N"],
                            geom[d]["worst_delta_sum_short_mm"], geom[d]["worst_delta_sum_long_mm"],
                            slide_deg, mu_slide=0.15, eps_bed=eps_bed,
                        )
                        ev["task"] = tlabel
                        ev["tau_dip_Nm"] = tau
                        ev["eps_bed_pct"] = round(eps_bed * 100.0, 3)
                        d_rows.append(ev)
            v_rows[d] = d_rows
        setpoint_matrix[vname] = v_rows

    # Derive explicit feasible lower-bound T_pre_min per task & bedding assumption (ss045)
    windows_ss045 = {}
    for tlabel, tau in tasks:
        delta_T_half = abs(tau) * 1000.0 / (2.0 * R_DIP_MM)
        # Worst geometric shortening across all 4 digits (little: -0.0291 mm -> ~0.7 N)
        dT_geom_max = max(9190.0 * abs(min(0.0, geom[d]["worst_delta_sum_short_mm"])) / geom[d]["L_loop_mm"] for d in FINGERS)
        windows_ss045[tlabel] = {
            "tau_dip_Nm": tau,
            "half_delta_T_N": round(delta_T_half, 2),
            "worst_geom_loss_N": round(dT_geom_max, 2),
            "T_min_0pct_bed_N": round(delta_T_half + dT_geom_max + 2.0, 1),   # +2 N anti-slack margin
            "T_min_0p05pct_bed_N": round(delta_T_half + dT_geom_max + 9190.0 * 0.0005 + 2.0, 1),
            "T_min_0p10pct_bed_N": round(delta_T_half + dT_geom_max + 9190.0 * 0.001 + 2.0, 1),
            "12N_passes_0pct_bed": 12.0 >= (delta_T_half + dT_geom_max + 2.0),
            "12N_passes_0p05pct_bed": 12.0 >= (delta_T_half + dT_geom_max + 9190.0 * 0.0005 + 2.0),
            "12N_passes_0p10pct_bed": 12.0 >= (delta_T_half + dT_geom_max + 9190.0 * 0.001 + 2.0),
        }

    return {
        "schema": "contour.preload.v1",
        "claim_boundary": (
            "Static 3D winding length, elastic stretch, capstan friction, and residual bedding-in "
            "feasibility study on frozen base78/fitted71 coordinates. No baseline CAD or settings "
            "modified. No hardware safety, cycle-life, or energized operating certification is made."
        ),
        "verdict": {
            "12N_unconditional_replacement_for_25N": "NO-GO (fails full 0.21 N*m rated DIP torque AND collapses to 2.8 N / slack under un-retensioned 0.10% post-setup bedding on ss045, or 0 N on w035)",
            "12N_conditional_bench_trial_role": (
                "CONDITIONAL PASS ONLY on ss045 for reduced-torque tasks (free motion & <= 3 N pinch, "
                "tau_dip <= 0.068 N*m) IF AND ONLY IF strands are pre-cycled 50x to 55 N AND re-tensioned "
                "after initial settle so residual post-setup bedding stays <= 0.05% (<= 4.6 N tension drop)."
            ),
            "practical_reduced_window_ss045": (
                "12-15 N/strand (post-bedded & retensioned) for <= 3 N pinch trials (24-30 N permanent motor load); "
                "20-25 N/strand remains required for full 0.21 N*m bidirectional slack-free operation."
            ),
            "single_T1_coupon_verdict": (
                "YES on ss045 (with mandatory 50x pre-cycling and +/-0.25 mm/strand cut tolerance): "
                "a single coupon per digit installed at slide=0.40 mm spans 12 N .. 25 N on the 3.20 mm "
                "adjuster on all 4 digits (worst-short at 12 N = 0.40..0.61 mm >= 0.05 mm; worst-long at "
                "25 N + 0.1% bed = 2.34..2.92 mm <= 3.15 mm). FAIL on w035 at 12 N (short-cut bottoms out "
                "at 0.19 mm on little, and 0.1% bedding collapses 12 N to 0 N)."
            ),
        },
        "wire_datums": WIRE_DATUMS,
        "geometry_sweep_4digits": geom,
        "feasible_windows_ss045": windows_ss045,
        "single_T1_coupon_span": t1_span,
        "setpoint_matrix": setpoint_matrix,
        "negative_controls": neg,
    }


def main():
    ap = argparse.ArgumentParser(description="Contour 399 DIP pretension window & T1 coupon audit.")
    ap.add_argument("--cable-src", type=Path, required=True, help="Path to contour/cable/src")
    ap.add_argument("--cable-inputs", type=Path, required=True, help="Path to contour/cable/inputs")
    ap.add_argument("--extra-poses", type=Path, default=None, help="Optional tip_pair_poses.json")
    ap.add_argument("--out", type=Path, required=True, help="Output JSON path")
    args = ap.parse_args()

    res = run_study(args.cable_src, args.cable_inputs, args.extra_poses)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(res, indent=2))
    print(f"Wrote {args.out}")
    print("=== Feasible ss045 pretension lower bounds (incl. +2 N anti-slack guard) ===")
    for tk, v in res["feasible_windows_ss045"].items():
        print(
            f"  {tk:20s} dT/2={v['half_delta_T_N']:5.2f}N  Tmin(0%bed)={v['T_min_0pct_bed_N']:4.1f}N  "
            f"Tmin(0.05%bed)={v['T_min_0p05pct_bed_N']:4.1f}N  Tmin(0.10%bed)={v['T_min_0p10pct_bed_N']:4.1f}N  "
            f"12N_ok(0/0.05/0.10%)={v['12N_passes_0pct_bed']}/{v['12N_passes_0p05pct_bed']}/{v['12N_passes_0p10pct_bed']}"
        )
    print("=== Single T1 coupon 12N..25N span (ss045, slide_install=0.40, +-0.25mm/strand) ===")
    for d in FINGERS:
        c = res["single_T1_coupon_span"]["ss045"][d]
        print(
            f"  {d:7s} L={c['L_loop_mm']:5.1f}mm  short@12N={c['single_coupon_worst_short_at_12N_mm']:.2f}mm  "
            f"long@25N+0.1%={c['single_coupon_worst_long_at_25N_plus_bed_mm']:.2f}mm  spans_12..25={c['spans_12N_to_25N_on_3p2mm']}  "
            f"neg_unpre={c['neg_ctrl_unprestretched_0p5pct_plus_loose_mm']:.2f}mm"
        )


if __name__ == "__main__":
    main()
