"""As-assembled Contour v4.2 tendon geometry, differential motion, preload & take-up audit.

Portable check scoped to hand20/contour/cable. Integrates with hand20/contour/layout
(via CONTOUR_ROOT / CONTOUR_DIR or sibling ../layout) while falling back cleanly to
local inputs/ if run standalone.

Reuses params.py, route.py, lips.py, tendon_eval.py, and api.py.
No cycle-life, safety-rating, safe-grip, or firmware qualification claims are made.
"""
from __future__ import annotations
import importlib.util
import json
import os
from math import acos, atan2, cos, degrees, hypot, pi, radians, sin, tan
from pathlib import Path
import numpy as np

import a1_digit as A1
import params as C
import route as R
import lips as L
import tendon_eval as TE
import api as API

ROOT = Path(__file__).resolve().parents[1]


def _resolve_layout_dir() -> Path | None:
    """Resolve portable hand20/contour/layout path via CONTOUR_ROOT, CONTOUR_DIR, or sibling ../layout."""
    candidates = []
    for var in ("CONTOUR_ROOT", "CONTOUR_DIR"):
        val = os.environ.get(var)
        if val:
            candidates.append(Path(val))
    candidates.append(ROOT.parent / "layout")
    for p in candidates:
        if (p / "frames.py").is_file() and (p / "config" / "poses.json").is_file():
            return p.resolve()
    return None


def _load_layout_frames(layout_dir: Path | None):
    if layout_dir is None:
        return None
    import sys
    spec = importlib.util.spec_from_file_location("contour_layout_frames", str(layout_dir / "frames.py"))
    mod = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = mod
    spec.loader.exec_module(mod)
    return mod


def _palm_exact_3d(d: str, q_local: tuple[float, float, float, float], s: str) -> dict:
    """Exact 3D palm run from drum groove tangent to moving spread eyelet, plus drum tangent angle & eyelet bend."""
    c_drum, _ = C.drum(d)
    m = 1.0 if s == "D" else -1.0
    x_lane = C.X_D if s == "D" else C.X_P1
    xg = c_drum[0] + C.drum_groove(d, s)

    # Moving spread eyelet in neutral MCP digit frame (rotates about (-6.5, -24.0) by local spread q_local[0])
    F = A1.frames(d, q_local)
    E = (F["carrier"] @ np.array([x_lane, A1.SPREAD_Y, m * 8.9, 1.0]))[:3]

    # Tangent in the YZ plane of the drum groove (drum axis is X, groove plane is x = xg)
    f_rad, p_tan_yz, _ = R.tangent((c_drum[1], m * c_drum[2]), C.DRUM_R, (E[1], m * E[2]), 0.0)
    P_tan = np.array([xg, p_tan_yz[0], m * p_tan_yz[1]])

    # Exact 3D Euclidean chord from drum groove tangent to moving eyelet
    v_palm = E - P_tan
    L_palm_3d = float(np.linalg.norm(v_palm))
    L_palm_yz = float(hypot(v_palm[1], v_palm[2]))

    # Fleet angle (out of YZ plane) at drum groove
    fleet_deg = degrees(atan2(abs(v_palm[0]), L_palm_yz))

    # Carrier incoming tangent direction in carrier frame -> transformed to neutral MCP digit frame
    h_car = R.runs(d)["carrier"][0][0]
    u_car_local = np.array([0.0, cos(h_car), m * sin(h_car)])
    u_car_digit = F["carrier"][:3, :3] @ u_car_local
    u_palm = v_palm / L_palm_3d
    dot_eye = float(np.clip(np.dot(u_palm, u_car_digit), -1.0, 1.0))
    eye_bend_rad = acos(dot_eye)
    # Finite-radius eyelet lip (R_eff = EYE_R + WIRE/2) shortens straight-corner path by R_eff*(2*tan(a/2) - a)
    r_eye_eff = C.EYE_R + C.WIRE / 2.0
    eye_arc_delta = -r_eye_eff * (2.0 * tan(eye_bend_rad / 2.0) - eye_bend_rad)

    return dict(
        L_palm_3d=L_palm_3d,
        L_palm_yz=L_palm_yz,
        tan_angle_rad=float(f_rad),
        fleet_deg=fleet_deg,
        eye_bend_deg=degrees(eye_bend_rad),
        eye_arc_delta_mm=float(eye_arc_delta),
    )


def _finger_exact_length(d: str, q_local: tuple[float, float, float, float], s: str) -> dict:
    """Exact distal rail length from spread eyelet to fingertip anchor, including dorsal MCP lip lift."""
    r1, r2, r3 = C.radii(d)
    t = R.turns(d, q_local)
    L_law = R.length(d, q_local, s)
    lip_lifted = (s == "D") and (t["D1"] < 0.0)
    lip_delta_mm = 0.0
    if lip_lifted:
        # Replace ideal negative-wrap MCP law with actual taut string over fixed R=5.3 dorsal lip
        L_lip_run = L.run(d, 0, q_local[1], use_lip=True)[0]
        L_lip_law = L.law(d, 0, q_local[1])
        lip_delta_mm = L_lip_run - L_lip_law
    return dict(
        L_finger_mm=L_law + lip_delta_mm,
        L_law_mm=L_law,
        lip_lifted=lip_lifted,
        lip_delta_mm=lip_delta_mm,
    )


def exact_branch_state(
    d: str,
    q_world: tuple[float, float, float, float],
    drum_angle_deg: float,
    neutral_ref: dict | None = None,
) -> dict:
    """Compute exact 3D geometric length change of opposed strands D and P at world pose q_world.

    Sign convention:
      delta_s > 0 -> geometric path lengthened relative to neutral (parasitic tension growth)
      delta_s < 0 -> geometric path shortened relative to neutral (slack / tension loss)
    """
    ql = (C.side(d) * q_world[0], q_world[1], q_world[2], q_world[3])
    out = {}
    for s in "DP":
        pm = _palm_exact_3d(d, ql, s)
        fg = _finger_exact_length(d, ql, s)
        # Drum payout: positive drum_angle_deg pulls P onto drum (shortens free P, lengthens free D)
        # In terms of total wire from drum stop -> tangent -> eyelet -> tip stop:
        #   D: arc on drum = R_drum * (wrap0_D - drum_angle - (tan_angle - tan_angle_0))
        #      Wait: check sign of tan_angle! In route.py _wheel(r, a, u), tangent point is at u=0, angle (-a) from +Z.
        #      Moving tangent point by +df moves tangent clockwise toward +Y (shrinking arc on drum for D by -R*df? Let's verify via tangent!).
        #      Actually, in R.centreline: sweep(DRUM_R, degrees(f), -wd, 0, ...) -> start stop is at u=-wd (fixed on drum after rotation),
        #      tangent is at u=0 -> angle (0 - f) = -f. On the rotating drum, a fixed stop initially at (-wd0 - f0) rotates by +dt (toward -Z/+Y for D),
        #      so its new angle in digit frame is (-wd0 - f0 + dt). The tangent point is at (-f).
        #      Therefore the wound arc on the drum from stop to tangent is:
        #        arc_D = (-f) - (-wd0 - f0 + dt) = wd0 - dt + (f0 - f)  [for D, where +dt pays out D]
        #      For P (mirrored in Z, _pt flips Z): stop rotates by -dt in mirrored coords, so:
        #        arc_P = wd0 + dt + (f0 - f)  [for P, where +dt winds on P]
        #      Total required wire length from drum stop to tip stop = R_drum * arc + L_palm_3d + eye_arc_delta + L_finger.
        out[s] = dict(
            palm=pm,
            finger=fg,
            L_rail_no_drum=pm["L_palm_3d"] + pm["eye_arc_delta_mm"] + fg["L_finger_mm"],
        )

    if neutral_ref is None:
        return out

    res = {}
    for s in "DP":
        f0 = neutral_ref[s]["palm"]["tan_angle_rad"]
        f1 = out[s]["palm"]["tan_angle_rad"]
        sgn = -1.0 if s == "D" else 1.0
        # Change in wound arc on drum (positive = more wire consumed on drum)
        d_drum_arc = C.DRUM_R * (sgn * radians(drum_angle_deg) + (f0 - f1))
        d_rail = out[s]["L_rail_no_drum"] - neutral_ref[s]["L_rail_no_drum"]
        delta_mm = d_drum_arc + d_rail
        res[s] = dict(
            delta_mm=delta_mm,
            d_drum_arc_mm=d_drum_arc,
            d_rail_mm=d_rail,
            d_palm_3d_mm=out[s]["palm"]["L_palm_3d"] - neutral_ref[s]["palm"]["L_palm_3d"],
            d_palm_tan_mm=C.DRUM_R * (f0 - f1),
            d_eye_arc_mm=out[s]["palm"]["eye_arc_delta_mm"] - neutral_ref[s]["palm"]["eye_arc_delta_mm"],
            lip_lifted=out[s]["finger"]["lip_lifted"],
            lip_delta_mm=out[s]["finger"]["lip_delta_mm"],
            fleet_deg=out[s]["palm"]["fleet_deg"],
            eye_bend_deg=out[s]["palm"]["eye_bend_deg"],
        )

    delta_sum = res["D"]["delta_mm"] + res["P"]["delta_mm"]
    delta_diff = 0.5 * (res["D"]["delta_mm"] - res["P"]["delta_mm"])
    # Optimal drum angle that would make delta_D == delta_P = delta_sum / 2
    # Since delta_D decreases by R_drum*dtheta and delta_P increases by R_drum*dtheta:
    # delta_D - delta_P - 2*R_drum*dtheta = 0  =>  dtheta = delta_diff / R_drum
    dtheta_opt_deg = degrees(delta_diff / C.DRUM_R)
    dip_drift_deg = degrees(delta_diff / C.TIP_R)

    return dict(
        D=res["D"],
        P=res["P"],
        delta_sum_mm=delta_sum,
        delta_half_sum_mm=0.5 * delta_sum,
        delta_diff_mm=delta_diff,
        drum_opt_correction_deg=dtheta_opt_deg,
        unloaded_dip_drift_deg=dip_drift_deg,
    )


def _drum_angle_layout(layout_frames, d: str, q_world: tuple[float, float, float, float]) -> float:
    """Evaluate exact layout/frames.py drum_angle(d, q) if available, else route.drum_turn."""
    if layout_frames is not None:
        q_dict = {
            f"{d}_spread": q_world[0],
            f"{d}_mcp": q_world[1],
            f"{d}_pip": q_world[2],
            f"{d}_dip": q_world[3],
        }
        return float(layout_frames.drum_angle(d, q_dict))
    ql = (C.side(d) * q_world[0], q_world[1], q_world[2], q_world[3])
    return float(R.drum_turn(d, ql))


def _interp_path(q0, q1, n=21):
    q0, q1 = np.array(q0, float), np.array(q1, float)
    return [tuple(q0 + t * (q1 - q0)) for t in np.linspace(0.0, 1.0, n)]


def audit_variant(vname: str, layout_dir: Path | None, layout_frames) -> dict:
    C.set_variant(vname)
    te = TE.evaluate()
    cand_id = "ss316_045_7x19" if vname == "ss045" else "w_035_7x19_unverified"
    cand = next(c for c in te["candidates"] if c["id"] == cand_id)
    EA_N = cand["EA_kN"] * 1e3
    mbl_N = cand["mbl_verified_N"] or cand["mbl_est_N"]

    poses_path = (layout_dir / "config" / "poses.json") if layout_dir else (ROOT / "inputs" / "poses.json")
    poses_all = json.loads(poses_path.read_text())["poses"]
    named5 = ("neutral", "rest", "graceful", "fist", "pinch_index")
    get_q = lambda pname, d: (0.0, 0.0, 0.0, 0.0) if pname == "neutral" else tuple(poses_all[pname][d])

    # Rated DIP torque cap: 0.277 N*m at drum (R=9.5) -> 0.210 N*m at DIP (R=7.2) -> ΔT_total = 29.16 N
    # If both strands remain taut, symmetric load split adds +14.58 N on active branch and -14.58 N on slack branch.
    # If slack branch hits 0 N, active branch carries full 29.16 N.
    dT_sym = 0.5 * (C.MOTOR_LIMIT / (C.DRUM_R * 1e-3))  # 14.58 N per branch

    digits_rep = {}
    defects_flagged = []

    for d in C.FINGERS:
        # Neutral reference
        ref0 = exact_branch_state(d, (0.0, 0.0, 0.0, 0.0), 0.0, neutral_ref=None)
        # Neutral total strand lengths (drum stop to tip stop, including neutral drum wrap)
        wd0 = R.drum_wrap(d, "D")
        wp0 = R.drum_wrap(d, "P")
        L_D0 = C.DRUM_R * radians(wd0) + ref0["D"]["L_rail_no_drum"]
        L_P0 = C.DRUM_R * radians(wp0) + ref0["P"]["L_rail_no_drum"]
        L_loop = L_D0 + L_P0
        # Loop stiffness: dT_avg per mm of delta_sum (both branches in series through DIP)
        k_loop_N_per_mm = EA_N / L_loop
        k_D_N_per_mm = EA_N / L_D0
        k_P_N_per_mm = EA_N / L_P0

        # 1. Check layout/frames.py drum_angle vs route.drum_turn sign/magnitude across spread!
        sp_lo_w, sp_hi_w = C.PROFILE["limits"]["spread"][d]
        max_formula_diff_deg = 0.0
        for sp_w in (sp_lo_w, 0.0, sp_hi_w):
            q_w = (sp_w, 0.0, 0.0, 0.0)
            ql = (C.side(d) * sp_w, 0.0, 0.0, 0.0)
            da_layout = _drum_angle_layout(layout_frames, d, q_w)
            da_route = float(R.drum_turn(d, ql))
            max_formula_diff_deg = max(max_formula_diff_deg, abs(da_layout - da_route))

        # 2. Evaluate the 5 named poses (plus all poses in poses.json)
        pose_results = {}
        for pname in named5:
            qw = get_q(pname, d)
            da = _drum_angle_layout(layout_frames, d, qw)
            st = exact_branch_state(d, qw, da, neutral_ref=ref0)
            dT_avg = k_loop_N_per_mm * st["delta_sum_mm"]
            pose_results[pname] = dict(
                q_world=list(qw),
                drum_deg=round(da, 2),
                delta_D_mm=round(st["D"]["delta_mm"], 4),
                delta_P_mm=round(st["P"]["delta_mm"], 4),
                delta_sum_mm=round(st["delta_sum_mm"], 4),
                delta_diff_mm=round(st["delta_diff_mm"], 4),
                dip_drift_deg=round(st["unloaded_dip_drift_deg"], 3),
                dT_avg_N=round(dT_avg, 2),
                lip_lifted=st["D"]["lip_lifted"],
            )

        # 3. Coupled gesture paths & reversals (matching v42_audit.json + full reversals + spread/lip sweeps)
        trajectories = {
            "neutral->rest": _interp_path(get_q("neutral", d), get_q("rest", d), 21),
            "rest->graceful": _interp_path(get_q("rest", d), get_q("graceful", d), 21),
            "graceful->fist": _interp_path(get_q("graceful", d), get_q("fist", d), 21),
            "fist->neutral_rev": _interp_path(get_q("fist", d), get_q("neutral", d), 21),
            "rest->pinch_index": _interp_path(get_q("rest", d), get_q("pinch_index", d), 21),
            "pinch_index->rest_rev": _interp_path(get_q("pinch_index", d), get_q("rest", d), 21),
            "spread_sweep_neutral": [(sp, 0.0, 0.0, 0.0) for sp in np.linspace(sp_lo_w, sp_hi_w, 25)],
            "spread_sweep_flexed": [(sp, 70.0, 90.0, 60.0) for sp in np.linspace(sp_lo_w, sp_hi_w, 25)],
            "mcp_ext_to_fist_rev": _interp_path((0.0, -5.0, 0.0, 0.0), get_q("fist", d), 25),
        }

        worst_slack_sum = 0.0
        worst_growth_sum = 0.0
        worst_branch_slack = 0.0
        worst_branch_growth = 0.0
        worst_dip_drift_deg = 0.0
        worst_slack_where = ""
        worst_growth_where = ""
        max_fleet = 0.0
        max_eye_bend = 0.0
        max_eye_arc_delta = 0.0

        traj_summary = {}
        for tname, qs in trajectories.items():
            s_min, s_max, b_min, b_max, d_max = 1e9, -1e9, 1e9, -1e9, 0.0
            for qw in qs:
                da = _drum_angle_layout(layout_frames, d, qw)
                st = exact_branch_state(d, qw, da, neutral_ref=ref0)
                ds = st["delta_sum_mm"]
                bmin_q = min(st["D"]["delta_mm"], st["P"]["delta_mm"])
                bmax_q = max(st["D"]["delta_mm"], st["P"]["delta_mm"])
                s_min, s_max = min(s_min, ds), max(s_max, ds)
                b_min, b_max = min(b_min, bmin_q), max(b_max, bmax_q)
                d_max = max(d_max, abs(st["unloaded_dip_drift_deg"]))
                max_fleet = max(max_fleet, st["D"]["fleet_deg"], st["P"]["fleet_deg"])
                max_eye_bend = max(max_eye_bend, st["D"]["eye_bend_deg"], st["P"]["eye_bend_deg"])
                max_eye_arc_delta = max(max_eye_arc_delta, abs(st["D"]["d_eye_arc_mm"]), abs(st["P"]["d_eye_arc_mm"]))
                if ds < worst_slack_sum:
                    worst_slack_sum = ds
                    worst_slack_where = f"{tname}@{[round(float(x),1) for x in qw]}"
                if ds > worst_growth_sum:
                    worst_growth_sum = ds
                    worst_growth_where = f"{tname}@{[round(float(x),1) for x in qw]}"
                worst_branch_slack = min(worst_branch_slack, bmin_q)
                worst_branch_growth = max(worst_branch_growth, bmax_q)
                worst_dip_drift_deg = max(worst_dip_drift_deg, abs(st["unloaded_dip_drift_deg"]))
            traj_summary[tname] = dict(
                delta_sum_range_mm=[round(s_min, 4), round(s_max, 4)],
                branch_delta_range_mm=[round(b_min, 4), round(b_max, 4)],
                max_dip_drift_deg=round(d_max, 3),
            )

        # 4. Pure spread sensitivity (live corrected -0.3*sin vs zero comp vs known-wrong +0.3*sin control)
        spread_sens = {}
        max_drift_live_sp = 0.0
        max_drift_wrong_sp = 0.0
        for sp_w in (sp_lo_w, sp_hi_w):
            qw = (sp_w, 0.0, 0.0, 0.0)
            da_live = _drum_angle_layout(layout_frames, d, qw)
            st_live = exact_branch_state(d, qw, da_live, neutral_ref=ref0)
            st_zero = exact_branch_state(d, qw, 0.0, neutral_ref=ref0)
            st_wrong = exact_branch_state(d, qw, -da_live, neutral_ref=ref0)
            max_drift_live_sp = max(max_drift_live_sp, abs(st_live["unloaded_dip_drift_deg"]))
            max_drift_wrong_sp = max(max_drift_wrong_sp, abs(st_wrong["unloaded_dip_drift_deg"]))
            spread_sens[f"spread_{sp_w:+.0f}deg"] = dict(
                live_corrected_minus_sign=dict(
                    delta_D_mm=round(st_live["D"]["delta_mm"], 4),
                    delta_P_mm=round(st_live["P"]["delta_mm"], 4),
                    delta_sum_mm=round(st_live["delta_sum_mm"], 4),
                    dip_drift_deg=round(st_live["unloaded_dip_drift_deg"], 4),
                ),
                without_spread_comp=dict(
                    delta_D_mm=round(st_zero["D"]["delta_mm"], 4),
                    delta_P_mm=round(st_zero["P"]["delta_mm"], 4),
                    dip_drift_deg=round(st_zero["unloaded_dip_drift_deg"], 4),
                ),
                known_wrong_plus_sign_control=dict(
                    delta_D_mm=round(st_wrong["D"]["delta_mm"], 4),
                    delta_P_mm=round(st_wrong["P"]["delta_mm"], 4),
                    delta_sum_mm=round(st_wrong["delta_sum_mm"], 4),
                    dip_drift_deg=round(st_wrong["unloaded_dip_drift_deg"], 4),
                ),
            )
        if max_drift_live_sp > 0.05 or max_drift_wrong_sp < 2.0 * max_drift_live_sp:
            defects_flagged.append(
                f"D_SPREAD_SIGN ({d}): live spread drift ({max_drift_live_sp:.4f} deg) failed verification against wrong-sign control ({max_drift_wrong_sp:.4f} deg)"
            )

        # 5. Single vs multi-turn spool & mechanical travel across full allowed 4D joint grid
        grid = R.grid(d, n=(5, 9, 9, 7))
        dt_grid = [R.drum_turn(d, q) for q in grid]
        dt_min, dt_max = min(dt_grid), max(dt_grid)
        wrap_D_min, wrap_D_max = wd0 - dt_max, wd0 - dt_min
        wrap_P_min, wrap_P_max = wp0 + dt_min, wp0 + dt_max
        single_turn_ok = (wrap_D_max < 360.0) and (wrap_P_max < 360.0) and (wrap_D_min >= 24.9) and (wrap_P_min >= 24.9)

        # 6. Preload, tension growth, uncertainty & 3.2 mm take-up budget
        # Worst-case loop tension loss from geometric shortening (unloaded):
        dT_slack_geom = k_loop_N_per_mm * abs(min(0.0, worst_slack_sum))
        dT_growth_geom = k_loop_N_per_mm * max(0.0, worst_growth_sum)
        # Uncertainty: +/-0.02 mm effective pitch/groove seating error over 3 wheels (~0.06 mm loop) & +/-20% E_eff
        dT_uncert_geom = (1.20 * k_loop_N_per_mm) * (abs(min(0.0, worst_slack_sum)) + 0.06)
        # Preload needed to stay >= 5 N taut:
        #   - Unloaded (nominal): 5.0 + dT_slack_geom
        #   - Under rated symmetric DIP torque (±0.21 N*m -> ±14.58 N/branch): 5.0 + 14.58 + dT_slack_geom
        #   - Under rated DIP torque + worst-case geometric & +20% stiffness uncertainty: 5.0 + 14.58 + dT_uncert_geom
        T0_min_unloaded = 5.0 + dT_slack_geom
        T0_min_rated = 5.0 + dT_sym + dT_slack_geom
        T0_min_rated_uncert = 5.0 + dT_sym + dT_uncert_geom
        # Peak active tension at nominal T0 = 25 N + rated load + geometric growth:
        T_peak_at_T0_25 = C.PRETENSION + dT_sym + dT_growth_geom
        # Take-up travel budget vs 3.2 mm fingertip side-adjuster stroke:
        stretch_preload_mm = C.PRETENSION / k_loop_N_per_mm  # total loop elastic stretch at 25 N
        bedding_02pct_mm = 0.002 * L_loop                    # 0.2% constructional stretch (low end)
        bedding_05pct_mm = 0.005 * L_loop                    # 0.5% constructional stretch (high end for un-prestressed 7x19)
        cut_tol_mm = 0.50                                    # ±0.25 mm/strand swaged assembly tolerance (0.50 mm loop)
        takeup_nominal_mm = stretch_preload_mm + bedding_02pct_mm + cut_tol_mm + abs(worst_slack_sum)
        takeup_worst_mm = stretch_preload_mm + bedding_05pct_mm + 1.00 + abs(worst_slack_sum)

        # Check for defects to flag!
        if max_formula_diff_deg > 0.05:
            defects_flagged.append(
                f"{d}: layout/frames.py drum_angle differs from route.drum_turn by {max_formula_diff_deg:.3f} deg"
            )
        if not single_turn_ok:
            defects_flagged.append(f"{d}: drum wrap exceeds single-turn 360 deg or drops below 25 deg")
        if takeup_worst_mm > C.TENSION_STROKE:
            defects_flagged.append(
                f"{d} ({vname}): worst-case un-prestretched take-up ({takeup_worst_mm:.2f} mm = {stretch_preload_mm:.2f} elastic + {bedding_05pct_mm:.2f} 0.5% bedding + 1.00 cut tol) exceeds {C.TENSION_STROKE:.1f} mm side-adjuster stroke; pre-stretching/proof-loading strands before final swage/zeroing is mandatory"
            )

        digits_rep[d] = dict(
            L_D0_mm=round(L_D0, 2),
            L_P0_mm=round(L_P0, 2),
            L_loop_mm=round(L_loop, 2),
            k_loop_N_per_mm=round(k_loop_N_per_mm, 2),
            layout_vs_route_drum_angle_max_diff_deg=round(max_formula_diff_deg, 4),
            named_5_poses=pose_results,
            trajectories=traj_summary,
            spread_sensitivity=spread_sens,
            worst_across_paths=dict(
                worst_loop_slack_mm=round(worst_slack_sum, 4),
                worst_loop_slack_where=worst_slack_where,
                worst_loop_growth_mm=round(worst_growth_sum, 4),
                worst_loop_growth_where=worst_growth_where,
                worst_branch_slack_mm=round(worst_branch_slack, 4),
                worst_branch_growth_mm=round(worst_branch_growth, 4),
                worst_unloaded_dip_drift_deg=round(worst_dip_drift_deg, 3),
                max_palm_fleet_deg=round(max_fleet, 2),
                max_eyelet_bend_deg=round(max_eye_bend, 2),
                max_eyelet_arc_delta_mm=round(max_eye_arc_delta, 4),
            ),
            spool_and_travel=dict(
                single_turn_only=single_turn_ok,
                drum_travel_deg=round(dt_max - dt_min, 2),
                drum_range_deg=[round(dt_min, 2), round(dt_max, 2)],
                wrap_D_range_deg=[round(wrap_D_min, 1), round(wrap_D_max, 1)],
                wrap_P_range_deg=[round(wrap_P_min, 1), round(wrap_P_max, 1)],
                single_turn_margin_deg=round(360.0 - max(wrap_D_max, wrap_P_max), 1),
            ),
            compliance_and_preload=dict(
                EA_kN=cand["EA_kN"],
                mbl_N=mbl_N,
                dT_slack_geom_N=round(dT_slack_geom, 2),
                dT_growth_geom_N=round(dT_growth_geom, 2),
                T0_min_unloaded_N=round(T0_min_unloaded, 1),
                T0_min_rated_0p21Nm_N=round(T0_min_rated, 1),
                T0_min_rated_with_uncert_N=round(T0_min_rated_uncert, 1),
                T_peak_at_T0_25N_rated_N=round(T_peak_at_T0_25, 1),
                pct_mbl_at_T0_25N_rated=round(100.0 * T_peak_at_T0_25 / mbl_N, 1),
                stretch_at_25N_mm=round(stretch_preload_mm, 2),
                bedding_02pct_mm=round(bedding_02pct_mm, 2),
                bedding_05pct_mm=round(bedding_05pct_mm, 2),
                takeup_nominal_prestretched_mm=round(takeup_nominal_mm, 2),
                takeup_worst_unprestretched_mm=round(takeup_worst_mm, 2),
                adjuster_stroke_mm=C.TENSION_STROKE,
                nominal_fits_stroke=takeup_nominal_mm <= C.TENSION_STROKE,
                worst_unprestretched_fits_stroke=takeup_worst_mm <= C.TENSION_STROKE,
            ),
        )

    return dict(
        variant=vname,
        wire_mm=C.WIRE,
        groove_r_mm=C.GROOVE_R,
        EA_kN=cand["EA_kN"],
        digits=digits_rep,
        defects_and_constraints=defects_flagged,
    )


def main():
    layout_dir = _resolve_layout_dir()
    layout_frames = _load_layout_frames(layout_dir)

    report = dict(
        schema="contour.cable_differential_audit.v0.4",
        layout_source=str(layout_dir.relative_to(ROOT.parents[2])) if layout_dir and ROOT.parents[2] in layout_dir.parents else ("external" if layout_dir else "standalone_inputs"),
        anti_claims=[
            "Geometric and linear-elastic compliance audit only; no hardware built, pull-tested, or fatigue-cycled.",
            "Friction/capstan hysteresis over wheels, R5.3 lip, R5.3 eyelet, and R5.5 little shoes is NOT measured (censored; bench test required).",
            "Constructional bedding-in (0.2%-0.5%) and E_eff (+/-20%) are engineering bounds, not measured on the actual SKU lot.",
            "No cycle-life, safety-rating, safe-grip, or firmware torque-cap qualification claim is made.",
        ],
        variants={
            vname: audit_variant(vname, layout_dir, layout_frames)
            for vname in ("ss045", "w035")
        },
    )
    C.set_variant(C.DEFAULT_VARIANT)

    def _enc(o):
        if isinstance(o, np.bool_): return bool(o)
        if isinstance(o, np.integer): return int(o)
        if isinstance(o, np.floating): return float(o)
        raise TypeError(f"Unserializable: {type(o)}")

    out_path = ROOT / "results" / "differential_audit.json"
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(json.dumps(report, indent=1, default=_enc))

    # Print concise summary table for ss045
    ss = report["variants"]["ss045"]
    print(f"layout_source={report['layout_source']} | variant=ss045 (wire={ss['wire_mm']}mm, groove_r={ss['groove_r_mm']}mm, EA={ss['EA_kN']}kN)")
    print("Digit  | L_loop | d_sum [min, max] mm | DIP drift | Spool max | T0_min(rated) | Takeup(nom/worst) vs 3.2mm")
    for d in C.FINGERS:
        r = ss["digits"][d]
        w = r["worst_across_paths"]
        sp = r["spool_and_travel"]
        cp = r["compliance_and_preload"]
        print(
            f"{d:6s} | {r['L_loop_mm']:6.1f} | [{w['worst_loop_slack_mm']:+.4f}, {w['worst_loop_growth_mm']:+.4f}] "
            f"| {w['worst_unloaded_dip_drift_deg']:6.3f} deg | {max(sp['wrap_D_range_deg'][1], sp['wrap_P_range_deg'][1]):5.1f} deg "
            f"| {cp['T0_min_rated_0p21Nm_N']:5.1f} N ({cp['T0_min_rated_with_uncert_N']:.1f}N unc) "
            f"| {cp['takeup_nominal_prestretched_mm']:.2f} / {cp['takeup_worst_unprestretched_mm']:.2f} mm"
        )
    print("Flagged constraints/defects (ss045):")
    for item in ss["defects_and_constraints"]:
        print(" -", item)


if __name__ == "__main__":
    main()
