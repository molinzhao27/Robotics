"""Parametric candidate-sizing, tolerance-stack, swept-driver, and negative-control audit
for final Opus under-nail vertical M1.6x3 ISO 4762 fingertip joint (b1809453 / 004dcacc).

Candidate sizing only: portable (zero hardcoded host paths), zero CAD mutations,
NO physical qualification, and NO prescriptive torque or threadlocker values.
"""
from __future__ import annotations
import json
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parent


def evaluate_joint(
    *,
    cbore_dia: float = 3.30,
    head_od: float = 3.14,
    dw_min: float = 2.72,
    da_max: float = 2.00,
    floor_t: float = 1.10,
    clear_hole_dia: float = 1.80,
    clear_top_chamfer: float = 0.20,
    screw_len: float = 3.00,
    blind_pilot_depth: float = 2.55,
    thread_zone_depth: float | None = 2.20,
    drill_point_cone: float = 0.00,
    tap_lead_dead_zone: float = 0.30,
    screw_tip_chamfer_for_bind: float = 0.00,
    screw_tip_chamfer_for_eng: float = 0.35,
    near_tensioner_wall: float = 0.66,
    driver_shaft_dia: float = 3.00,
) -> dict:
    """Evaluate geometric fit, thread-end manufacture margin, bearing land, and driver access."""
    # 1. Counterbore worst-case diametral & radial clearance (knurled head dk_max = 3.14 mm)
    cbore_diametral_clear = cbore_dia - head_od
    cbore_radial_clear = 0.5 * cbore_diametral_clear

    # 2. Under-head fillet clearance (da_max = 2.00 mm) & flat bearing land at dw_min = 2.72 mm
    mouth_dia = clear_hole_dia + 2.0 * clear_top_chamfer
    fillet_diametral_clear = mouth_dia - da_max
    radial_bearing_land = 0.5 * (dw_min - mouth_dia)
    bearing_area_dw_min = max(0.0, 0.25 * math.pi * (dw_min**2 - mouth_dia**2))

    # 3. Engagement & blind-hole thread-end manufacture margin
    eng_len = screw_len - floor_t
    cyl_pilot_depth = blind_pilot_depth - drill_point_cone
    raw_pilot_bottom_margin = cyl_pilot_depth - eng_len

    eff_thread_cap = cyl_pilot_depth if thread_zone_depth is None else min(cyl_pilot_depth, thread_zone_depth)
    full_thread_depth = eff_thread_cap - tap_lead_dead_zone
    req_full_thread_for_bind = max(0.0, eng_len - screw_tip_chamfer_for_bind)
    lead_thread_margin = full_thread_depth - req_full_thread_for_bind

    eff_full_eng = max(0.0, min(eng_len - screw_tip_chamfer_for_eng, full_thread_depth))
    eff_pitches = eff_full_eng / 0.35

    # 4. Swept +Z driver shaft diametral clearance inside counterbore
    driver_diametral_clear = cbore_dia - driver_shaft_dia

    checks = dict(
        cbore_pass=cbore_diametral_clear >= 0.10,
        fillet_pass=fillet_diametral_clear >= 0.10,
        bearing_land_pass=(radial_bearing_land >= 0.18) and (bearing_area_dw_min >= 1.45),
        blind_bottom_pass=(raw_pilot_bottom_margin >= 0.15) and (lead_thread_margin >= 0.05),
        min_engagement_pass=eff_full_eng >= 1.35,  # >= ~3.85 full pitches (~0.85xD)
        wall_pass=near_tensioner_wall >= 0.60,
        driver_access_pass=driver_diametral_clear >= 0.10,
    )
    return dict(
        cbore_diametral_clear_mm=round(cbore_diametral_clear, 3),
        cbore_radial_clear_mm=round(cbore_radial_clear, 3),
        mouth_dia_mm=round(mouth_dia, 3),
        fillet_diametral_clear_mm=round(fillet_diametral_clear, 3),
        radial_bearing_land_dw_min_mm=round(radial_bearing_land, 3),
        bearing_area_dw_min_mm2=round(bearing_area_dw_min, 3),
        nominal_engagement_mm=round(eng_len, 3),
        effective_full_thread_eng_mm=round(eff_full_eng, 3),
        effective_full_pitches=round(eff_pitches, 2),
        raw_pilot_bottom_margin_mm=round(raw_pilot_bottom_margin, 3),
        lead_thread_margin_mm=round(lead_thread_margin, 3),
        near_tensioner_wall_mm=round(near_tensioner_wall, 3),
        driver_diametral_clear_mm=round(driver_diametral_clear, 3),
        checks=checks,
        overall_pass=all(checks.values()),
    )


def run_audit() -> dict:
    cfg = json.loads((ROOT / "candidates.json").read_text())

    # Final Opus CAD scenarios (0.20x45 break, 1.10 seat, 2.55 flat pilot, 2.20 usable thread)
    scenarios = {
        "S1_opus_final_thread_milled_to_2p55_nominal": evaluate_joint(
            floor_t=1.10, screw_len=3.00, blind_pilot_depth=2.55, thread_zone_depth=None,
            tap_lead_dead_zone=0.30, clear_hole_dia=1.80, clear_top_chamfer=0.20,
        ),
        "S2_opus_final_thread_milled_to_2p55_lmax3p20_fmin1p05": evaluate_joint(
            floor_t=1.05, screw_len=3.20, blind_pilot_depth=2.55, thread_zone_depth=None,
            tap_lead_dead_zone=0.30, clear_hole_dia=1.80, clear_top_chamfer=0.20,
        ),
        "S3_opus_final_2p20_thread_step_literal_nominal": evaluate_joint(
            floor_t=1.10, screw_len=3.00, blind_pilot_depth=2.55, thread_zone_depth=2.20,
            tap_lead_dead_zone=0.30, clear_hole_dia=1.80, clear_top_chamfer=0.20,
        ),
        "S4_opus_final_2p20_thread_step_literal_lmax3p20_FAILS": evaluate_joint(
            floor_t=1.10, screw_len=3.20, blind_pilot_depth=2.55, thread_zone_depth=2.20,
            tap_lead_dead_zone=0.30, clear_hole_dia=1.80, clear_top_chamfer=0.20,
        ),
        "S5_opus_final_form_c_tap_2p5P_nominal_FAILS": evaluate_joint(
            floor_t=1.10, screw_len=3.00, blind_pilot_depth=2.55, thread_zone_depth=None,
            tap_lead_dead_zone=0.875, clear_hole_dia=1.80, clear_top_chamfer=0.20,
        ),
        "S6_opus_final_worst_hole_1p85_csk0p20_bearing_land": evaluate_joint(
            floor_t=1.10, screw_len=3.00, blind_pilot_depth=2.55, thread_zone_depth=None,
            tap_lead_dead_zone=0.30, clear_hole_dia=1.85, clear_top_chamfer=0.20,
        ),
    }

    # Quantified parametric negative controls on REAL dimensions (ALL 7 MUST FAIL their target gate)
    neg_controls = {
        "NC1_knurled_head_3p14_in_undersized_cbore_3p10": dict(
            expected_fail="cbore_pass",
            observed=evaluate_joint(cbore_dia=3.10, head_od=3.14, thread_zone_depth=None),
        ),
        "NC2_unchamfered_1p80_tip_hole_binds_da_max_2p00": dict(
            expected_fail="fillet_pass",
            observed=evaluate_joint(clear_hole_dia=1.80, clear_top_chamfer=0.00, da_max=2.00, thread_zone_depth=None),
        ),
        "NC3_over_chamfered_csk_0p35_collapses_dw_min_land": dict(
            expected_fail="bearing_land_pass",
            observed=evaluate_joint(clear_hole_dia=1.85, clear_top_chamfer=0.35, dw_min=2.72, thread_zone_depth=None),
        ),
        "NC4_form_c_tap_2p5P_blind_bind_in_2p55_hole": dict(
            expected_fail="blind_bottom_pass",
            observed=evaluate_joint(screw_len=3.00, floor_t=1.10, blind_pilot_depth=2.55, thread_zone_depth=None, tap_lead_dead_zone=0.875),
        ),
        "NC5_lmax_3p20_fmin_1p05_against_2p20_step_with_dead_zone": dict(
            expected_fail="blind_bottom_pass",
            observed=evaluate_joint(screw_len=3.20, floor_t=1.05, blind_pilot_depth=2.55, thread_zone_depth=2.20, tap_lead_dead_zone=0.30),
        ),
        "NC6_iso_lmin_2p80_fmax_1p15_short_engagement": dict(
            expected_fail="min_engagement_pass",
            observed=evaluate_joint(screw_len=2.80, floor_t=1.15, blind_pilot_depth=2.55, thread_zone_depth=None, tap_lead_dead_zone=0.30),
        ),
        "NC7_oversized_3p40_driver_shaft_in_3p30_cbore": dict(
            expected_fail="driver_access_pass",
            observed=evaluate_joint(cbore_dia=3.30, driver_shaft_dia=3.40, thread_zone_depth=None),
        ),
    }
    for nc in neg_controls.values():
        gate = nc["expected_fail"]
        nc["caught_as_expected"] = (not nc["observed"]["checks"][gate]) and (not nc["observed"]["overall_pass"])

    return dict(
        schema="contour.tip_fasteners.audit.v3",
        status="Candidate sizing and geometric audit against final Opus fork CAD (b1809453 / 004dcacc). NO physical qualification, torque cap approval, or adhesive qualification.",
        candidate_count=len(cfg["candidates"]),
        scenarios=scenarios,
        negative_controls=neg_controls,
        all_negative_controls_caught=all(nc["caught_as_expected"] for nc in neg_controls.values()),
    )


if __name__ == "__main__":
    rep = run_audit()
    out_p = ROOT / "audit_results.json"
    out_p.write_text(json.dumps(rep, indent=2))
    print("SCENARIOS:")
    for k, v in rep["scenarios"].items():
        print(
            f"  {k:55s} pass={str(v['overall_pass']):5s} | "
            f"cbore={v['cbore_diametral_clear_mm']:+.3f} fillet={v['fillet_diametral_clear_mm']:+.3f} "
            f"area_dw={v['bearing_area_dw_min_mm2']:.3f} lead_mgn={v['lead_thread_margin_mm']:+.3f} "
            f"raw_bot={v['raw_pilot_bottom_margin_mm']:+.3f} drv={v['driver_diametral_clear_mm']:+.3f}"
        )
    print(f"NEGATIVE CONTROLS (all_caught={rep['all_negative_controls_caught']}):")
    for k, nc in rep["negative_controls"].items():
        print(f"  {k:56s} caught={nc['caught_as_expected']} (gate={nc['expected_fail']})")
    if not rep["all_negative_controls_caught"]:
        raise SystemExit(1)
