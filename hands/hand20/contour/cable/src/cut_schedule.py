"""Practical per-digit cut/swage setup & proof-fixture dimension schedule for Contour remote DIP loops.

Computed directly from as-assembled neutral geometry (params.py, route.py, differential_audit.py) and
the current 3.2 mm +X side-adjuster stroke.

Anti-claims:
  - Proof-load values are setup/bedding-in targets only (NOT validated safe working loads or strength claims).
  - Actual constructional stretch and termination pull-out must be verified on coupon samples (T1/T3).
"""
from __future__ import annotations
import json
from math import radians
from pathlib import Path

import params as C
import route as R
import tendon_eval as TE
import differential_audit as DA

ROOT = Path(__file__).resolve().parents[1]

# Practical assembly setup constants for the 3.2 mm +X side-adjuster:
#   - Target initial slider set-point after zeroing: 0.60 mm (leaves 2.60 mm of take-up stroke for
#     elastic preload stretch + residual post-proof bedding-in + cut tolerance!).
#   - Wait: let's compute the exact slider travel consumed at nominal 25 N preload so the slider lands
#     squarely inside [0.50, 2.80] mm after preload!
STOP_L = C.STOP_L                       # 2.6 mm swaged stop length
SLIDER_STROKE = C.TENSION_STROKE        # 3.2 mm total mechanical stroke
CUT_TOL_PER_STRAND = 0.25               # ±0.25 mm/strand mandatory cut/swage tolerance (±0.50 mm loop)
TARGET_PRELOAD_N = C.PRETENSION         # 25.0 N nominal initial preload (unverified bench target)


def build_schedule() -> dict:
    te = TE.evaluate()
    out = dict(
        schema="contour.cut_swage_schedule.v0.1",
        adjuster_stroke_mm=SLIDER_STROKE,
        stop_length_mm=STOP_L,
        stop_od_nominal_mm=C.STOP_D,
        mandatory_cut_tolerance_per_strand_mm=CUT_TOL_PER_STRAND,
        anti_claims=[
            "Proof-load conditioning targets are for constructional bedding-in only, NOT a claim of validated safe strength or cycle life.",
            "Unverified tension: actual preload tension must be measured with a tensiometer/load cell during setup, not inferred solely from screw turns.",
            "Friction and lot-to-lot E_eff variation are unmeasured; verify cut length and residual bedding on a first-article coupon before cutting all 4 digits.",
        ],
        variants={},
    )

    for vname in ("ss045", "w035"):
        C.set_variant(vname)
        cand_id = "ss316_045_7x19" if vname == "ss045" else "w_035_7x19_unverified"
        cand = next(c for c in te["candidates"] if c["id"] == cand_id)
        EA_N = cand["EA_kN"] * 1e3
        # Conditioning proof load (35-38% of 145 N 316 SS MBL -> 55 N; for w035 unverified -> bench coupon first)
        proof_load_N = 55.0 if vname == "ss045" else None
        proof_note = (
            "Pre-cycle 50x to 55 N (~38% of 145 N 316 SS MBL) on proof fixture to remove bulk constructional bedding-in before final cut/swage; measure permanent elongation."
            if vname == "ss045"
            else "UNVERIFIED custom OEM wire: run T1 static pull to failure on n>=5 coupons first; set conditioning proof load <=35% measured assembly break load."
        )

        digits_sched = {}
        for d in C.FINGERS:
            ref0 = DA.exact_branch_state(d, (0.0, 0.0, 0.0, 0.0), 0.0, neutral_ref=None)
            wd0 = R.drum_wrap(d, "D")
            wp0 = R.drum_wrap(d, "P")
            # Geometric stop-face-to-stop-face length at neutral with slider at mid-stroke (1.60 mm)
            # Note: bay_path() in route.py places the D stop at slide = 1.60 mm (TENSION_STROKE/2).
            L_D_mid = C.DRUM_R * radians(wd0) + ref0["D"]["L_rail_no_drum"]
            L_P_nom = C.DRUM_R * radians(wp0) + ref0["P"]["L_rail_no_drum"]
            L_loop = L_D_mid + L_P_nom

            # Elastic stretch of each strand at nominal 25 N preload (after conditioning):
            e_D_25 = TARGET_PRELOAD_N * L_D_mid / EA_N
            e_P_25 = TARGET_PRELOAD_N * L_P_nom / EA_N
            e_loop_25 = e_D_25 + e_P_25

            # Residual post-conditioning bedding-in allowance (~0.10% of loop length after 50x proof cycling)
            res_bed_mm = 0.001 * L_loop

            # Place slider at x_install = 0.40 mm (near zero-stroke end) when installing unstressed strands,
            # so pulling to 25 N preload moves slider by +e_loop_25 to x_preloaded, leaving
            # (3.20 - x_preloaded) mm for residual bedding + cut tolerance!
            # Relative to mid-stroke (1.60 mm), slider at 0.40 mm makes D path shorter by (1.60 - 0.40) = 1.20 mm.
            # Wait: we want the unstressed cut length of D+P to be shorter by (1.60 - 0.40) = 1.20 mm?
            # Check direction: slider moves toward +X to TIGHTEN D (increases path length from 0.0 to 3.2 mm).
            # So at slide = 0.40 mm, the geometric D path is (L_D_mid - 1.20) mm.
            # When we tighten the screw to 25 N, the strands stretch by e_loop_25, so the slider moves to:
            #   slide_preloaded = 0.40 + e_loop_25
            # And after residual bedding (res_bed_mm) + worst-case +0.50 mm long-cut tolerance:
            #   slide_max = 0.40 + e_loop_25 + res_bed_mm + 2*CUT_TOL_PER_STRAND
            slide_install = 0.40
            L_D_cut_clear = L_D_mid - (SLIDER_STROKE / 2.0 - slide_install)   # clear wire between inner faces of stops
            L_P_cut_clear = L_P_nom                                            # P has fixed stops both ends
            slide_after_25N = slide_install + e_loop_25
            slide_worst_long = slide_after_25N + res_bed_mm + 2.0 * CUT_TOL_PER_STRAND
            slide_worst_short = slide_after_25N - 2.0 * CUT_TOL_PER_STRAND

            # Proof-fixture pin-to-pin gauge (measured between outer bearing faces of the two Ø1.3x2.6 stops):
            # L_outer_stop_to_stop = L_clear + 2 * STOP_L
            digits_sched[d] = dict(
                neutral_drum_wrap_deg=dict(D=round(wd0, 1), P=round(wp0, 1)),
                clear_between_stops_mm=dict(
                    D_cut_target=round(L_D_cut_clear, 2),
                    P_cut_target=round(L_P_cut_clear, 2),
                    tolerance_mm=CUT_TOL_PER_STRAND,
                ),
                proof_fixture_outer_stop_span_mm=dict(
                    D_span=round(L_D_cut_clear + 2.0 * STOP_L, 2),
                    P_span=round(L_P_cut_clear + 2.0 * STOP_L, 2),
                    stop_seat_bore_mm=C.STOP_BORE,
                    wire_slot_width_mm=round(2.0 * C.WIRE_SLOT_R, 2),
                ),
                elastic_stretch_at_25N_mm=dict(
                    D=round(e_D_25, 2),
                    P=round(e_P_25, 2),
                    loop_total=round(e_loop_25, 2),
                ),
                residual_post_proof_bedding_0p1pct_mm=round(res_bed_mm, 2),
                slider_position_budget_mm=dict(
                    install_unstressed=slide_install,
                    nominal_at_25N=round(slide_after_25N, 2),
                    worst_short_cut_at_25N=round(slide_worst_short, 2),
                    worst_long_cut_plus_bedding=round(slide_worst_long, 2),
                    stroke_limit=SLIDER_STROKE,
                    fits_3p2mm_stroke=(slide_worst_short >= 0.05) and (slide_worst_long <= SLIDER_STROKE - 0.05),
                ),
            )

        out["variants"][vname] = dict(
            wire_mm=C.WIRE,
            EA_kN=cand["EA_kN"],
            conditioning_proof_load_N=proof_load_N,
            conditioning_protocol=proof_note,
            digits=digits_sched,
        )

    C.set_variant(C.DEFAULT_VARIANT)
    return out


if __name__ == "__main__":
    sched = build_schedule()
    out_path = ROOT / "results" / "cut_swage_schedule.json"
    out_path.write_text(json.dumps(sched, indent=1))
    ss = sched["variants"]["ss045"]
    print("Cut/swage & proof-fixture schedule (ss045, 3.2 mm adjuster stroke, ±0.25 mm/strand tol, pre-conditioned):")
    print("Digit  | D clear (mm) | P clear (mm) | Fixture D/P outer (mm) | 25N stretch | Slider [short..nom..long] / 3.2mm")
    for d in C.FINGERS:
        r = ss["digits"][d]
        cl = r["clear_between_stops_mm"]
        fx = r["proof_fixture_outer_stop_span_mm"]
        sb = r["slider_position_budget_mm"]
        print(
            f"{d:6s} | {cl['D_cut_target']:12.2f} | {cl['P_cut_target']:12.2f} | "
            f"{fx['D_span']:6.2f} / {fx['P_span']:6.2f}        | "
            f"{r['elastic_stretch_at_25N_mm']['loop_total']:11.2f} | "
            f"[{sb['worst_short_cut_at_25N']:.2f} .. {sb['nominal_at_25N']:.2f} .. {sb['worst_long_cut_plus_bedding']:.2f}] fits={sb['fits_3p2mm_stroke']}"
        )
