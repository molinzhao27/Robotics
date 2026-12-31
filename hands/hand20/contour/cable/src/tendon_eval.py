"""Evidence-and-limits evaluation of credible in-envelope tendon candidates for Contour remote DIP loops.

No subjective ratings or scores are assigned. Every figure is derived directly from:
  - Contour geometry (params.py / a1_digit.py / route.py)
  - Primary manufacturer datasheets and peer-reviewed CBOS evidence summarized in
    docs/evidence/research/tendons.md (Carl Stahl Technocables, Strand Products,
    CMA/Cablecraft, Cortland Vectran, Summers 2010, Horigome & Endo 2018, Bridgwater 2012).
"""
from __future__ import annotations
import json
from math import pi, radians
from pathlib import Path
import params as C
import route as R

ROOT = Path(__file__).resolve().parents[1]

# Contour force envelope (N per active strand):
#   - Pretension: 25 N nominal per strand (sets backlash / slack margin).
#   - Motor-limited dynamic delta-T: MOTOR_LIMIT (0.277 N*m) / DRUM_R (9.5 mm) = 29.16 N.
#   - Operating peak at motor limit (assuming ideal tension split): T_op = PRETENSION + delta_T = 54.16 N.
#   - Worst-case asymmetric peak (full motor limit on one strand + pretension): 54.2 N;
#     at J1506 stall peak (0.90 N*m if firmware cap fails): 0.90 / 0.0095 = 94.7 N (+ pretension = 119.7 N).
#   - Joint torque cap reference from remote-distal.md: 58 N rated, 80 N motor-limited, 150 N peak.
T_PRE = C.PRETENSION
T_DYN_LIMIT = C.MOTOR_LIMIT / (C.DRUM_R * 1e-3)           # 29.16 N
T_RATED = T_PRE + T_DYN_LIMIT                              # 54.16 N (at 0.277 N*m DIP motor cap)
T_UNLIMITED_PEAK = T_PRE + 0.90 / (C.DRUM_R * 1e-3)        # 119.74 N (if 0.90 N*m firmware cap absent)

# Minimum bend radii in Contour cable envelope (mm):
#   - Moving / rolling:
#       little MCP wheel pitch R = 5.4 mm (smallest rolling wheel)
#       little PIP wheel pitch R = 7.7 mm; index/middle/ring MCP 8.9, PIP 8.3; DIP 7.2; palm drum 9.5
#   - Fixed / sliding under motion:
#       spread eyelet lip R = 5.3 mm (wire centreline radius = 5.3 + d/2)
#       MCP dorsal hold-down lip R = 5.3 mm (wire centreline radius = 5.3 + d/2)
#       little finger ear shoes: centreline R = 5.5 mm (shoe surface R = 5.5 - d/2)
#   - Static (slides only during tension adjustment, never cycles during finger motion):
#       fingertip side-access 90 deg guide post R = 4.0 mm
#       wheel S-crossover lateral radius ~4.0 mm (moves with wheel, no rolling bend)
BEND_FEATURES = [
    ("little_mcp_wheel_rolling", 5.4, "pitch_radius", "rolling"),
    ("mcp_dorsal_lip_sliding", C.LIP_R, "surface_radius", "sliding_small_bend"),
    ("spread_eyelet_lip_sliding", C.EYE_R, "surface_radius", "sliding_spread"),
    ("little_ear_shoe_sliding", C.SHOE_R, "pitch_radius", "sliding_reversing"),
    ("dip_anchor_wheel_rolling", C.TIP_R, "pitch_radius", "rolling"),
    ("index_mcp_wheel_rolling", 8.9, "pitch_radius", "rolling"),
    ("palm_drum_rolling", C.DRUM_R, "pitch_radius", "rolling"),
    ("tip_adjuster_guide_static", C.BAY["bend_r"], "pitch_radius", "static_adjust_only"),
]

# Credible in-envelope candidates plus explicit disqualifiers (solid W and 7x7 SS)
CANDIDATES = [
    dict(
        id="w_035_7x19_unverified",
        label="0.35 mm Stranded Tungsten 6x19-WSC (7x19) [UNVERIFIED TARGET]",
        d_mm=0.35,
        construction="7x19 (6x19-WSC) stranded",
        verified_sku=False,
        sku="NONE (custom OEM RFQ only: Fort Wayne Metals / Strand / Asahi Intecc / Carl Stahl Sava)",
        mbl_N=None,
        mbl_est_N=180.0,
        mbl_note="No public stock-SKU MBL or supplier CBOS fatigue curve; 180 N is unverified catalog range floor.",
        E_wire_GPa=405.0,
        E_eff_GPa=240.0,
        area_mm2=1.30 / 19.25,
        M_mult=15.0,
        Dd_pref=24.0,
        Dd_abs=18.0,
        groove_r_req_mm=0.185,
        lane_gap_mm=C.PITCH - 0.35,
        termination="Custom laser-sealed micro-hypotube / factory swage; cut ends birdcage immediately (cannot torch-fuse).",
        creep="Negligible (W-K doped ASTM F288 Type 1A).",
        key_limits=[
            "UNVERIFIED: zero public stock SKU MBL or CBOS fatigue curve at 0.35 mm.",
            "DO NOT substitute solid 0.35 mm tungsten wire (sigma_b ~13,370 MPa -> immediate brittle fracture).",
            "Custom OEM MOQ/lead-time; must pass bench static pull (T1) and reversing CBOS+R5.5 shoe test (T2) before freeze.",
        ],
    ),
    dict(
        id="w_035_solid_disqualified",
        label="0.35 mm Solid Tungsten Filament Wire [DISQUALIFIED — NOT INTERCHANGEABLE]",
        d_mm=0.35,
        construction="Solid monofilament",
        verified_sku=True,
        sku="Generic W filament/EDM wire (DO NOT USE)",
        mbl_N=None,
        mbl_est_N=280.0,
        mbl_note="High static UTS (~3000-4500 MPa) is irrelevant because first wrap over R=5.3-5.4 mm fractures the wire.",
        E_wire_GPa=405.0,
        E_eff_GPa=405.0,
        area_mm2=pi * (0.35 / 2) ** 2,
        M_mult=1.0,
        Dd_pref=None,
        Dd_abs=None,
        groove_r_req_mm=0.185,
        lane_gap_mm=C.PITCH - 0.35,
        termination="Not applicable — fails in bending on first wrap.",
        creep="Negligible.",
        key_limits=[
            "DISQUALIFIED: outer-fiber bending stress sigma_b = E*(d/D_pitch) = 13,125 MPa on R=5.4 mm (~3x UTS) -> immediate brittle fracture.",
            "Never treat solid tungsten wire as interchangeable with stranded tungsten cable.",
        ],
    ),
    dict(
        id="ss316_045_7x19",
        label="0.45 mm 316 Stainless Steel 6x19-WSC (7x19) [VERIFIED STOCK SKU]",
        d_mm=0.45,
        construction="7x19 (6x19-WSC) bare RRL",
        verified_sku=True,
        sku="Carl Stahl SE000022 (145 N) / Strand CB-0018-719-CS (146.8 N)",
        mbl_N=145.0,
        mbl_est_N=145.0,
        mbl_note="Independently cross-checked within 1.2% across two suppliers (Carl Stahl 145 N, Strand 146.8 N).",
        E_wire_GPa=193.0,
        E_eff_GPa=90.0,
        area_mm2=0.81 / 7.93,
        M_mult=15.0,
        Dd_pref=24.0,
        Dd_abs=18.0,
        groove_r_req_mm=0.240,
        lane_gap_mm=C.PITCH - 0.45,
        termination="Factory-swaged SS ball stop Ø1.5 (Carl Stahl KU000016) or brass stop Ø2.5x4.0 (NI000001); bare wire fits 0.60 mm lane pitch with 0.15 mm gap.",
        creep="Negligible after constructional bedding-in.",
        key_limits=[
            "Strength limit: 20% WLL = 29.0 N. At 54.2 N rated Contour load, runs at 37.4% MBL (2.68:1 SF) — below 5:1 dynamic WLL; requires firmware torque cap <=0.277 N*m (unlimited 0.90 N*m stall = 82.6% MBL, unsafe).",
            "Bending limit: D_root/d = 23.0 on little MCP (R=5.4) and 23.6 on R=5.3 lip/eyelet — passes 18:1 CMA absolute min, sits just below 24-25:1 preferred min; lubrication required for cycle life (Summers 2010: >13x gain).",
            "Envelope impact: requires GROOVE_R = 0.24 mm (vs 0.185 mm for 0.35 wire), leaving 0.12 mm groove-to-groove rib on 0.60 mm lane pitch and 0.15 mm bare wire gap; PA12-coated (0.61 mm OD) does NOT fit 0.60 mm lane pitch.",
        ],
    ),
    dict(
        id="ss304_0457_7x19",
        label="0.457 mm (0.018\") 304 Stainless Steel 7x19 [VERIFIED STOCK SKU]",
        d_mm=0.457,
        construction="7x19 bare RRL",
        verified_sku=True,
        sku="Strand Products CB-0018-719-CS (304 SS, 37 lbf = 164.6 N)",
        mbl_N=164.6,
        mbl_est_N=164.6,
        mbl_note="304 SS gives +13.5% MBL over 316 SS at same nominal 0.018\" size.",
        E_wire_GPa=193.0,
        E_eff_GPa=90.0,
        area_mm2=0.81 / 7.93,
        M_mult=15.0,
        Dd_pref=24.0,
        Dd_abs=18.0,
        groove_r_req_mm=0.245,
        lane_gap_mm=C.PITCH - 0.457,
        termination="Same factory micro-swage options as 0.45 mm 316 SS; verify 304 vs 316 on purchase order.",
        creep="Negligible after constructional bedding-in.",
        key_limits=[
            "Strength limit: 20% WLL = 32.9 N. At 54.2 N rated Contour load, runs at 32.9% MBL (3.04:1 SF); still requires strict firmware torque cap.",
            "Bending limit: D_root/d = 22.6 on little MCP (R=5.4) — above 18:1 absolute min, slightly below 24-25:1 preferred min; requires cable lubrication.",
            "Envelope impact: requires GROOVE_R = 0.245 mm; 0.143 mm bare wire gap between 0.60 mm lanes; uncoated only.",
        ],
    ),
    dict(
        id="vectran_0419_12str",
        label="0.419 mm (0.0165\") Cortland Vectran 12-Strand Braid [VERIFIED STOCK SKU]",
        d_mm=0.419,
        construction="12-strand hollow LCP braid, clear PU coated",
        verified_sku=True,
        sku="Cortland Vectran 12-Strand 0.0165\" (50 lbf spliced / 56 lbf ISO)",
        mbl_N=222.0,
        mbl_est_N=222.0,
        mbl_note="Published 222 N spliced / 249 N unspliced MBL; zero fiber creep (Cortland datasheet).",
        E_wire_GPa=75.0,
        E_eff_GPa=75.0,
        area_mm2=0.098,
        M_mult=None,
        Dd_pref=None,
        Dd_abs=None,
        groove_r_req_mm=0.225,
        lane_gap_mm=C.PITCH - 0.419,
        termination="INCOMPATIBLE with bare metal swage crimp (slips under cyclic load, Summers 2010); 15-25 mm buried splice too long for fingertip/drum — requires redesigned capstan wrap (>=2-3 turns) + pinch clamp.",
        creep="Zero fiber creep (LCP); significant initial constructional bedding-in stretch requires pre-cycling.",
        key_limits=[
            "Strength: highest verified MBL in envelope (222 N spliced, 20% WLL = 44.4 N; 54.2 N rated = 24.4% MBL, 4.1:1 SF).",
            "Abrasion & thermal limits: bare Vectran degrades from frictional wear over fixed sliding guides (little R5.5 shoe, R5.3 lip/eyelet) unless lubricated/PTFE-protected (Horigome 2018, Bridgwater 2012); internal heating above 149 C limits continuous high-speed cycling (intermittent hand grasps cool).",
            "Termination & geometry limit: cannot drop into current Ø1.3x2.6 swaged-stop pockets without capstan redesign; braid flattening under load can widen OD >15% toward the 0.181 mm lane gap (must verify under T5).",
            "Stiffness limit: EA ~7.35 kN (~2.2x more compliant than 0.35 W, ~1.25x more compliant than 0.45 SS).",
        ],
    ),
    dict(
        id="ss316_045_7x7_disqualified",
        label="0.45 mm 316 Stainless Steel 6x7-WSC (7x7) [DISQUALIFIED D:d]",
        d_mm=0.45,
        construction="7x7 (6x7-WSC) bare RRL",
        verified_sku=True,
        sku="Carl Stahl SE000005 (151 N) / Strand CB-0018-707-CS (151.2 N)",
        mbl_N=151.0,
        mbl_est_N=151.0,
        mbl_note="Verified MBL 151 N, but 7x7 construction violates minimum D:d on little MCP and R5.3 guides.",
        E_wire_GPa=193.0,
        E_eff_GPa=90.0,
        area_mm2=0.096,
        M_mult=9.0,
        Dd_pref=42.0,
        Dd_abs=30.0,
        groove_r_req_mm=0.240,
        lane_gap_mm=C.PITCH - 0.45,
        termination="Same as 0.45 mm 7x19.",
        creep="Negligible.",
        key_limits=[
            "DISQUALIFIED on R=5.3-5.4 mm: D_root/d = 23.0 violates 30:1 absolute min (42:1 preferred) for 7x7 wire rope.",
        ],
    ),
]


def evaluate() -> dict:
    # Average strand length across digits (eyelet to fingertip + palm run) for compliance estimate
    lengths = {}
    for d in C.FINGERS:
        pts_d = R.world(d, (0, 0, 0, 0), "D")
        import numpy as np
        lengths[d] = round(float(np.linalg.norm(np.diff(pts_d, axis=0), axis=1).sum()), 1)
    L_ref = lengths["middle"]  # longest finger = worst-case axial compliance

    rows = []
    for c in CANDIDATES:
        d = c["d_mm"]
        mbl = c["mbl_N"]
        mbl_calc = mbl if mbl is not None else c["mbl_est_N"]
        ea_N = c["area_mm2"] * c["E_eff_GPa"] * 1e3  # N

        # Compute D_root/d and outer-fiber bending stress sigma_b at every bend feature
        bends = {}
        worst_dd = 1e9
        worst_sigma_b = 0.0
        for fname, r_nom, r_kind, mode in BEND_FEATURES:
            if r_kind == "pitch_radius":
                d_pitch = 2.0 * r_nom
                d_root = d_pitch - d
            else:
                d_root = 2.0 * r_nom
                d_pitch = d_root + d
            dd_root = d_root / d
            sigma_b = None
            if c["M_mult"] is not None:
                d_w = d / c["M_mult"]
                sigma_b = round(c["E_wire_GPa"] * 1e3 * (d_w / d_pitch), 1)
            bends[fname] = dict(
                mode=mode,
                D_root_mm=round(d_root, 3),
                D_root_over_d=round(dd_root, 2),
                sigma_b_MPa=sigma_b,
            )
            if mode != "static_adjust_only":
                worst_dd = min(worst_dd, dd_root)
                if sigma_b is not None:
                    worst_sigma_b = max(worst_sigma_b, sigma_b)

        # Axial stretch & DIP angular compliance per 10 N load on longest finger (middle)
        stretch_10N_mm = 10.0 * L_ref / ea_N
        dip_deg_per_10N = (stretch_10N_mm / C.TIP_R) * (180.0 / pi)

        # Bending compliance flags (factual checks against supplier D:d rules, NOT ratings)
        dd_vs_abs = None if c["Dd_abs"] is None else (worst_dd >= c["Dd_abs"])
        dd_vs_pref = None if c["Dd_pref"] is None else (worst_dd >= c["Dd_pref"])

        rows.append(dict(
            id=c["id"],
            label=c["label"],
            verified_sku=c["verified_sku"],
            sku=c["sku"],
            d_mm=d,
            construction=c["construction"],
            mbl_verified_N=mbl,
            mbl_est_N=c["mbl_est_N"],
            mbl_note=c["mbl_note"],
            wll_20pct_N=round(0.20 * mbl, 1) if mbl is not None else None,
            pct_mbl_at_rated_54N=round(100.0 * T_RATED / mbl_calc, 1) if mbl_calc else None,
            sf_at_rated_54N=round(mbl_calc / T_RATED, 2) if mbl_calc else None,
            pct_mbl_at_stall_120N=round(100.0 * T_UNLIMITED_PEAK / mbl_calc, 1) if mbl_calc else None,
            worst_moving_D_root_over_d=round(worst_dd, 2),
            supplier_Dd_min_abs=c["Dd_abs"],
            supplier_Dd_min_pref=c["Dd_pref"],
            passes_supplier_Dd_abs=dd_vs_abs,
            passes_supplier_Dd_pref=dd_vs_pref,
            worst_moving_sigma_b_MPa=round(worst_sigma_b, 1) if worst_sigma_b else None,
            EA_kN=round(ea_N / 1e3, 2),
            middle_L_mm=L_ref,
            dip_compliance_deg_per_10N=round(dip_deg_per_10N, 2),
            groove_r_req_mm=c["groove_r_req_mm"],
            lane_gap_at_060_pitch_mm=round(c["lane_gap_mm"], 3),
            termination=c["termination"],
            creep=c["creep"],
            key_limits=c["key_limits"],
            bends=bends,
        ))

    return dict(
        forces_N=dict(
            pretension=T_PRE,
            motor_limit_delta_T=round(T_DYN_LIMIT, 2),
            rated_active_strand=round(T_RATED, 2),
            unlimited_stall_peak=round(T_UNLIMITED_PEAK, 2),
            motor_limit_Nm=C.MOTOR_LIMIT,
            drum_radius_mm=C.DRUM_R,
        ),
        strand_lengths_mm=lengths,
        candidates=rows,
    )


if __name__ == "__main__":
    res = evaluate()
    out_path = ROOT / "results" / "tendon_eval.json"
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(json.dumps(res, indent=1))
    print(f"Forces (N): {res['forces_N']}")
    for r in res["candidates"]:
        mbl_s = f"{r['mbl_verified_N']} N (verified)" if r["mbl_verified_N"] else f"UNVERIFIED (est {r['mbl_est_N']} N)"
        print(
            f"- {r['id']}: MBL={mbl_s}, %MBL@54.2N={r['pct_mbl_at_rated_54N']}%, "
            f"min D_root/d={r['worst_moving_D_root_over_d']} (abs>={r['supplier_Dd_min_abs']} -> {r['passes_supplier_Dd_abs']}), "
            f"sigma_b={r['worst_moving_sigma_b_MPa']} MPa, EA={r['EA_kN']} kN, "
            f"DIP_comp={r['dip_compliance_deg_per_10N']} deg/10N"
        )
