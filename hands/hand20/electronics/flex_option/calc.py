"""Dynamic FPC trade calculations & 1:1 bench coupon SVG for HAND20 Slim MCP-to-PIP spans.

Candidate study only (hands/hand20/electronics/flex_option/). Does not modify canonical
wiring or existing boards. No production Gerbers, no invented approvals.
"""
import argparse
import csv
import io
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parent

# Electrical constants aligned with hands/hand20/electronics/budget.py (24 V bus, UL 75 C cap).
VOLTS = 24.0
RHO_CU_20C_OHM_M = 1.724e-8  # Annealed copper 100% IACS at 20 C (ohm*m)
ALPHA_CU_PER_K = 0.00393
HOT_TEMP_C = 75.0
HOT_FACTOR = 1.0 + ALPHA_CU_PER_K * (HOT_TEMP_C - 20.0)  # 1.21615
AWG28_AREA_MM2 = 0.0810  # Nominal 28 AWG conductor area for comparison
AWG28_P28_OHM_M_20C = 0.238  # Fisk Percon 28 28 AWG max at 20 C

# Exact Slim R120 L8 Option C MCP-to-PIP geometry (summary.json stamp 0ba8aacb2a20a409, profile 065c7ac1, skeleton f73037e5, palm 661e74ac).
SLIM_SUMMARY_STAMP = "0ba8aacb2a20a409"
CHASE_WIDTH_MM = 1.350       # OUTER_X (-10.850) to physical cheek wall BONE_X (-9.500)
CHEEK_GAP_TARGET_MM = 0.400  # wire-qc92 target air gap to -9.500 cheek wall
MCP_SWING_DEG = 100.0        # -5 to +95 deg full travel (80 deg bench cap = 80 deg)
MCP_SPANS = {
    "index_mcp":  {"dy_mm": 46.064, "len_mid_mm": 49.06, "min_R_mm": 7.5723},
    "middle_mcp": {"dy_mm": 49.956, "len_mid_mm": 52.93, "min_R_mm": 7.4676},
    "ring_mcp":   {"dy_mm": 45.778, "len_mid_mm": 48.77, "min_R_mm": 7.5818},
    "little_mcp": {"dy_mm": 31.165, "len_mid_mm": 34.26, "min_R_mm": 7.7830},
}
WORST_LEN_M = MCP_SPANS["middle_mcp"]["len_mid_mm"] / 1000.0
WORST_R_MM = min(spec["min_R_mm"] for spec in MCP_SPANS.values())  # 7.4676 mm (middle_mcp)

# Candidate FPC options evaluated for the 4-conductor (SUPPLY, RETURN, LINE1, LINE2) MCP-to-PIP span.
# Commercial adhesiveless RA-Cu stackups (DuPont Pyralux AP / IPC-4204/11 class):
#   1L 18 um RA Cu: 25 um PI base + 18 um RA Cu + 12.5 um PI/15 um adh coverlay + ~9.5 um margin = 80 um (0.080 mm)
#   1L 12 um RA Cu: 25 um PI base + 12 um RA Cu + 12.5 um PI/15 um adh coverlay + ~9.5 um margin = 74 um (0.074 mm)
#   2L 18 um RA Cu: 25 um PI core + 2x18 um RA Cu + 2x(12.5 um PI + 15 um adh) = 116-120 um (0.120 mm)
OPTIONS = (
    # (id, plane, layers, width_mm, total_h_mm, cu_um, core_um, pwr_w_mm, sig_w_mm, ipc_mult, note)
    ("F1_inplane_YZ_1L", "YZ_edgewise", 1, 2.88, 0.080, 18.0, 25.0, 0.90, 0.15, 100,
     "In-plane YZ ribbon bends edgewise around +X; infeasible"),
    ("F2_flatwise_1L_0p95mm", "X_flatwise", 1, 0.95, 0.080, 18.0, 25.0, 0.135, 0.075, 100,
     "Fits 1.35mm chase w/ 0.40mm gap; traces far too narrow for 0.67-0.80A"),
    ("F3_flatwise_2L_1p05mm", "X_flatwise", 2, 1.05, 0.120, 18.0, 25.0, 0.45, 0.10, 125,
     "Fits 1.35mm chase (0.15mm/side); violates IPC-2223 2L dynamic R & I-beam strain"),
    ("F4_flatwise_1L_3p20mm_18um", "X_flatwise", 1, 3.20, 0.080, 18.0, 25.0, 1.00, 0.15, 100,
     "1L 18um RA Cu; breaches 1.35mm chase by 1.85mm, exceeds 7.47mm Option C middle_mcp IPC-2223 100x R, needs 90deg fold"),
    ("F4b_flatwise_1L_3p20mm_12um", "X_flatwise", 1, 3.20, 0.074, 12.0, 25.0, 1.00, 0.15, 100,
     "Thinner 1/3oz RA Cu (7.40mm <= 7.47mm middle_mcp, higher R); still breaches 1.35mm chase by 1.85mm"),
)


def trace_ohm_per_m(width_mm, cu_um, temp_c=20.0):
    """Single-conductor DC resistance (ohm/m) for annealed RA copper trace."""
    area_m2 = (width_mm * 1e-3) * (cu_um * 1e-6)
    factor = 1.0 + ALPHA_CU_PER_K * (temp_c - 20.0)
    return (RHO_CU_20C_OHM_M * factor) / area_m2


def copper_strain_pct(layers, cu_um, core_um, bend_R_mm):
    """Outer-fiber copper bending strain (%) at centerline radius bend_R_mm.

    Single-layer symmetric stack places copper on neutral plane: eps = (t_cu / 2) / R.
    Two-layer stack places copper outside core: eps = (t_core / 2 + t_cu) / R.
    """
    t_cu_mm = cu_um * 1e-3
    t_core_mm = core_um * 1e-3
    y_outer = (0.5 * t_cu_mm) if layers == 1 else (0.5 * t_core_mm + t_cu_mm)
    return 100.0 * y_outer / bend_R_mm


def edgewise_delta_L_mm(width_mm, swing_deg=MCP_SWING_DEG):
    """Required outer-to-inner edge length difference for in-plane edgewise bend."""
    return width_mm * math.radians(swing_deg)


def evaluate():
    """Return list of dicts for options.csv covering F1..F4b plus 28 AWG reference."""
    rows = []
    for oid, plane, layers, w_mm, h_mm, cu_um, core_um, pwr_w, sig_w, mult, note in OPTIONS:
        r20 = trace_ohm_per_m(pwr_w, cu_um, 20.0)
        r75 = trace_ohm_per_m(pwr_w, cu_um, HOT_TEMP_C)
        loop_r20 = 2.0 * WORST_LEN_M * r20
        loop_r75 = 2.0 * WORST_LEN_M * r75
        # Evaluate at 0.80 A/digit screen (four_light) and 0.67 A/digit (one_distal)
        drop_0p80_20 = 0.80 * loop_r20
        drop_0p80_75 = 0.80 * loop_r75
        loss_0p80_20 = (0.80**2) * loop_r20
        loss_0p80_75 = (0.80**2) * loop_r75
        ipc_min_R = mult * h_mm
        strain_worst = copper_strain_pct(layers, cu_um, core_um, WORST_R_MM)
        strain_little = copper_strain_pct(layers, cu_um, core_um, MCP_SPANS["little_mcp"]["min_R_mm"])
        area_mm2 = pwr_w * (cu_um * 1e-3)
        fits_chase = (plane == "X_flatwise" and w_mm <= CHASE_WIDTH_MM)
        clears_ipc_R = (plane == "X_flatwise" and ipc_min_R <= WORST_R_MM)
        if plane == "YZ_edgewise":
            verdict = "infeasible_edgewise_bend"
        elif not fits_chase:
            verdict = "breaches_1p35mm_chase"
        elif r20 > 3.0:
            verdict = "infeasible_trace_resistance"
        elif not clears_ipc_R:
            verdict = "violates_ipc2223_2L_radius"
        else:
            verdict = "candidate_needs_bench_test"
        rows.append({
            "option_id": oid,
            "plane": plane,
            "layers": layers,
            "ribbon_w_mm": round(w_mm, 3),
            "stack_h_mm": round(h_mm, 3),
            "cu_um": round(cu_um, 1),
            "pwr_trace_w_mm": round(pwr_w, 3),
            "sig_trace_w_mm": round(sig_w, 3),
            "pwr_area_mm2": round(area_mm2, 4),
            "area_vs_28awg": round(area_mm2 / AWG28_AREA_MM2, 3),
            "r_20C_ohm_per_m": round(r20, 3),
            "r_75C_ohm_per_m": round(r75, 3),
            "mid_mcp_loop_20C_ohm": round(loop_r20, 4),
            "mid_mcp_loop_75C_ohm": round(loop_r75, 4),
            "drop_0p8A_20C_V": round(drop_0p80_20, 4),
            "drop_0p8A_75C_V": round(drop_0p80_75, 4),
            "loss_0p8A_20C_W": round(loss_0p80_20, 4),
            "loss_0p8A_75C_W": round(loss_0p80_75, 4),
            "ipc2223_min_R_mm": round(ipc_min_R, 2),
            "strain_at_7p47mm_pct": round(strain_worst, 3),
            "strain_at_7p78mm_pct": round(strain_little, 3),
            "fits_1p35mm_chase": "yes" if fits_chase else "no",
            "verdict": verdict,
            "note": note,
        })
    # Append 28 AWG Percon 28 single-span baseline for direct comparison
    r20 = AWG28_P28_OHM_M_20C
    r75 = r20 * HOT_FACTOR
    loop20, loop75 = 2.0 * WORST_LEN_M * r20, 2.0 * WORST_LEN_M * r75
    rows.append({
        "option_id": "REF_28AWG_Percon28",
        "plane": "4_loose_wires",
        "layers": 1,
        "ribbon_w_mm": 0.63,
        "stack_h_mm": 0.63,
        "cu_um": 372.0,
        "pwr_trace_w_mm": 0.372,
        "sig_trace_w_mm": 0.372,
        "pwr_area_mm2": AWG28_AREA_MM2,
        "area_vs_28awg": 1.0,
        "r_20C_ohm_per_m": round(r20, 3),
        "r_75C_ohm_per_m": round(r75, 3),
        "mid_mcp_loop_20C_ohm": round(loop20, 4),
        "mid_mcp_loop_75C_ohm": round(loop75, 4),
        "drop_0p8A_20C_V": round(0.80 * loop20, 4),
        "drop_0p8A_75C_V": round(0.80 * loop75, 4),
        "loss_0p8A_20C_W": round((0.80**2) * loop20, 4),
        "loss_0p8A_75C_W": round((0.80**2) * loop75, 4),
        "ipc2223_min_R_mm": 0.0,
        "strain_at_7p47mm_pct": 0.0,
        "strain_at_7p78mm_pct": 0.0,
        "fits_1p35mm_chase": "bistable_stack",
        "verdict": "canonical_needs_keeper",
        "note": "Canonical 4 loose 0.63mm wires; X-stacks on forward curl (wire-qc92)",
    })
    return rows


def csv_text(rows):
    buf = io.StringIO()
    w = csv.DictWriter(buf, fieldnames=list(rows[0].keys()), lineterminator="\n")
    w.writeheader()
    w.writerows(rows)
    return buf.getvalue()


def coupon_svg():
    """True 1:1 mm-scaled SVG vector outline of the proposed Option F4 bench test coupon.

    Dimensions (mm):
      - Overall length: 82.0 mm (14.5 mm stiffened Kelvin test end x 2 + 53.0 mm middle_mcp dynamic span)
      - Dynamic flex neck: 53.0 mm long x 3.20 mm wide (1-layer 18 um RA Cu, h = 0.080 mm)
      - Tear-stop transition fillets: R 2.0 mm into 12.0 mm wide stiffened Kelvin pad tabs
      - Traces in 3.20 mm neck (Y offsets from centerline):
          SUPPLY: 1.00 mm wide at y = -0.875 mm
          LINE1:  0.15 mm wide at y = -0.150 mm
          LINE2:  0.15 mm wide at y = +0.150 mm
          RETURN: 1.00 mm wide at y = +0.875 mm
          (spaces = 0.15 mm; outer copper-to-edge margin = 0.225 mm per side)
      - 4-wire Kelvin test pads (1.27 mm pitch, force + sense pairs per conductor) on FR-4/PI stiffener
    """
    # Canvas 110 x 56 mm at exact 1:1 mm units (viewBox="0 0 110 56", width="110mm", height="56mm")
    ox, oy = 14.0, 26.0  # Left edge of coupon X=14..96 (82 mm), centerline Y=26
    # Outer coupon outline path (mm, clockwise from top-left of left tab)
    # Left tab: X=[14, 26.5], Y=[20, 32] (12 mm tall)
    # Left R2 fillet: X=[26.5, 28.5], smoothly entering neck Y=[24.4, 27.6] (3.20 mm tall)
    # Dynamic neck: X=[28.5, 81.5] (53.0 mm = middle_mcp free span), Y=[24.4, 27.6]
    # Right R2 fillet: X=[81.5, 83.5] into Right tab: X=[83.5, 96.0], Y=[20, 32]
    outline = (
        f"M {ox:.2f},{oy-6:.2f} "
        f"L {ox+12.5:.2f},{oy-6:.2f} "
        f"C {ox+14.0:.2f},{oy-6:.2f} {ox+13.5:.2f},{oy-1.6:.2f} {ox+14.5:.2f},{oy-1.6:.2f} "
        f"L {ox+67.5:.2f},{oy-1.6:.2f} "
        f"C {ox+68.5:.2f},{oy-1.6:.2f} {ox+68.0:.2f},{oy-6:.2f} {ox+69.5:.2f},{oy-6:.2f} "
        f"L {ox+82.0:.2f},{oy-6:.2f} "
        f"L {ox+82.0:.2f},{oy+6:.2f} "
        f"L {ox+69.5:.2f},{oy+6:.2f} "
        f"C {ox+68.0:.2f},{oy+6:.2f} {ox+68.5:.2f},{oy+1.6:.2f} {ox+67.5:.2f},{oy+1.6:.2f} "
        f"L {ox+14.5:.2f},{oy+1.6:.2f} "
        f"C {ox+13.5:.2f},{oy+1.6:.2f} {ox+14.0:.2f},{oy+6:.2f} {ox+12.5:.2f},{oy+6:.2f} "
        f"L {ox:.2f},{oy+6:.2f} Z"
    )
    # 4 copper traces along neck X=[28.5, 81.5]
    traces = [
        ("SUPPLY (1.00mm)", -0.875, 1.00, "#B5483A"),
        ("LINE1 (0.15mm)",  -0.150, 0.15, "#3E7F6B"),
        ("LINE2 (0.15mm)",  +0.150, 0.15, "#C9A54B"),
        ("RETURN (1.00mm)", +0.875, 1.00, "#2B2F31"),
    ]
    trace_svg = []
    for label, dy, tw, color in traces:
        y = oy + dy
        trace_svg.append(
            f'  <rect x="{ox+12.0:.2f}" y="{y - tw/2:.3f}" width="58.00" height="{tw:.3f}" '
            f'fill="{color}" fill-opacity="0.85"/>'
        )
    # Stiffener zones (0.20 mm PI or 0.40 mm FR-4 on both tabs, ending 1.5 mm BEFORE neck transition)
    stiff_svg = (
        f'  <rect x="{ox:.2f}" y="{oy-6:.2f}" width="11.00" height="12.00" '
        f'fill="#D9E2EC" fill-opacity="0.55" stroke="#486581" stroke-width="0.15" stroke-dasharray="0.8,0.6"/>\n'
        f'  <rect x="{ox+71.0:.2f}" y="{oy-6:.2f}" width="11.00" height="12.00" '
        f'fill="#D9E2EC" fill-opacity="0.55" stroke="#486581" stroke-width="0.15" stroke-dasharray="0.8,0.6"/>'
    )
    # 8 Kelvin pads per end (4 force outer + 4 sense inner)
    pad_svg = []
    for side_x in (ox + 2.0, ox + 76.0):
        for idx, py_off in enumerate((-3.81, -1.27, +1.27, +3.81)):
            for col_dx in (0.0, 2.4):
                pad_svg.append(
                    f'  <rect x="{side_x + col_dx:.2f}" y="{oy + py_off - 0.45:.2f}" width="1.60" height="0.90" '
                    f'rx="0.15" fill="#D4A017" stroke="#7A5C00" stroke-width="0.10"/>'
                )
    return f'''<?xml version="1.0" encoding="UTF-8"?>
<svg xmlns="http://www.w3.org/2000/svg" width="110mm" height="56mm" viewBox="0 0 110 56">
  <title>HAND20 Option F4 Dynamic Flex Bench Coupon (1:1 Scale, mm) - NOT FOR PRODUCTION</title>
  <rect x="0" y="0" width="110" height="56" fill="#FFFFFF"/>
  <!-- Title & Warning -->
  <text x="5" y="5.5" font-family="Helvetica,Arial,sans-serif" font-size="2.6" font-weight="bold" fill="#102A43">HAND20 MCP-to-PIP Dynamic Flex Bench Coupon (Option F4, 1:1 mm) — STUDY ONLY / NO GERBERS</text>
  <text x="5" y="9.0" font-family="Helvetica,Arial,sans-serif" font-size="1.9" fill="#486581">Stack: 1L adhesiveless 18 um (1/2 oz) RA Cu on 25 um PI + 12.5/15 um coverlay (h = 0.080 mm, IPC-2223 100x = 8.0 mm)</text>
  <!-- Stiffener zones -->
{stiff_svg}
  <!-- Coupon outline -->
  <path d="{outline}" fill="#FDF2E9" fill-opacity="0.45" stroke="#102A43" stroke-width="0.22"/>
  <!-- Copper conductors in dynamic zone -->
{chr(10).join(trace_svg)}
  <!-- 4-wire Kelvin Force/Sense pads on stiffened tabs -->
{chr(10).join(pad_svg)}
  <!-- Dimension callouts -->
  <line x1="{ox+14.5:.2f}" y1="15.5" x2="{ox+67.5:.2f}" y2="15.5" stroke="#102A43" stroke-width="0.15"/>
  <line x1="{ox+14.5:.2f}" y1="14.5" x2="{ox+14.5:.2f}" y2="24.2" stroke="#829AB1" stroke-width="0.10" stroke-dasharray="0.5,0.5"/>
  <line x1="{ox+67.5:.2f}" y1="14.5" x2="{ox+67.5:.2f}" y2="24.2" stroke="#829AB1" stroke-width="0.10" stroke-dasharray="0.5,0.5"/>
  <text x="55" y="14.8" text-anchor="middle" font-family="Helvetica,Arial,sans-serif" font-size="2.0" fill="#102A43">Dynamic flex zone = 53.0 mm (middle_mcp) x 3.20 mm wide</text>
  <line x1="{ox:.2f}" y1="37.0" x2="{ox+82.0:.2f}" y2="37.0" stroke="#102A43" stroke-width="0.15"/>
  <text x="55" y="39.5" text-anchor="middle" font-family="Helvetica,Arial,sans-serif" font-size="2.0" fill="#102A43">Overall coupon = 82.0 mm | Stiffener ends 1.5 mm before R2 tear-stop transition</text>
  <!-- RA Copper grain direction & bend axis -->
  <line x1="35" y1="43.5" x2="75" y2="43.5" stroke="#B5483A" stroke-width="0.25"/>
  <polygon points="75,43.5 73.2,42.8 73.2,44.2" fill="#B5483A"/>
  <text x="55" y="46.2" text-anchor="middle" font-family="Helvetica,Arial,sans-serif" font-size="1.8" fill="#B5483A">RA Cu rolling grain direction (parallel to length; bend axis perpendicular to length)</text>
  <!-- 10 mm 1:1 print calibration bar -->
  <rect x="5" y="49.5" width="10.00" height="1.50" fill="#102A43"/>
  <text x="16.5" y="51.0" font-family="Helvetica,Arial,sans-serif" font-size="1.8" fill="#102A43">10.00 mm calibration bar (verify 1:1 scale before cutting)</text>
  <text x="105" y="51.0" text-anchor="end" font-family="Helvetica,Arial,sans-serif" font-size="1.7" fill="#627D98">No motor pinout assumed; 4-wire Kelvin test only</text>
</svg>
'''


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--write", action="store_true")
    args = ap.parse_args()
    rows = evaluate()
    files = {
        "options.csv": csv_text(rows),
        "coupon_1to1.svg": coupon_svg(),
    }
    for name, content in files.items():
        p = ROOT / name
        if args.write:
            p.write_text(content, encoding="utf8")
        elif not p.exists() or p.read_text(encoding="utf8") != content:
            raise SystemExit(f"Missing or stale {name}. Run calc.py --write.")
    print(("Wrote" if args.write else "Checked"), ", ".join(files))


if __name__ == "__main__":
    main()
