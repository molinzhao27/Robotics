"""Offline verification for hands/hand20/electronics/flex_option/."""
import csv
import io
import json
import math
import sys
from pathlib import Path

import calc

ROOT = Path(__file__).resolve().parent


def check_artifacts():
    rows = calc.evaluate()
    assert (ROOT / "options.csv").read_text(encoding="utf8") == calc.csv_text(rows)
    svg = (ROOT / "coupon_1to1.svg").read_text(encoding="utf8")
    assert svg == calc.coupon_svg()
    assert 'width="110mm" height="56mm" viewBox="0 0 110 56"' in svg
    assert "NO GERBERS" in svg and "No motor pinout assumed" in svg
    return {r["option_id"]: r for r in rows}


def check_physics(by_id):
    # 1. Edgewise bend length difference and stiffness ratio on F1 (2.88 mm wide, 0.080 mm thick)
    dl_100 = calc.edgewise_delta_L_mm(2.88, 100.0)
    assert math.isclose(dl_100, 2.88 * math.radians(100.0), abs_tol=1e-6)
    assert dl_100 > 5.0  # > 5.0 mm edge-to-edge stretch required at 100 deg!
    assert (2.88 / 0.080) ** 2 > 1200.0  # edgewise EI > 1200x flatwise EI
    assert by_id["F1_inplane_YZ_1L"]["verdict"] == "infeasible_edgewise_bend"

    # 2. F2 (0.95 mm flatwise 1L) fits chase but is electrically infeasible (> 7 ohm/m, < 5% of 28 AWG area)
    f2 = by_id["F2_flatwise_1L_0p95mm"]
    assert f2["fits_1p35mm_chase"] == "yes"
    assert f2["r_20C_ohm_per_m"] > 7.0 and f2["area_vs_28awg"] < 0.05
    assert f2["verdict"] == "infeasible_trace_resistance"

    # 3. F3 (1.05 mm flatwise 2L) violates IPC-2223 2L dynamic radius (> 7.47 mm) and has off-neutral strain > 0.35%
    f3 = by_id["F3_flatwise_2L_1p05mm"]
    assert f3["fits_1p35mm_chase"] == "yes"
    assert f3["ipc2223_min_R_mm"] > calc.MCP_SPANS["middle_mcp"]["min_R_mm"]
    assert f3["strain_at_7p47mm_pct"] > 0.35
    assert f3["verdict"] == "violates_ipc2223_2L_radius"

    # 4. On Option C wire211 (middle_mcp R = 7.47 mm), F4 (18 um, h = 0.080 mm, IPC-2223 8.00 mm) now exceeds WORST_R_MM
    #    in addition to breaching the 1.35 mm chase; F4b (12 um, h = 0.074 mm, 7.40 mm) still clears 7.47 mm but breaches chase.
    f4 = by_id["F4_flatwise_1L_3p20mm_18um"]
    assert f4["ipc2223_min_R_mm"] > calc.WORST_R_MM
    assert f4["strain_at_7p47mm_pct"] > 0.12
    assert f4["fits_1p35mm_chase"] == "no"
    assert f4["verdict"] == "breaches_1p35mm_chase"
    # Verify 75 C hot factor (~1.21615) and exact I^2 R loss on middle_mcp
    assert math.isclose(f4["r_75C_ohm_per_m"] / f4["r_20C_ohm_per_m"], calc.HOT_FACTOR, rel_tol=2e-3)
    assert math.isclose(f4["loss_0p8A_75C_W"], 0.80**2 * f4["mid_mcp_loop_75C_ohm"], abs_tol=2e-4)

    # 5. F4b (12 um 1/3 oz RA Cu) clears IPC-2223 7.40 mm <= 7.47 mm with lower strain than F4 and 1.5x higher resistance
    f4b = by_id["F4b_flatwise_1L_3p20mm_12um"]
    assert f4b["ipc2223_min_R_mm"] <= calc.WORST_R_MM
    assert f4b["strain_at_7p47mm_pct"] < f4["strain_at_7p47mm_pct"]
    assert math.isclose(f4b["r_20C_ohm_per_m"] / f4["r_20C_ohm_per_m"], 1.5, rel_tol=2e-3)


def check_repo_alignment():
    # Cross-check against electronics/budget.py and slim/wiring/summary.json when present
    elec_dir = ROOT.parent
    if (elec_dir / "budget.py").exists():
        sys.path.insert(0, str(elec_dir))
        import budget
        assert math.isclose(calc.VOLTS, budget.VOLTS)
        assert math.isclose(calc.HOT_FACTOR, budget.HOT_FACTOR, abs_tol=1e-9)
        assert math.isclose(calc.AWG28_P28_OHM_M_20C, 0.238, abs_tol=1e-6)
    summary_path = elec_dir.parent / "slim" / "wiring" / "summary.json"
    if summary_path.exists():
        summary = json.loads(summary_path.read_text(encoding="utf8"))
        assert summary["stamp"] == calc.SLIM_SUMMARY_STAMP, f"summary stamp mismatch: {summary['stamp']}"
        for name, spec in calc.MCP_SPANS.items():
            assert math.isclose(summary["crossings"][name]["min_radius"], spec["min_R_mm"], abs_tol=1e-4)


if __name__ == "__main__":
    if not __debug__:
        raise SystemExit("Run without -O.")
    by_id = check_artifacts()
    check_physics(by_id)
    check_repo_alignment()
    print("flex_option artifacts, physics invariants, IPC-2223 bounds and Option C wire211 alignment checked")
