"""Differential indicator calculator, repeatability check, and uncertainty gate for J1506 play.

Usage:
    python calculator.py --csv measurements.csv
    python calculator.py --csv measurements.csv --screen-low 0.05 --screen-high 0.09 --json

Separates output-to-case relative tilt and axial free play from common-mode
case/fixture flex using simultaneous output-bar and stator-reference-bar
indicator readings. Rejects inconclusive results when repeatability has not
been established on the rigid calibration dummy or when expanded uncertainty
(k = 2) overlaps the 0.05 to 0.09 deg screening band.

Screening metrology only; does not certify the actuator or assign load limits.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import statistics
from dataclasses import dataclass
from pathlib import Path

DEFAULT_SCREEN_LOW_DEG = 0.05
DEFAULT_SCREEN_HIGH_DEG = 0.09
MIN_REPEATS = 5
K_COVERAGE = 2.0
TILT_PLANES = {"tilt_y": 0., "tilt_z": 90.}


@dataclass(frozen=True)
class Row:
    stage: str          # "rigid_dummy" or "j1506"
    mode: str           # "tilt_y", "tilt_z", or "axial"
    trial_id: int
    plane_deg: float
    lever_arm_mm: float
    lever_arm_u_mm: float
    ind_res_mm: float
    ind_mpe_mm: float
    out_pos_mm: float
    case_pos_mm: float
    out_neg_mm: float
    case_neg_mm: float
    touch_note: str = ""

    def validate(self) -> None:
        if type(self.trial_id) is not int or self.trial_id < 1:
            raise ValueError("trial_id must be a positive integer")
        values = (self.plane_deg, self.lever_arm_mm, self.lever_arm_u_mm,
                  self.ind_res_mm, self.ind_mpe_mm, self.out_pos_mm,
                  self.case_pos_mm, self.out_neg_mm, self.case_neg_mm)
        if not all(math.isfinite(v) for v in values):
            raise ValueError("Measurement readings and uncertainties must be finite")
        if self.stage not in ("rigid_dummy", "j1506"):
            raise ValueError(f"Invalid stage '{self.stage}'; expected 'rigid_dummy' or 'j1506'")
        if self.mode != "axial" and self.mode not in TILT_PLANES:
            raise ValueError(f"Invalid mode '{self.mode}'; expected 'tilt_y', 'tilt_z', or 'axial'")
        if self.mode == "axial":
            if self.lever_arm_mm < 0.0:
                raise ValueError("lever_arm_mm must be >= 0 for axial mode")
        else:
            if self.plane_deg != TILT_PLANES[self.mode]:
                raise ValueError(f"{self.mode} requires plane_deg={TILT_PLANES[self.mode]:g} "
                                 f"for both dummy and sample, got {self.plane_deg}")
            if self.lever_arm_mm <= 0.0:
                raise ValueError(f"lever_arm_mm must be > 0 for {self.mode}, got {self.lever_arm_mm}")
        if self.lever_arm_u_mm < 0.0 or self.ind_res_mm <= 0.0 or self.ind_mpe_mm < 0.0:
            raise ValueError("Uncertainties must be non-negative and ind_res_mm > 0")


def _validate_rows(rows: list[Row]) -> None:
    """Validate every record and require independent trial IDs per stage and mode."""
    seen = set()
    for row in rows:
        row.validate()
        key = (row.stage, row.mode, row.trial_id)
        if key in seen:
            raise ValueError(f"Duplicate trial ID for stage/mode: {key}")
        seen.add(key)


def _validate_mode_rows(mode: str, dummy_rows: list[Row], sample_rows: list[Row]) -> None:
    _validate_rows(dummy_rows + sample_rows)
    if any(r.stage != "rigid_dummy" or r.mode != mode for r in dummy_rows):
        raise ValueError("Rigid dummy rows must match the requested mode")
    if any(r.stage != "j1506" or r.mode != mode for r in sample_rows):
        raise ValueError("Sample rows must match the requested mode")


def _validate_screen(low: float, high: float) -> None:
    if not (math.isfinite(low) and math.isfinite(high) and 0.0 < low <= high):
        raise ValueError("Require finite 0 < screen_low_deg <= screen_high_deg")


def row_deltas(r: Row) -> dict[str, float]:
    """Compute common-mode case motion and differential output-relative-to-case motion."""
    r.validate()
    d_out = r.out_pos_mm - r.out_neg_mm
    d_case = r.case_pos_mm - r.case_neg_mm
    d_rel = (r.out_pos_mm - r.case_pos_mm) - (r.out_neg_mm - r.case_neg_mm)
    res = {
        "d_out_mm": d_out,
        "d_case_mm": d_case,
        "d_rel_mm": d_rel,
    }
    if r.mode != "axial":
        res["case_tilt_deg"] = math.degrees(math.atan2(d_case, r.lever_arm_mm))
        res["rel_tilt_deg"] = math.degrees(math.atan2(d_rel, r.lever_arm_mm))
        res["rel_tilt_arcmin"] = res["rel_tilt_deg"] * 60.0
    return res


def _inst_u_mm(rows: list[Row]) -> float:
    """Combined Type B indicator uncertainty (mm) for a 4-reading differential reversal."""
    res_max = max(r.ind_res_mm for r in rows)
    mpe_max = max(r.ind_mpe_mm for r in rows)
    # Four readings -> sqrt(4) * res / (2*sqrt(3)) = res / sqrt(3)
    u_res = res_max / math.sqrt(3.0)
    # Two independent indicators -> sqrt(2) * mpe / sqrt(3)
    u_mpe = math.sqrt(2.0) * mpe_max / math.sqrt(3.0)
    return math.hypot(u_res, u_mpe)


def _mean_and_sd(vals: list[float]) -> tuple[float, float]:
    mean = statistics.fmean(vals)
    sd = statistics.stdev(vals) if len(vals) >= 2 else 0.0
    return mean, sd


def analyze_tilt_mode(
    mode: str,
    dummy_rows: list[Row],
    sample_rows: list[Row],
    screen_low_deg: float = DEFAULT_SCREEN_LOW_DEG,
    screen_high_deg: float = DEFAULT_SCREEN_HIGH_DEG,
) -> dict:
    """Evaluate one tilt mode (tilt_y or tilt_z) with mandatory rigid_dummy qualification."""
    if mode not in TILT_PLANES:
        raise ValueError("Invalid tilt mode")
    _validate_mode_rows(mode, dummy_rows, sample_rows)
    _validate_screen(screen_low_deg, screen_high_deg)

    out: dict = {
        "mode": mode,
        "units": "deg (peak-to-peak differential output relative to stator case)",
        "screen_band_deg": [screen_low_deg, screen_high_deg],
        "dummy_n": len(dummy_rows),
        "sample_n": len(sample_rows),
    }

    if len(dummy_rows) < MIN_REPEATS:
        out["dummy_qualified"] = False
        out["verdict"] = "inconclusive_unqualified_setup"
        out["reason"] = (
            f"Need >= {MIN_REPEATS} rigid_dummy repeats before interpreting {mode}; "
            f"found {len(dummy_rows)}."
        )
        return out

    d_calc = [row_deltas(r) for r in dummy_rows]
    d_thetas = [c["rel_tilt_deg"] for c in d_calc]
    d_mean, d_sd = _mean_and_sd(d_thetas)
    d_case_mean, _ = _mean_and_sd([abs(c["case_tilt_deg"]) for c in d_calc])
    R_dummy = statistics.fmean(r.lever_arm_mm for r in dummy_rows)
    u_inst_dummy_deg = math.degrees(_inst_u_mm(dummy_rows) / R_dummy)
    # Minimum resolvable angle (k=2) from rigid_dummy repeatability, residual bias, and instrument
    u_setup_deg = math.sqrt(d_sd ** 2 + (d_mean / math.sqrt(3.0)) ** 2 + u_inst_dummy_deg ** 2)
    mra_deg = K_COVERAGE * u_setup_deg
    dummy_can_resolve_low = mra_deg < screen_low_deg

    out["rigid_dummy"] = {
        "mean_rel_tilt_deg": round(d_mean, 5),
        "repeatability_sd_deg": round(d_sd, 5),
        "mean_case_flex_deg": round(d_case_mean, 5),
        "instrument_u_deg": round(u_inst_dummy_deg, 5),
        "min_resolvable_angle_deg_k2": round(mra_deg, 5),
        "resolves_screen_low": dummy_can_resolve_low,
    }
    out["dummy_qualified"] = dummy_can_resolve_low

    if len(sample_rows) < MIN_REPEATS:
        out["verdict"] = "inconclusive_insufficient_sample_repeats"
        out["reason"] = (
            f"Need >= {MIN_REPEATS} j1506 repeats for {mode}; found {len(sample_rows)}."
        )
        return out

    s_calc = [row_deltas(r) for r in sample_rows]
    s_thetas = [c["rel_tilt_deg"] for c in s_calc]
    s_mean, s_sd = _mean_and_sd(s_thetas)
    s_abs_mean = abs(s_mean)
    s_case_mean, _ = _mean_and_sd([abs(c["case_tilt_deg"]) for c in s_calc])
    R_sample = statistics.fmean(r.lever_arm_mm for r in sample_rows)
    u_R_max = max(r.lever_arm_u_mm for r in sample_rows)
    u_inst_sample_deg = math.degrees(_inst_u_mm(sample_rows) / R_sample)
    u_lever_deg = s_abs_mean * (u_R_max / math.sqrt(3.0)) / R_sample

    # Combined standard uncertainty (GUM)
    u_c_deg = math.sqrt(
        d_sd ** 2
        + (d_mean / math.sqrt(3.0)) ** 2
        + (s_sd ** 2) / len(sample_rows)
        + u_inst_sample_deg ** 2
        + u_lever_deg ** 2
    )
    U_deg = K_COVERAGE * u_c_deg
    lo_deg = max(0.0, s_abs_mean - U_deg)
    hi_deg = s_abs_mean + U_deg

    if hi_deg < screen_low_deg and dummy_can_resolve_low:
        verdict = "within_screen"
        reason = (
            f"Upper bound {hi_deg:.4f} deg < {screen_low_deg:.4f} deg and "
            f"rigid_dummy MRA {mra_deg:.4f} deg resolves the screen."
        )
    elif lo_deg > screen_high_deg and dummy_can_resolve_low:
        verdict = "exceeds_screen"
        reason = (
            f"Lower bound {lo_deg:.4f} deg > {screen_high_deg:.4f} deg; "
            f"relative play exceeds the sensitive-pose screen."
        )
    else:
        verdict = "inconclusive"
        reason = (
            f"95% interval [{lo_deg:.4f}, {hi_deg:.4f}] deg overlaps "
            f"[{screen_low_deg:.4f}, {screen_high_deg:.4f}] deg or setup MRA "
            f"({mra_deg:.4f} deg) cannot resolve {screen_low_deg:.4f} deg."
        )

    out["j1506"] = {
        "mean_rel_tilt_pp_deg": round(s_abs_mean, 5),
        "mean_rel_tilt_half_deg": round(s_abs_mean / 2.0, 5),
        "mean_rel_tilt_pp_arcmin": round(s_abs_mean * 60.0, 3),
        "repeatability_sd_deg": round(s_sd, 5),
        "mean_case_flex_deg": round(s_case_mean, 5),
        "expanded_u_deg_k2": round(U_deg, 5),
        "ci95_deg": [round(lo_deg, 5), round(hi_deg, 5)],
    }
    out["verdict"] = verdict
    out["reason"] = reason
    return out


def analyze_axial_mode(dummy_rows: list[Row], sample_rows: list[Row]) -> dict:
    """Evaluate axial free play (mm) separated from stator case axial shift."""
    _validate_mode_rows("axial", dummy_rows, sample_rows)
    out: dict = {
        "mode": "axial",
        "units": "mm (peak-to-peak differential axial play relative to stator case)",
        "dummy_n": len(dummy_rows),
        "sample_n": len(sample_rows),
    }
    if len(dummy_rows) < MIN_REPEATS:
        out["dummy_qualified"] = False
        out["verdict"] = "inconclusive_unqualified_setup"
        out["reason"] = f"Need >= {MIN_REPEATS} rigid_dummy axial repeats; found {len(dummy_rows)}."
        return out

    d_calc = [row_deltas(r) for r in dummy_rows]
    d_mean, d_sd = _mean_and_sd([c["d_rel_mm"] for c in d_calc])
    u_inst_d = _inst_u_mm(dummy_rows)
    mra_mm = K_COVERAGE * math.sqrt(d_sd ** 2 + (d_mean / math.sqrt(3.0)) ** 2 + u_inst_d ** 2)
    out["rigid_dummy"] = {
        "mean_rel_axial_mm": round(d_mean, 5),
        "repeatability_sd_mm": round(d_sd, 5),
        "min_resolvable_mm_k2": round(mra_mm, 5),
    }
    out["dummy_qualified"] = True

    if len(sample_rows) < MIN_REPEATS:
        out["verdict"] = "inconclusive_insufficient_sample_repeats"
        out["reason"] = f"Need >= {MIN_REPEATS} j1506 axial repeats; found {len(sample_rows)}."
        return out

    s_calc = [row_deltas(r) for r in sample_rows]
    s_mean, s_sd = _mean_and_sd([c["d_rel_mm"] for c in s_calc])
    s_case_mean, _ = _mean_and_sd([abs(c["d_case_mm"]) for c in s_calc])
    u_inst_s = _inst_u_mm(sample_rows)
    U_mm = K_COVERAGE * math.sqrt(
        d_sd ** 2 + (d_mean / math.sqrt(3.0)) ** 2 + (s_sd ** 2) / len(sample_rows) + u_inst_s ** 2
    )
    out["j1506"] = {
        "mean_rel_axial_pp_mm": round(abs(s_mean), 5),
        "repeatability_sd_mm": round(s_sd, 5),
        "mean_case_shift_mm": round(s_case_mean, 5),
        "expanded_u_mm_k2": round(U_mm, 5),
        "ci95_mm": [round(max(0.0, abs(s_mean) - U_mm), 5), round(abs(s_mean) + U_mm, 5)],
    }
    out["verdict"] = "reported_with_uncertainty"
    out["reason"] = "Axial play reported with k=2 expanded uncertainty; no published OEM axial play limit."
    return out


def load_csv(path: Path) -> list[Row]:
    rows: list[Row] = []
    with path.open(newline="", encoding="utf-8") as fh:
        # Skip comment lines starting with '#'
        lines = [ln for ln in fh if ln.strip() and not ln.lstrip().startswith("#")]
    if len(lines) <= 1:
        return rows
    reader = csv.DictReader(lines)
    for raw in reader:
        # Skip blank template rows
        if not raw.get("stage", "").strip():
            continue
        r = Row(
            stage=raw["stage"].strip(),
            mode=raw["mode"].strip(),
            trial_id=int(raw["trial_id"]),
            plane_deg=float(raw["plane_deg"]),
            lever_arm_mm=float(raw["lever_arm_mm"]),
            lever_arm_u_mm=float(raw["lever_arm_u_mm"]),
            ind_res_mm=float(raw["ind_res_mm"]),
            ind_mpe_mm=float(raw["ind_mpe_mm"]),
            out_pos_mm=float(raw["out_pos_mm"]),
            case_pos_mm=float(raw["case_pos_mm"]),
            out_neg_mm=float(raw["out_neg_mm"]),
            case_neg_mm=float(raw["case_neg_mm"]),
            touch_note=raw.get("touch_note", "").strip(),
        )
        r.validate()
        rows.append(r)
    return rows


def analyze_rows(
    rows: list[Row],
    screen_low_deg: float = DEFAULT_SCREEN_LOW_DEG,
    screen_high_deg: float = DEFAULT_SCREEN_HIGH_DEG,
) -> dict:
    _validate_rows(rows)
    _validate_screen(screen_low_deg, screen_high_deg)
    results = {}
    for mode in TILT_PLANES:
        d = [r for r in rows if r.stage == "rigid_dummy" and r.mode == mode]
        s = [r for r in rows if r.stage == "j1506" and r.mode == mode]
        if d or s:
            results[mode] = analyze_tilt_mode(mode, d, s, screen_low_deg, screen_high_deg)
    d_ax = [r for r in rows if r.stage == "rigid_dummy" and r.mode == "axial"]
    s_ax = [r for r in rows if r.stage == "j1506" and r.mode == "axial"]
    if d_ax or s_ax:
        results["axial"] = analyze_axial_mode(d_ax, s_ax)

    return {
        "disclaimer": "Screening metrology only; not a load rating or device certification.",
        "screen_band_deg": [screen_low_deg, screen_high_deg],
        "row_count": len(rows),
        "modes": results,
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    parser.add_argument("--csv", type=Path, required=True, help="Recorded measurements CSV")
    parser.add_argument("--screen-low", type=float, default=DEFAULT_SCREEN_LOW_DEG)
    parser.add_argument("--screen-high", type=float, default=DEFAULT_SCREEN_HIGH_DEG)
    parser.add_argument("--json", action="store_true", help="Emit JSON output")
    args = parser.parse_args()

    try:
        rows = load_csv(args.csv)
        report = analyze_rows(rows, args.screen_low, args.screen_high)
    except ValueError as exc:
        parser.error(str(exc))
    if args.json:
        print(json.dumps(report, indent=2, allow_nan=False))
        return

    print(report["disclaimer"])
    if not report["modes"]:
        print("No data rows found (blank template). Complete rigid_dummy repeatability trial first.")
        return
    for mode, res in report["modes"].items():
        print(f"\n[{mode}] verdict={res['verdict']}")
        print(f"  {res['reason']}")
        if "rigid_dummy" in res:
            print(f"  rigid_dummy: {res['rigid_dummy']}")
        if "j1506" in res:
            print(f"  j1506:       {res['j1506']}")


if __name__ == "__main__":
    main()
