#!/usr/bin/env python3
"""Fail-closed fastener sorting and ear-front protrusion decision tool for HAND20 Slim.

All measurements are in mm. Every decision requires an authentic measured zero
and an explicit positive uncertainty bound (bound_mm > 0). If the measurement
interval [val - bound, val + bound] straddles an acceptance limit, the verdict
is UNRESOLVED (exit 2) — never PASS.

Narrowest legitimate Slim s0.2 r1 bounds (206 metal-threaded micro fasteners):
  - Lot 1 (S1r, 100x SNZCXS-M1.6-3 rotor):      2.80..3.10 mm under head (Datum A);
      assembled root protrusion 1.70..2.00 mm, HARD REJECT > 2.20 mm.
  - Lot 2 (S2e, 80x SNZCXS-M1.6-4 ear + S4t, 8x finger tip): 3.80..4.05 mm under head
      (strict 3.80 min vs 3.76 ISO js15; 100% inspection). Ear: governing ear-front
      protrusion <= 0.05 mm proud, thread engagement >= 1.25 mm (15/20 moving-link
      joints critical: 14 finger + thumb_opposition). Finger tip (S4t): governed by
      little_dip_link pulled-down SLIDE=0.20 mm stack (slim/docs/tip_corners.md).
  - Lot 2b (S3c, 16x finger cheek):             3.80..4.10 mm under head (segregate > 4.05
      strictly to cheek bin only — never S2e ear or S4t finger-tip bins).
  - Lot 3 (S5th, 2x CBSST2-5 / SLH0205 thumb):  4.80..5.10 mm under head (Datum A).

No tightening torque, preload, or transmission capacity is assumed or invented here.

Exit codes: 0 = PASS, 1 = FAIL (or HARD_FAIL), 2 = UNRESOLVED or invalid input.
"""
from __future__ import annotations

import argparse
import csv
import math
import sys
from pathlib import Path

EPS = 1e-9

CODES = {"pass": 0, "fail": 1, "hard_fail": 1, "unresolved": 2}

# Narrowest legitimate standalone under-head (Datum A) length bounds in mm.
LENGTH_BOUNDS = {
    "S1r": (2.80, 3.10),      # 100x SNZCXS-M1.6-3 Slim rotor
    "S2e": (3.80, 4.05),      # 80x SNZCXS-M1.6-4 Slim ear (strict 3.80 min, NOT 3.76)
    "S3c": (3.80, 4.10),      # 16x SNZCXS-M1.6-4 Slim finger cheek
    "S4t": (3.80, 4.05),      # 8x SNZCXS-M1.6-4 Slim finger tip (aligned to 3.80-4.05 for little DIP tongue)
    "S5th": (4.80, 5.10),     # 2x CBSST2-5 / SLH0205 Slim thumb tip
}

# Sample head inspection upper limits (n >= 10/lot, mm).
HEAD_LIMITS = {
    "M1.6": (2.55, 0.53),     # for 2.65 x 0.55 recess (SNZCXS-M1.6)
    "M2": (3.90, 1.35),       # for 4.30 x 1.40 recess (CBSST2-5 / SLH0205)
}

ROTOR_PROTRUSION_ACCEPT = (1.70, 2.00)
ROTOR_PROTRUSION_HARD_MAX = 2.20   # J1506 drawing 2.2 MAX, open-through in vendor STEP
EAR_PROTRUSION_MAX = 0.05          # Governing straightedge / dial check on ear front
EAR_ENGAGEMENT_MIN = 1.25          # >= 3.5 pitches in 1.50 nominal ear

PLACEHOLDERS = {"", "TBD", "N/A", "NA", "NONE", "-"}


def _check_finite(name: str, value: float) -> float:
    if not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError(f"{name} must be a finite number")
    return float(value)


def _check_bound(bound: float) -> float:
    b = _check_finite("bound_mm", bound)
    if b <= 0.0:
        raise ValueError("bound_mm must be strictly positive (authentic measuring uncertainty required)")
    return b


def judge_length(lot: str, reading_mm: float, zero_mm: float, bound_mm: float) -> dict:
    """Judge one screw's under-head length L = reading_mm - zero_mm against lot bounds."""
    if lot not in LENGTH_BOUNDS:
        raise ValueError(f"unknown lot {lot!r}; expected one of {', '.join(sorted(LENGTH_BOUNDS))}")
    r = _check_finite("reading_mm", reading_mm)
    z = _check_finite("zero_mm", zero_mm)
    b = _check_bound(bound_mm)
    length = r - z
    if length <= 0.0 or length > 20.0:
        raise ValueError(f"implausible measured length {length:.3f} mm (reading={r}, zero={z})")
    lo, hi = LENGTH_BOUNDS[lot]
    if length - b >= lo - EPS and length + b <= hi + EPS:
        verdict = "pass"
    elif length + b < lo - EPS or length - b > hi + EPS:
        verdict = "fail"
    else:
        verdict = "unresolved"
    return {
        "gate": "length",
        "lot": lot,
        "verdict": verdict,
        "length_mm": round(length, 4),
        "interval_mm": [round(length - b, 4), round(length + b, 4)],
        "accept_mm": [lo, hi],
        "bound_mm": b,
    }


def judge_rotor_protrusion(
    protrusion_mm: float,
    zero_mm: float,
    bound_mm: float,
    *,
    screw_length_mm: float | None = None,
    root_floor_mm: float | None = None,
) -> dict:
    """Judge assembled Slim rotor screw protrusion through actual metal root floor.

    Either supply direct depth-gauge reading (protrusion_mm - zero_mm) or
    compute from screw_length_mm - root_floor_mm. Any upper bound > 2.20 mm is
    an immediate HARD_FAIL (J1506 flange holes break through into reducer).
    """
    b = _check_bound(bound_mm)
    if screw_length_mm is not None and root_floor_mm is not None:
        sl = _check_finite("screw_length_mm", screw_length_mm)
        rf = _check_finite("root_floor_mm", root_floor_mm)
        if rf <= 0.5 or rf > 3.0:
            raise ValueError(f"implausible root_floor_mm {rf:.3f}")
        prot = sl - rf
    else:
        prot = _check_finite("protrusion_mm", protrusion_mm) - _check_finite("zero_mm", zero_mm)

    if prot < 0.0 or prot > 10.0:
        raise ValueError(f"implausible rotor protrusion {prot:.3f} mm")

    lo, hi = ROTOR_PROTRUSION_ACCEPT
    if prot + b > ROTOR_PROTRUSION_HARD_MAX + EPS:
        verdict = "hard_fail"
        reason = f"upper bound {prot + b:.3f} mm exceeds J1506 2.20 mm MAX open-through limit"
    elif prot - b >= lo - EPS and prot + b <= hi + EPS:
        verdict = "pass"
        reason = "within 1.70..2.00 mm acceptance window with uncertainty"
    elif prot + b < lo - EPS or prot - b > hi + EPS:
        verdict = "fail"
        reason = f"outside 1.70..2.00 mm window ({prot:.3f} +/- {b:.3f} mm)"
    else:
        verdict = "unresolved"
        reason = f"uncertainty band straddles 1.70..2.00 mm window ({prot:.3f} +/- {b:.3f} mm)"
    return {
        "gate": "rotor_protrusion",
        "lot": "S1r",
        "verdict": verdict,
        "protrusion_mm": round(prot, 4),
        "interval_mm": [round(prot - b, 4), round(prot + b, 4)],
        "accept_mm": [lo, hi],
        "hard_max_mm": ROTOR_PROTRUSION_HARD_MAX,
        "bound_mm": b,
        "reason": reason,
    }


def judge_ear_protrusion(
    protrusion_mm: float,
    zero_mm: float,
    bound_mm: float,
    *,
    screw_length_mm: float | None = None,
    seat_mm: float | None = None,
    ear_mm: float | None = None,
) -> dict:
    """Judge governing ear-front protrusion (<= 0.05 mm proud) & thread engagement (>= 1.25 mm).

    protrusion_mm - zero_mm is measured directly on the metal motor ear front
    face using a metal straightedge + feeler gauge or dial indicator zeroed on
    the metal ear front. Positive = proud of ear front; negative = recessed.
    """
    p = _check_finite("protrusion_mm", protrusion_mm) - _check_finite("zero_mm", zero_mm)
    b = _check_bound(bound_mm)
    if p < -1.5 or p > 2.0:
        raise ValueError(f"implausible ear protrusion {p:.3f} mm")

    if p + b <= EAR_PROTRUSION_MAX + EPS:
        p_verdict = "pass"
    elif p - b > EAR_PROTRUSION_MAX + EPS:
        p_verdict = "fail"
    else:
        p_verdict = "unresolved"

    engagement = None
    e_verdict = "pass"
    if screw_length_mm is not None or seat_mm is not None:
        if screw_length_mm is None or seat_mm is None:
            raise ValueError("provide both screw_length_mm and seat_mm to verify thread engagement")
        sl = _check_finite("screw_length_mm", screw_length_mm)
        sm = _check_finite("seat_mm", seat_mm)
        if sm <= 1.5 or sm > 4.0:
            raise ValueError(f"implausible seat_mm {sm:.3f}")
        engagement = sl - sm
        if ear_mm is not None:
            em = _check_finite("ear_mm", ear_mm)
            if em <= 0.8 or em > 2.5:
                raise ValueError(f"implausible ear_mm {em:.3f}")
            # Thread engagement inside the ear cannot exceed the ear thickness.
            engagement = min(engagement, em)
        if engagement - b >= EAR_ENGAGEMENT_MIN - EPS:
            e_verdict = "pass"
        elif engagement + b < EAR_ENGAGEMENT_MIN - EPS:
            e_verdict = "fail"
        else:
            e_verdict = "unresolved"

    if "fail" in (p_verdict, e_verdict):
        verdict = "fail"
    elif "unresolved" in (p_verdict, e_verdict):
        verdict = "unresolved"
    else:
        verdict = "pass"

    return {
        "gate": "ear_protrusion",
        "lot": "S2e",
        "verdict": verdict,
        "protrusion_mm": round(p, 4),
        "protrusion_interval_mm": [round(p - b, 4), round(p + b, 4)],
        "protrusion_max_mm": EAR_PROTRUSION_MAX,
        "engagement_mm": round(engagement, 4) if engagement is not None else None,
        "engagement_min_mm": EAR_ENGAGEMENT_MIN,
        "bound_mm": b,
    }


def judge_head(family: str, dk_mm: float, k_mm: float, zero_mm: float, bound_mm: float) -> dict:
    """Judge sample head diameter and height (n >= 10/lot) against recess screen."""
    if family not in HEAD_LIMITS:
        raise ValueError(f"unknown head family {family!r}; expected M1.6 or M2")
    dk = _check_finite("dk_mm", dk_mm) - _check_finite("zero_mm", zero_mm)
    k = _check_finite("k_mm", k_mm) - _check_finite("zero_mm", zero_mm)
    b = _check_bound(bound_mm)
    if dk <= 0.5 or k <= 0.1:
        raise ValueError(f"implausible head dimensions dk={dk:.3f}, k={k:.3f}")
    dk_max, k_max = HEAD_LIMITS[family]
    if dk + b <= dk_max + EPS and k + b <= k_max + EPS:
        verdict = "pass"
    elif dk - b > dk_max + EPS or k - b > k_max + EPS:
        verdict = "fail"
    else:
        verdict = "unresolved"
    return {
        "gate": "head",
        "family": family,
        "verdict": verdict,
        "dk_mm": round(dk, 4),
        "k_mm": round(k, 4),
        "max_mm": [dk_max, k_max],
        "bound_mm": b,
    }


def _parse_req_float(row: dict, key: str, row_id: str) -> float:
    raw = (row.get(key) or "").strip()
    if raw.upper() in PLACEHOLDERS:
        raise ValueError(f"row {row_id}: missing required field '{key}'")
    return float(raw)


def _parse_opt_float(row: dict, key: str) -> float | None:
    raw = (row.get(key) or "").strip()
    if raw.upper() in PLACEHOLDERS:
        return None
    return float(raw)


def evaluate_worksheet(csv_path: str | Path) -> tuple[list[dict], list[str]]:
    """Evaluate a batch CSV quality worksheet. Fail-closed on blanks, zero bounds, or straddles."""
    required_cols = {"record_id", "lot", "gate", "instrument", "zero_mm", "reading_mm", "bound_mm"}
    with open(csv_path, newline="", encoding="utf-8-sig") as stream:
        reader = csv.DictReader(stream)
        missing = required_cols - set(reader.fieldnames or ())
        if missing:
            raise ValueError(f"worksheet lacks columns: {', '.join(sorted(missing))}")
        rows = list(reader)

    if not rows:
        raise ValueError("worksheet has no measurement rows")

    results, errors = [], []
    for idx, row in enumerate(rows, 1):
        rid = (row.get("record_id") or f"row-{idx}").strip()
        if rid.startswith("#"):
            continue
        lot = (row.get("lot") or "").strip()
        gate = (row.get("gate") or "").strip().lower()
        inst = (row.get("instrument") or "").strip()
        if not inst or inst.upper() in PLACEHOLDERS:
            errors.append(f"{rid}: missing authentic instrument description")
            continue
        try:
            z = _parse_req_float(row, "zero_mm", rid)
            r = _parse_req_float(row, "reading_mm", rid)
            b = _parse_req_float(row, "bound_mm", rid)
            if gate == "length":
                res = judge_length(lot, r, z, b)
            elif gate == "rotor_protrusion":
                res = judge_rotor_protrusion(
                    r, z, b,
                    screw_length_mm=_parse_opt_float(row, "screw_length_mm"),
                    root_floor_mm=_parse_opt_float(row, "root_floor_mm"),
                )
            elif gate == "ear_protrusion":
                res = judge_ear_protrusion(
                    r, z, b,
                    screw_length_mm=_parse_opt_float(row, "screw_length_mm"),
                    seat_mm=_parse_opt_float(row, "seat_mm"),
                    ear_mm=_parse_opt_float(row, "ear_mm"),
                )
            else:
                raise ValueError(f"unsupported gate {gate!r}")
            res["record_id"] = rid
            res["instrument"] = inst
            results.append(res)
        except ValueError as err:
            errors.append(f"{rid}: {err}")
    if not results and not errors:
        raise ValueError("worksheet contains no active measurement rows")
    return results, errors


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    sub = parser.add_subparsers(dest="cmd", required=True)

    p_len = sub.add_parser("length", help="Judge standalone under-head screw length (Datum A)")
    p_len.add_argument("--lot", required=True, choices=sorted(LENGTH_BOUNDS))
    p_len.add_argument("--reading", type=float, required=True)
    p_len.add_argument("--zero", type=float, required=True)
    p_len.add_argument("--bound", type=float, required=True)

    p_rot = sub.add_parser("rotor", help="Judge assembled Slim rotor screw protrusion")
    p_rot.add_argument("--protrusion", type=float, default=0.0)
    p_rot.add_argument("--zero", type=float, default=0.0)
    p_rot.add_argument("--bound", type=float, required=True)
    p_rot.add_argument("--screw-length", type=float, default=None)
    p_rot.add_argument("--root-floor", type=float, default=None)

    p_ear = sub.add_parser("ear", help="Judge governing ear-front protrusion (<=0.05 mm proud)")
    p_ear.add_argument("--protrusion", type=float, required=True)
    p_ear.add_argument("--zero", type=float, required=True)
    p_ear.add_argument("--bound", type=float, required=True)
    p_ear.add_argument("--screw-length", type=float, default=None)
    p_ear.add_argument("--seat", type=float, default=None)
    p_ear.add_argument("--ear", type=float, default=None)

    p_head = sub.add_parser("head", help="Judge sample screw head envelope (n >= 10/lot)")
    p_head.add_argument("--family", required=True, choices=sorted(HEAD_LIMITS))
    p_head.add_argument("--dk", type=float, required=True)
    p_head.add_argument("--k", type=float, required=True)
    p_head.add_argument("--zero", type=float, required=True)
    p_head.add_argument("--bound", type=float, required=True)

    p_ws = sub.add_parser("worksheet", help="Evaluate a filled quality worksheet CSV")
    p_ws.add_argument("csv_path", type=Path)

    args = parser.parse_args(argv)
    try:
        if args.cmd == "length":
            res = judge_length(args.lot, args.reading, args.zero, args.bound)
            print(f"{res['verdict'].upper()} [{res['lot']}]: L={res['length_mm']:.3f} "
                  f"({res['interval_mm'][0]:.3f}..{res['interval_mm'][1]:.3f}), "
                  f"accept {res['accept_mm'][0]:.2f}..{res['accept_mm'][1]:.2f} mm")
            return CODES[res["verdict"]]
        if args.cmd == "rotor":
            res = judge_rotor_protrusion(
                args.protrusion, args.zero, args.bound,
                screw_length_mm=args.screw_length, root_floor_mm=args.root_floor,
            )
            print(f"{res['verdict'].upper()} [S1r rotor]: prot={res['protrusion_mm']:.3f} "
                  f"({res['interval_mm'][0]:.3f}..{res['interval_mm'][1]:.3f}) — {res['reason']}")
            return CODES[res["verdict"]]
        if args.cmd == "ear":
            res = judge_ear_protrusion(
                args.protrusion, args.zero, args.bound,
                screw_length_mm=args.screw_length, seat_mm=args.seat, ear_mm=args.ear,
            )
            eng = f", eng={res['engagement_mm']:.3f} mm (>=1.25)" if res["engagement_mm"] is not None else ""
            print(f"{res['verdict'].upper()} [S2e ear]: proud={res['protrusion_mm']:.3f} "
                  f"({res['protrusion_interval_mm'][0]:.3f}..{res['protrusion_interval_mm'][1]:.3f} <= 0.05){eng}")
            return CODES[res["verdict"]]
        if args.cmd == "head":
            res = judge_head(args.family, args.dk, args.k, args.zero, args.bound)
            print(f"{res['verdict'].upper()} [{res['family']} head]: dk={res['dk_mm']:.3f} (<= {res['max_mm'][0]:.2f}), "
                  f"k={res['k_mm']:.3f} (<= {res['max_mm'][1]:.2f}), bound=+/-{res['bound_mm']:.3f}")
            return CODES[res["verdict"]]
        if args.cmd == "worksheet":
            results, errors = evaluate_worksheet(args.csv_path)
            for res in results:
                print(f"  {res['record_id']:12} {res['verdict'].upper():10} {res['gate']:16} {res.get('lot', '')}")
            for err in errors:
                print(f"  ERROR: {err}", file=sys.stderr)
            if errors:
                return 2
            verdicts = {r["verdict"] for r in results}
            if "hard_fail" in verdicts or "fail" in verdicts:
                return 1
            if "unresolved" in verdicts:
                return 2
            return 0
    except (OSError, ValueError) as err:
        print(f"ERROR: {err}", file=sys.stderr)
        return 2
    return 2


if __name__ == "__main__":
    raise SystemExit(main())
