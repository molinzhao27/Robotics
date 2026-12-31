"""Repeatable one-command generator for all four p58 crescent finger seated molds (index/middle/ring/little).

Stages neutral STEP, oriented STL per component, bed-ready plate.step/plate.stl, independent
STEP/STL + FCL + >=0.50 mm floor + per-digit side-pull verification, solid-filled proof cards,
and SHA-256 bound manifest.json files.

Designed to be re-run cleanly after incoming wider-nail changes land in slim/mechanical_digits.py.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path
from typing import Any

from build import FINGER_DIGITS, build_digit
from manifest import write_collection_manifest, write_manifest
from render_proof import render_all, render_collection_card
from verify import verify_digit


def generate_collection(
    out_dir: Path,
    digits: tuple[str, ...] = FINGER_DIGITS,
    stage_status: str = "preflight_current_widths_before_wider_nails",
    render: bool = True,
    digits_overlay: Path | None = None,
) -> dict[str, Any]:
    out_dir.mkdir(parents=True, exist_ok=True)
    summary_rows: dict[str, Any] = {}
    all_ok = True

    for d in digits:
        d_dir = out_dir / d
        build_digit(d, d_dir, digits_overlay=digits_overlay)
        rep = verify_digit(d, d_dir, run_5digit_sweep=False, digits_overlay=digits_overlay)
        if not rep["all_passed"]:
            all_ok = False
        if render:
            render_all(d_dir, digit=d, prefix=f"p58_{d}", digits_overlay=digits_overlay)
        write_manifest(d_dir, digit=d, stage_status=stage_status)

        cw = rep["cast_wall_3d"]
        sp = cw["side_pull_sign_review"]
        summary_rows[d] = {
            "passed": rep["all_passed"],
            "under_nail_min_mm": cw["under_nail_cast_in_place_min_mm"],
            "projected_powered_cup_floor_min_mm": cw.get("projected_powered_cup_floor_min_mm"),
            "under_nail_median_mm": cw["under_nail_median_mm"],
            "cuticle_bridge_mm": cw["proximal_cuticle_bridge_mm"],
            "peel_pos_neg_mm": [sp["est_plus_x_peel_depth_mm"], sp["est_minus_x_peel_depth_mm"]],
            "net_sleeve_ml": rep["elastomer_volume_estimate"]["seated_sleeve_net_ml"],
            "wall_risk_flags": rep["wall_risk_flags"],
        }
        print(
            f"[{d:6s}] passed={rep['all_passed']} floor_mandrel={cw['under_nail_cast_in_place_min_mm']:.3f} mm "
            f"floor_pow={cw.get('projected_powered_cup_floor_min_mm', 0.0):.3f} mm "
            f"cuticle={cw['proximal_cuticle_bridge_mm']:.3f} mm "
            f"peel=+X:{sp['est_plus_x_peel_depth_mm']:.2f}/-X:{sp['est_minus_x_peel_depth_mm']:.2f} mm "
            f"flags={len(rep['wall_risk_flags'])}"
        )

    if render:
        card = render_collection_card(out_dir, digits=digits, digits_overlay=digits_overlay)
        print(f"Wrote {card.name} ({card.stat().st_size} bytes)")

    master = write_collection_manifest(out_dir, digits=digits, stage_status=stage_status)
    preflight = {
        "status": stage_status,
        "all_digits_passed": all_ok,
        "digits": summary_rows,
        "wall_risk_notifications": master["wall_risk_notifications"],
    }
    (out_dir / "preflight_summary.json").write_text(json.dumps(preflight, indent=2) + "\n", encoding="utf-8")
    print(f"Wrote master manifest.json (all_digits_passed={master['all_digits_passed']})")
    return master


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", required=True, help="Output staging root directory (e.g. X/cast143).")
    parser.add_argument(
        "--digits",
        default=",".join(FINGER_DIGITS),
        help="Comma-separated finger digits (subset of index,middle,ring,little; no thumb).",
    )
    parser.add_argument(
        "--stage-status",
        default="preflight_current_widths_before_wider_nails",
        help="Explicit status label embedded in all manifests.",
    )
    parser.add_argument("--no-render", action="store_true")
    parser.add_argument("--digits-overlay", default=None, help="Optional candidate mechanical_digits.py overlay path.")
    args = parser.parse_args()
    digits = tuple(d.strip() for d in args.digits.split(",") if d.strip())
    for d in digits:
        if d not in FINGER_DIGITS:
            raise SystemExit(f"Invalid digit {d!r}; allowed: {FINGER_DIGITS} (thumb excluded)")
    master = generate_collection(
        Path(args.out),
        digits=digits,
        stage_status=args.stage_status,
        render=not args.no_render,
        digits_overlay=Path(args.digits_overlay) if args.digits_overlay else None,
    )
    if not master["all_digits_passed"]:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
