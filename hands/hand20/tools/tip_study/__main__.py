"""CLI for the supplemental bare-mechanism + graphite-tips study GLB."""

from __future__ import annotations

import argparse
from pathlib import Path

from .core import build_tip_study


def main(argv=None):
    parser = argparse.ArgumentParser(prog="python -m tools.tip_study", description=__doc__)
    parser.add_argument("--mechanism", type=Path, required=True, help="validated bare mechanism export dir")
    parser.add_argument("--mechanical", type=Path, required=True, help="validated Plate (mechanical) export dir")
    parser.add_argument("--out", type=Path, required=True, help="output directory for derived GLB + JSON")
    parser.add_argument("--name", default="p58_bare_with_graphite_tips", help="output stem")
    parser.add_argument(
        "--strict-stl-hash",
        action="store_true",
        help="require byte-identical stl_sha256 on all mechanism parts across both exports",
    )
    parser.add_argument(
        "--allow-cover-only",
        action="store_true",
        help="accept a validated modules=['mechanical'] cover-only export for triage",
    )
    args = parser.parse_args(argv)
    try:
        report = build_tip_study(
            args.mechanism,
            args.mechanical,
            args.out,
            name=args.name,
            strict_stl_hash=args.strict_stl_hash,
            allow_cover_only=args.allow_cover_only,
        )
    except (ValueError, OSError, KeyError) as exc:
        parser.exit(1, f"tip_study: {type(exc).__name__}: {exc}\n")
    out = report["output"]
    ident = report["identity_check"]
    print(
        f"tip_study {out['glb']}: {out['total_parts']} parts "
        f"({out['mechanism_parts']} bare + {out['tip_parts']} tips, "
        f"{len(ident['excluded_plate_parts'])} Plate parts excluded, "
        f"guard_swaps_excluded={len(ident['excluded_plate_guard_screw_swaps'])}, "
        f"remaining_verified={ident['remaining_bare_parts_verified']}, "
        f"stl_exact={ident['exact_stl_sha256_matches']}/{ident['mechanism_parts_total']})"
    )


if __name__ == "__main__":
    main()
