"""CLI for HAND20 Slim distal pad indentation & contact-stack study."""

from __future__ import annotations

import argparse
import json
from pathlib import Path

from .plots import render_figures
from .study import DIGITS, run_study


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(prog="python -m verification.pad_contact", description=__doc__)
    parser.add_argument("--export-dir", type=Path, required=True, help="Validated mechanical Slim export directory")
    parser.add_argument("--out", type=Path, required=True, help="Output directory for JSON, CSV, and PNG figures")
    parser.add_argument(
        "--digits",
        nargs="+",
        choices=DIGITS,
        default=list(DIGITS),
        help="Digits to analyze (default: all 5)",
    )
    parser.add_argument("--no-plots", action="store_true", help="Skip PNG figure generation")
    args = parser.parse_args(argv)

    summary = run_study(args.export_dir, args.out, digits=tuple(args.digits))
    figs = [] if args.no_plots else [p.name for p in render_figures(args.export_dir, args.out, summary)]
    print(
        json.dumps(
            {
                "control_shapes_passed": summary["control_shapes"]["passed"],
                "mesh_convergence": {k: v["converged"] for k, v in summary["mesh_convergence"].items()},
                "digits_analyzed": list(summary["digits"].keys()),
                "figures": figs,
            },
            indent=2,
        )
    )
    return 0 if summary["control_shapes"]["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
