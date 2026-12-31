"""Write one STEP file per fabricated HAND20 part from strict neutral exports."""

import argparse
import os
from pathlib import Path

for _name in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "VTK_SMP_MAX_THREADS"):
    os.environ.setdefault(_name, "1")

from .core import LABELS, PROFILES, generate  # noqa: E402


def main(argv=None):
    parser = argparse.ArgumentParser(prog="python -m tools.part_steps", description=__doc__)
    parser.add_argument("--profile", choices=tuple(PROFILES), required=True)
    parser.add_argument(
        "--variant",
        choices=("mechanism", "balanced", "organic", "mechanical", "all"),
        default="mechanism",
        help="a cover also rewrites the mechanism it shares",
    )
    parser.add_argument(
        "--export",
        type=Path,
        help="strict neutral export holding one folder per variant, default dist/PROFILE",
    )
    parser.add_argument("--out", type=Path, default=Path("dist/parts"))
    parser.add_argument(
        "--label",
        choices=tuple(LABELS),
        default="prototype",
        help="intended use recorded in every file, not an approval",
    )
    parser.add_argument(
        "--partial",
        action="store_true",
        help="accept a strict export of some modules, written to mechanism-partial",
    )
    args = parser.parse_args(argv)
    exports = args.export or Path("dist") / args.profile
    try:
        results = generate(args.profile, exports, args.out, args.variant,
                           label=args.label, partial=args.partial)
    except (ValueError, OSError, RuntimeError, ImportError) as exc:
        parser.exit(1, f"part_steps {args.profile}: {type(exc).__name__}: {exc}\n")
    for data in results:
        whole = "complete" if data["complete"] else "PARTIAL"
        print(f"{data['profile']} {data['variant']}: {len(data['parts'])} STEP files, "
              f"{data['unique_shapes']} different shapes, "
              f"{len(data['shared_parts'])} shared with mechanism, {whole}, {data['label']}")


if __name__ == "__main__":
    main()
