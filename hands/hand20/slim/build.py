"""Export HAND20 Slim assemblies. All lengths in mm except glTF metres."""

import argparse
import sys
from pathlib import Path

from slim.assembly import MODULES, VARIANTS
from slim.export import Batch, export
from slim.profile import POSES


def main(argv=None):
    parser = argparse.ArgumentParser(prog="python -m slim.build", description=__doc__)
    parser.add_argument("--variant", choices=(*VARIANTS, "all"), default="mechanism")
    parser.add_argument(
        "--module",
        action="append",
        choices=("all", *MODULES),
        help="repeat to export a subset, default all modules for the variant",
    )
    parser.add_argument("--pose", choices=tuple(POSES), default="neutral")
    parser.add_argument(
        "--out",
        type=Path,
        default=Path("output/slim"),
        help="dedicated export directory, one subdirectory per variant for all",
    )
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument(
        "--diagnostic", action="store_true", help="allow an incomplete, flagged export"
    )
    mode.add_argument("--final", action="store_true", help="fail on any export error (default)")
    args = parser.parse_args(argv)
    batch = args.variant == "all"
    if batch and args.module not in (None, ["all"]):
        parser.error("select a single variant for module subsets")
    cache = Batch() if batch else None
    for variant in VARIANTS if batch else (args.variant,):
        out = args.out / variant if batch else args.out
        try:
            manifest = export(
                out, variant, args.module, args.pose, diagnostic=args.diagnostic, cache=cache
            )
        except (ValueError, OSError, RuntimeError) as exc:
            parser.exit(1, f"slim {variant}: {type(exc).__name__}: {exc}\n")
        label = "diagnostic" if args.diagnostic else "validated"
        print(f"{out}: {label}, {len(manifest['parts'])} parts", flush=True)
        for error in manifest["errors"]:
            print(error, file=sys.stderr)


if __name__ == "__main__":
    main()
