"""Export or check the exposed working hand against a matched pair of parent exports. Run from hands/hand20."""
import argparse
from pathlib import Path

from . import core


def main(argv=None):
    parser = argparse.ArgumentParser(prog="python -m tools.working_hand", description=__doc__)
    sub = parser.add_subparsers(dest="command", required=True)
    pair = argparse.ArgumentParser(add_help=False)
    for name, what in (("bare", "mechanism"), ("plate", "mechanical")):
        pair.add_argument(f"--{name}", type=Path, required=True, help=f"full `{what}` export at the same pose")
        pair.add_argument(f"--{name}-sha256", required=True, metavar="HEX",
                          help="expected SHA-256 of its manifest.json, from the record of that export")
    pair.add_argument("--pose", choices=core.POSES, default="neutral")
    build = sub.add_parser("build", parents=[pair], help="export the whole hand and prove it against its parents")
    build.add_argument("--out", type=Path, required=True, help="new or empty directory")
    check = sub.add_parser("verify", parents=[pair], help="prove a finished export again, no CAD is built")
    check.add_argument("export", type=Path)
    args = parser.parse_args(argv)
    try:
        parents = core.load_parents(args.bare, args.bare_sha256, args.plate, args.plate_sha256, args.pose)
        proof = core.build(args.out, parents) if args.command == "build" else core.verify(args.export, parents)
    except (ValueError, OSError, KeyError, RuntimeError) as exc:
        parser.exit(1, f"working hand: {type(exc).__name__}: {exc}\n")
    print(f"{proof['pose']}: {proof['parts']} parts, {proof['solids']} solids, "
          f"{proof['proof']['identical_to_bare']} identical to the bare hand and "
          f"{proof['proof']['identical_to_plate']} to Plate. Motion is not audited")


if __name__ == "__main__":
    main()
