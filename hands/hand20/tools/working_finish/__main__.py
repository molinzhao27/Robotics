"""Build, check and verify the working hand with the relieved little cup. Run from hands/hand20, one thread."""
import argparse
import json
from pathlib import Path

from . import core, motion


def main(argv=None):
    p = argparse.ArgumentParser(prog="python -m tools.working_finish", description=__doc__)
    sub = p.add_subparsers(dest="step", required=True)
    pair = argparse.ArgumentParser(add_help=False)
    pair.add_argument("--stock", type=Path, required=True, help="the stock 416 export")
    for name in ("bare", "plate"):
        pair.add_argument(f"--{name}", type=Path, required=True)
        pair.add_argument(f"--{name}-sha256", required=True, metavar="HEX")
    b = sub.add_parser("build", parents=[pair], help="write the finished export")
    b.add_argument("--out", type=Path, required=True, help="new or empty directory")
    v = sub.add_parser("verify", parents=[pair], help="prove a finished export again from its files")
    v.add_argument("export", type=Path)
    v.add_argument("--candidate", type=Path, help="the A2 STEP of padresolve233, to compare the solid with")
    m = sub.add_parser("motion", help="check the pairs of the relieved cup on one hand")
    m.add_argument("hand", choices=("416", "443"))
    m.add_argument("--export", type=Path, required=True, help="the stock export of that hand")
    m.add_argument("--finished", type=Path, required=True)
    m.add_argument("--stock", type=Path, required=True, help="the stock 416 export, for the material that is gone")
    m.add_argument("--out", type=Path, required=True, help="JSON file")
    s = sub.add_parser("seal", help="write SHA256SUMS again after the motion results were added under proof/")
    s.add_argument("export", type=Path)
    a = p.parse_args(argv)
    try:
        if a.step == "motion":
            r = motion.run(a.hand, a.export, a.finished, core.removed_mesh(a.stock))
            a.out.parent.mkdir(parents=True, exist_ok=True)
            a.out.write_text(json.dumps(r, indent=1) + "\n")
            print(f"{a.hand}: {'passed' if r['passed'] else 'FAILED'}, {r['changed_pairs']} changed pairs", *r["errors"][:8], sep="\n  ")
            return 0 if r["passed"] else 1
        if a.step == "seal":
            return core.write_sums(a.export)
        parents = core.stock_hand.load_parents(a.bare, a.bare_sha256, a.plate, a.plate_sha256)
        proof = core.build(a.stock, parents, a.out) if a.step == "build" else \
            core.verify(a.export, a.stock, parents, a.candidate)
    except (ValueError, OSError, KeyError, RuntimeError) as exc:
        p.exit(1, f"working finish: {type(exc).__name__}: {exc}\n")
    print(f"{proof['variant']}: {proof['parts']} parts, {proof['unchanged']['mesh_files_identical']} byte for byte stock")


if __name__ == "__main__":
    raise SystemExit(main())
