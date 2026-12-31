"""CLI for HAND20 Slim neutral appearance comparison FreeCAD assembly.

Run with FreeCAD 26.3's bundled Python:
    FREECAD_QT_QPA_PLATFORM=offscreen <freecad_python> -m tools.freecad_layers build \
        out.FCStd mechanism balanced organic mechanical --revision REV --release
    FREECAD_QT_QPA_PLATFORM=offscreen <freecad_python> -m tools.freecad_layers check \
        out.FCStd mechanism balanced organic mechanical --release --report check.json
"""

from __future__ import annotations

import argparse
import json
import os
import shutil
import sys
import traceback
from pathlib import Path

from tools.freecad import hand20_freecad as hf

from .layers import build_layers, check_layers


def main(argv=None) -> int:
    import argparse
    import json
    import os
    import shutil
    import sys
    import traceback
    from pathlib import Path

    from tools.freecad import hand20_freecad as hf
    from tools.freecad_layers.layers import build_layers, check_layers

    parser = argparse.ArgumentParser(
        prog="freecad_python -m tools.freecad_layers",
        description=__doc__,
        formatter_class=argparse.RawTextHelpFormatter,
    )
    sub = parser.add_subparsers(dest="cmd", required=True)

    p_build = sub.add_parser("build", help="Build neutral appearance-comparison .FCStd")
    p_build.add_argument("file", type=Path, help="Output .FCStd path")
    p_build.add_argument("exports", nargs="+", type=Path, help="Export dir(s) or parent dir")
    p_build.add_argument("--revision", required=True, help="Revision label")
    mode = p_build.add_mutually_exclusive_group()
    mode.add_argument("--release", action="store_true", help="Require all 4 exports (mechanism, balanced, organic, mechanical)")
    mode.add_argument("--subset", action="store_true", help="Allow a labeled subset (e.g. trial with mechanism + mechanical)")
    p_build.add_argument("--report", type=Path, default=None, help="Optional JSON build report")

    p_check = sub.add_parser("check", help="Reopen and verify .FCStd against source manifests")
    p_check.add_argument("file", type=Path, help="Input .FCStd path")
    p_check.add_argument("exports", nargs="+", type=Path, help="Export dir(s) or parent dir")
    cmode = p_check.add_mutually_exclusive_group()
    cmode.add_argument("--release", action="store_true", help="Require all 4 exports")
    cmode.add_argument("--subset", action="store_true", help="Verify a labeled subset")
    p_check.add_argument("--in-place", action="store_true", help="Open directly instead of isolated temp copy")
    p_check.add_argument("--report", type=Path, default=None, help="Optional JSON check report")

    args = parser.parse_args(argv)
    code = 0
    try:
        if args.cmd == "build":
            rep = build_layers(
                args.file,
                args.exports,
                revision=args.revision,
                release=args.release,
                report_path=args.report,
            )
            print(json.dumps(rep, indent=2, sort_keys=True))
            code = 0
        elif args.cmd == "check":
            rep = check_layers(
                args.file,
                args.exports,
                release=args.release,
                report_path=args.report,
                reopen_isolated_copy=not args.in_place,
            )
            print(json.dumps(rep, indent=2, sort_keys=True))
            code = 0 if rep["all_checks_passed"] else 1
    except (ValueError, RuntimeError, SystemExit) as exc:
        print(f"error: {exc}", file=sys.stderr)
        code = 2
    except Exception:
        traceback.print_exc()
        code = 2

    for folder in list(hf.CLEANUP):
        shutil.rmtree(folder, ignore_errors=True)
    sys.stdout.flush()
    sys.stderr.flush()
    os._exit(code)


if __name__ == "__main__":
    main()
