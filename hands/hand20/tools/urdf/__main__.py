"""CLI for HAND20 Slim URDF export, coupled-limit checking, and physics verification.

Usage:
    python -m tools.urdf export --manifest <slim/manifest.json> --out <urdf_dir>
    python -m tools.urdf verify --urdf-dir <urdf_dir> [--manifest <slim/manifest.json>] [--out <report_dir>]
    python -m tools.urdf check-pose --pose hero
    python -m tools.urdf check-pose --angles-deg '{"little_mcp": 95, "little_pip": 110}' --repair
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

from .export import export_urdf
from .limits import (
    repair_pose,
    validate_arbitrary_move,
    validate_pose,
    validate_staged_move,
)
from .verify import verify_urdf


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(prog="python -m tools.urdf", description=__doc__)
    sub = parser.add_subparsers(dest="cmd", required=True)

    p_exp = sub.add_parser("export", help="Export portable URDF bundle from neutral Slim CAD manifest")
    p_exp.add_argument("--manifest", type=Path, required=True, help="Strict neutral Slim manifest.json")
    p_exp.add_argument("--out", type=Path, required=True, help="Output URDF directory")
    p_exp.add_argument("--strict-complete", action="store_true", help="Require electronics module to be present")
    p_exp.add_argument("--live", action="store_true", help="Rebuild CAD live to check for edits (requires CadQuery)")
    p_exp.add_argument("--collision-mode", choices=("vhacd", "convex_hull"), default="vhacd")
    p_exp.add_argument("--max-hulls", type=int, default=8)

    p_ver = sub.add_parser("verify", help="Verify URDF bundle in Pinocchio, MuJoCo, and check_urdf")
    p_ver.add_argument("--urdf-dir", type=Path, required=True, help="Exported URDF directory")
    p_ver.add_argument("--manifest", type=Path, default=None, help="Optional source Slim manifest.json")
    p_ver.add_argument("--out", type=Path, default=None, help="Optional directory to write CSV/JSON reports")
    p_ver.add_argument("--in-place", action="store_true", help="Skip copying outside dev dir before loading")

    p_chk = sub.add_parser("check-pose", help="Validate or repair a pose against Slim coupled limits")
    grp = p_chk.add_mutually_exclusive_group(required=True)
    grp.add_argument("--pose", type=str, help="Named pose from slim/architecture/profile.json")
    grp.add_argument("--angles-deg", type=str, help="JSON object of joint angles in degrees")
    grp.add_argument("--angles-rad", type=str, help="JSON object of joint angles in radians")
    p_chk.add_argument("--repair", action="store_true", help="Attempt slim.profile.feasible_pose repair")
    p_chk.add_argument("--plate", action="store_true", help="Judge and repair the hand with its Plate cover on")

    p_mv = sub.add_parser("check-move", help="Fail-closed companion motion_guard path check against pinned inventory")
    p_mv.add_argument("--start", type=str, help="Start endpoint name for pinned staged move")
    p_mv.add_argument("--end", type=str, help="End endpoint name for pinned staged move")
    p_mv.add_argument("--fan", type=str, default="slim", help="Reach fan name (default: slim)")
    p_mv.add_argument("--arbitrary", nargs="+", type=str, help="Arbitrary named pose sequence (blocked unless --export-dir + FCL)")
    p_mv.add_argument("--export-dir", type=Path, default=None, help="Optional audited Plate export dir for FCL Guard")

    args = parser.parse_args(argv)

    if args.cmd == "export":
        info = export_urdf(
            args.manifest,
            args.out,
            allow_partial=not args.strict_complete,
            live=args.live,
            collision_mode=args.collision_mode,
            max_hulls=args.max_hulls,
        )
        print(
            json.dumps(
                {
                    "urdf": str(args.out / info["urdf_file"]),
                    "scope": info["scope"],
                    "source_parts": info["source_part_count"],
                    "weighed_parts": info["weighed_part_count"],
                    "included_fixed_electronics": info["included_fixed_electronics_parts"],
                    "omitted_references": info["omitted_reference_count"],
                    "dof": info["dof"],
                    "total_mass_g": round(info["total_mass_kg"] * 1000.0, 4),
                },
                indent=2,
            )
        )
        return 0

    if args.cmd == "verify":
        rep = verify_urdf(
            args.urdf_dir,
            source_manifest=args.manifest,
            out_dir=args.out,
            reopen_outside_dev=not args.in_place,
        )
        print(
            json.dumps(
                {
                    "all_checks_passed": rep["all_checks_passed"],
                    "scope": rep["scope"],
                    "dof": rep["dof"],
                    "poses_verified": len(rep["poses_verified"]),
                    "max_errors": rep["max_errors"],
                },
                indent=2,
            )
        )
        return 0

    if args.cmd == "check-pose":
        if args.pose:
            chk = validate_pose(args.pose, units="deg")
            units = "deg"
            raw = args.pose
        elif args.angles_deg:
            raw = json.loads(args.angles_deg)
            units = "deg"
            chk = validate_pose(raw, units="deg")
        else:
            raw = json.loads(args.angles_rad)
            units = "rad"
            chk = validate_pose(raw, units="rad")
        out = chk.to_dict()
        ok = chk.plate_ok if args.plate else chk.ok
        if args.repair and not ok:
            try:
                out["repaired"] = repair_pose(raw, units=units, plate=args.plate)
            except ValueError as exc:
                out["repair_error"] = str(exc)
        print(json.dumps(out, indent=2))
        return 0 if ok else 2

    if args.cmd == "check-move":
        if args.arbitrary:
            res = validate_arbitrary_move(args.arbitrary, export_dir=args.export_dir, units="deg")
        elif args.start and args.end:
            res = validate_staged_move(args.start, args.end, fan=args.fan)
        else:
            parser.error("check-move requires either (--start and --end) or --arbitrary")
        print(json.dumps(res.to_dict(), indent=2))
        return 0 if res.accepted else 2

    return 1


if __name__ == "__main__":
    raise SystemExit(main())
