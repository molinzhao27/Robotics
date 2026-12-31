"""Standalone CLI for HAND20 Slim (s0.2) fingertip numerical fidelity audit.

Run from hands/hand20 with single-threaded OCCT:
    python -m verification.fingertips --out <dir> [options]

Supports:
- Live Slim CAD builders (slim.links, slim.thumb) at any pose
- Frozen export directories (manifest.json + assembly.glb / stl / step)
- Connected outer glove meshes from docs/design/slim/shell.py or saved .npz
- Separate per-digit nail .npz meshes or per-part STEP overrides
"""
from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import sys

for _var in (
    "OMP_NUM_THREADS",
    "OPENBLAS_NUM_THREADS",
    "MKL_NUM_THREADS",
    "BLIS_NUM_THREADS",
    "VECLIB_MAXIMUM_THREADS",
    "NUMEXPR_NUM_THREADS",
    "VTK_SMP_MAX_THREADS",
    "TBB_NUM_THREADS",
):
    os.environ.setdefault(_var, "1")

from .approved import load_approved
from .geometry import (
    DIGITS,
    build_shell_glove_mesh,
    limit_occt,
    load_from_export_dir,
    load_from_slim_cad,
    load_glove_npz,
    load_nails_npz,
    load_step_shape,
)
from .metrics import audit_assembly, audit_digit
from .report import render_compact_profile_html, write_audit_outputs


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    ap = argparse.ArgumentParser(
        prog="python -m verification.fingertips",
        description="Numerical fidelity & 3D metrology audit for HAND20 Slim fingertips.",
    )
    ap.add_argument("--label", default="HAND20 Slim Fingertip Fidelity Audit")
    ap.add_argument("--pose", default="neutral", help="Slim CAD pose name (default: neutral).")
    ap.add_argument(
        "--digits",
        nargs="+",
        choices=DIGITS,
        default=list(DIGITS),
        help="Digits to audit (default: all 5).",
    )
    ap.add_argument(
        "--export-dir",
        type=Path,
        default=None,
        help="Frozen export directory (manifest.json + assembly.glb/step). If omitted, builds live Slim CAD.",
    )
    ap.add_argument(
        "--shell-glove",
        action="store_true",
        help="Build actual outer glove + nail surface via docs/design/slim/shell.py.",
    )
    ap.add_argument("--shell-pose", default="zero", help="Pose for shell.py glove (default: zero).")
    ap.add_argument("--shell-tier", default="slim", help="Tier for shell.py glove (default: slim).")
    ap.add_argument("--shell-step", type=float, default=0.8, help="Marching-cubes step mm (default: 0.8).")
    ap.add_argument("--shell-refine", type=int, default=1, help="Subdivision refine passes (default: 1).")
    ap.add_argument("--glove-npz", type=Path, default=None, help="Precomputed shell.py .npz glove mesh.")
    ap.add_argument("--nails-npz", type=Path, default=None, help="Per-digit nails .npz ({digit}_v, {digit}_f).")
    ap.add_argument(
        "--middle-tip-step",
        type=Path,
        default=None,
        help="Optional override STEP solid (in local middle_dip mm) for middle hard tip.",
    )
    ap.add_argument(
        "--approved-dir",
        type=Path,
        default=None,
        help="Optional external frozen approved directory (read-only, SHA-256 verified).",
    )
    ap.add_argument("--out", type=Path, default=Path(".work/fingertip-audit"), help="Output directory.")
    ap.add_argument(
        "--compact-profile-html",
        type=Path,
        default=None,
        help="Optional path for compact 728px transparent T3-native profile.html (middle finger).",
    )
    ap.add_argument(
        "--blunt-overlay",
        action="store_true",
        help="Overlay prior blunt shell.py middle outline on --compact-profile-html.",
    )
    ap.add_argument(
        "--strict",
        action="store_true",
        help="Exit with code 1 if overall status is not PASS.",
    )
    return ap.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)
    limit_occt()

    target = load_approved(args.approved_dir, verify_digest=True)
    digits = tuple(args.digits)

    if args.export_dir is not None:
        geom = load_from_export_dir(args.export_dir, digits=digits)
    else:
        geom = load_from_slim_cad(pose=args.pose, digits=digits)

    if args.middle_tip_step is not None and "middle" in geom:
        geom["middle"].hard_tip = load_step_shape(args.middle_tip_step)
        geom["middle"].provenance["middle_tip_step_override"] = args.middle_tip_step.name

    wfl_map = {dg.joint: dg.world_from_local for dg in geom.values()}

    if args.glove_npz is not None:
        gloves = load_glove_npz(args.glove_npz, world_from_local_map=wfl_map, digits=digits)
        for d, m in gloves.items():
            geom[d].glove_mesh = m
    elif args.shell_glove:
        gloves = build_shell_glove_mesh(
            pose=args.shell_pose,
            tier=args.shell_tier,
            step=args.shell_step,
            refine=args.shell_refine,
            digits=digits,
        )
        for d, m in gloves.items():
            geom[d].glove_mesh = m

    if args.nails_npz is not None:
        nails = load_nails_npz(args.nails_npz, world_from_local_map=wfl_map, digits=digits)
        for d, m in nails.items():
            geom[d].nail_mesh = m

    audit = audit_assembly(geom, target, label=args.label)
    written = write_audit_outputs(audit, target, args.out)

    compact_path = None
    if args.compact_profile_html is not None and "middle" in audit.digits:
        blunt_dm = None
        if args.blunt_overlay:
            from .geometry import DigitGeometry
            import numpy as np

            blunt_gloves = build_shell_glove_mesh(
                pose=args.shell_pose,
                tier=args.shell_tier,
                step=args.shell_step,
                refine=args.shell_refine,
                digits=("middle",),
            )
            blunt_dg = DigitGeometry(
                digit="middle",
                joint="middle_dip",
                L3_mm=26.187,
                world_from_local=np.eye(4),
                glove_mesh=blunt_gloves["middle"],
                provenance={"source": "prior_blunt_shell"},
            )
            blunt_dm = audit_digit(blunt_dg, target, is_middle_authority=True)
        args.compact_profile_html.parent.mkdir(parents=True, exist_ok=True)
        args.compact_profile_html.write_text(
            render_compact_profile_html(audit.digits["middle"], target, blunt_dm)
        )
        compact_path = str(args.compact_profile_html)

    summary = {
        "status": audit.status,
        "out_json": str(written["json"]),
        "out_html": str(written["html"]),
        "compact_profile_html": compact_path,
        "digits": {d: dm.status for d, dm in audit.digits.items()},
    }
    print(json.dumps(summary, indent=2))
    if args.strict and audit.status != "PASS":
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
