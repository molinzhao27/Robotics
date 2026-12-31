"""Standalone CLI for independent HAND20 exported surface integrity audits.

Run from hands/hand20:
    python -m verification.surface_integrity <path1> [path2 ...] --out <dir>
"""
from __future__ import annotations

import argparse
import json
import os
from pathlib import Path

for _var in (
    "OMP_NUM_THREADS",
    "OPENBLAS_NUM_THREADS",
    "MKL_NUM_THREADS",
    "BLIS_NUM_THREADS",
    "VECLIB_MAXIMUM_THREADS",
    "NUMEXPR_NUM_THREADS",
):
    os.environ.setdefault(_var, "1")

from .audit import AuditConfig, SurfaceAuditResult, audit_mesh
from .loader import discover_export_meshes
from .report import write_outputs


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    ap = argparse.ArgumentParser(
        prog="python -m verification.surface_integrity",
        description="Read-only surface integrity and nonadjacent transverse self-intersection audit.",
    )
    ap.add_argument(
        "inputs",
        nargs="+",
        type=Path,
        help="Export directories (manifest.json + assembly.glb / stl/) or individual .stl/.glb/.npz files.",
    )
    ap.add_argument("--title", default="HAND20 Surface Integrity Audit")
    ap.add_argument(
        "--all-parts",
        action="store_true",
        help="Audit all parts in an export directory instead of cover/skin parts only.",
    )
    ap.add_argument(
        "--filter",
        action="append",
        default=[],
        help="Substring filter for part/file names (repeatable).",
    )
    ap.add_argument("--gross-depth-mm", type=float, default=0.02, help="Reporting bucket threshold (gross vs fine); strict FAIL has no depth cut-off.")
    ap.add_argument("--no-shared-vertex-folds", action="store_true", help="Disable 1-shared-vertex opposite-edge fold check.")
    ap.add_argument("--out", type=Path, default=Path(".work/surface-integrity"))
    ap.add_argument("--strict", action="store_true", help="Exit 1 if any audited body has status FAIL.")
    return ap.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)
    cfg = AuditConfig(
        gross_depth_mm=args.gross_depth_mm,
        include_shared_vertex_folds=not args.no_shared_vertex_folds,
    )
    name_filter = tuple(args.filter) if args.filter else None

    results: list[SurfaceAuditResult] = []
    skipped: list[str] = []
    for inp in args.inputs:
        if not inp.exists():
            skipped.append(f"missing: {inp.name}")
            continue
        meshes = discover_export_meshes(inp, cover_only=not args.all_parts, name_filter=name_filter)
        if not meshes:
            skipped.append(f"no_matching_meshes: {inp.name}")
            continue
        for m in meshes:
            results.append(audit_mesh(m, cfg))

    written = write_outputs(results, args.out, title=args.title, extra_meta={"skipped": skipped})
    summary = {
        "overall_status": (
            "FAIL"
            if any(r.status == "FAIL" for r in results)
            else ("WARN" if any(r.status == "WARN" for r in results) else "PASS")
        ),
        "audited": len(results),
        "failed": sum(1 for r in results if r.status == "FAIL"),
        "skipped": skipped,
        "out_json": str(written["json"]),
        "out_md": str(written["md"]),
    }
    print(json.dumps(summary, indent=2))
    if args.strict and summary["overall_status"] == "FAIL":
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
