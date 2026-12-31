#!/usr/bin/env python3
"""Reproducible, non-destructive R120 L8-only release staging helper for HAND20 (copy/reflink only).

Composes a fresh stage directory from a read-only canonical R120 L8 HAND20 source tree
(e.g., base256/hand20) plus explicit named R120 L8 inputs, then invokes delivery/build.py,
delivery/check.py, and optional delivery/package.py without duplicating or loosening any gate.

Guarantees:
  - Never modifies --base-hand20 or any input path.
  - Never uses hardlinks (copy/reflink only via cp --reflink=auto / shutil.copy2).
  - Refuses to clobber an existing --stage-out directory.
  - Actively rejects superseded pre-R120-L8 226 manifests, old profile/skeleton/wire stamps,
    and pre-v39 print libraries at stage time.
  - Refuses any render image lacking a matching .json provenance sidecar.
  - Supports --engineering-handoff (draft 416 handoff before skins arrive) strictly separate
    from a complete non-draft release.

Standard library only, Python 3.9+.
"""
from __future__ import annotations

import argparse
import json
import os
import shutil
import subprocess
import sys
from pathlib import Path

if __package__:
    from . import check
else:
    import check

IMAGE_EXTS = {".png", ".jpg", ".jpeg", ".webp"}
sha256 = check.sha256


def copy_tree_reflink(src: Path, dst: Path) -> None:
    """Copy a directory tree using reflink when supported, never hardlinks."""
    if not src.is_dir():
        raise FileNotFoundError(f"Directory not found: {src.name}")
    dst.parent.mkdir(parents=True, exist_ok=True)
    cp_bin = shutil.which("cp")
    if cp_bin and os.name == "posix":
        res = subprocess.run([cp_bin, "-R", "--reflink=auto", str(src), str(dst)], capture_output=True)
        if res.returncode != 0:
            shutil.copytree(src, dst, symlinks=False)
        subprocess.run(["chmod", "-R", "u+w", str(dst)], check=False)
    else:
        shutil.copytree(src, dst, symlinks=False)


def copy_file_reflink(src: Path, dst: Path) -> None:
    if not src.is_file() or src.is_symlink():
        raise FileNotFoundError(f"Regular file required: {src.name}")
    dst.parent.mkdir(parents=True, exist_ok=True)
    cp_bin = shutil.which("cp")
    if cp_bin and os.name == "posix":
        res = subprocess.run([cp_bin, "--reflink=auto", str(src), str(dst)], capture_output=True)
        if res.returncode != 0:
            shutil.copy2(src, dst)
        os.chmod(dst, 0o644)
    else:
        shutil.copy2(src, dst)


def overlay_renders(src_dir: Path, dst_dir: Path) -> int:
    """Copy verified renders and require a .json provenance sidecar beside every image."""
    if not src_dir.is_dir():
        raise FileNotFoundError(f"Render directory not found: {src_dir.name}")
    dst_dir.mkdir(parents=True, exist_ok=True)
    copied = 0
    for item in sorted(src_dir.iterdir()):
        if not item.is_file() or item.is_symlink():
            continue
        if item.suffix.lower() in IMAGE_EXTS:
            sidecar = item.with_suffix(".json")
            if not sidecar.is_file():
                raise ValueError(f"Refusing render without provenance sidecar: {item.name}")
            copy_file_reflink(item, dst_dir / item.name)
            copy_file_reflink(sidecar, dst_dir / sidecar.name)
            copied += 1
    return copied


def overlay_tree_files(src_dir: Path, dst_dir: Path) -> int:
    """Merge regular files from src_dir into dst_dir using copy/reflink."""
    if not src_dir.is_dir():
        raise FileNotFoundError(f"Directory not found: {src_dir.name}")
    count = 0
    for item in sorted(src_dir.rglob("*")):
        if item.is_symlink():
            raise ValueError(f"Symlink refused in overlay: {item.relative_to(src_dir).as_posix()}")
        if item.is_file():
            rel = item.relative_to(src_dir)
            copy_file_reflink(item, dst_dir / rel)
            count += 1
    return count


def validate_r120_stage_inputs(stage: Path) -> list[str]:
    """Positively bind active R120 L8 stamps/yoke files and refuse superseded pre-R120/pre-v39 assets."""
    # Use the same proof, bank and yoke checks before --skip-build as on
    # the final relocated package. Also catch stale tokens nested in exports.
    errors = check.check_r120_only(stage, {})
    check.working_viewer(stage, check.load_config(), errors)
    dist = stage / "dist"
    for mf in sorted((dist / "slim").glob("*/manifest.json")):
        if not mf.is_file():
            continue
        raw = mf.read_text(encoding="utf-8", errors="replace")
        for group in (check.SUPERSEDED_PRE_R120L8_PROFILES, check.SUPERSEDED_PRE_R120L8_SKELETONS,
                      check.SUPERSEDED_PRE_R120L8_WIRE_STAMPS):
            for stamp, why in group.items():
                if stamp in raw:
                    errors.append(f"{mf.relative_to(stage).as_posix()}: contains {why} (refused on R120 L8)")
    print_mf = dist / "print/MANIFEST.json"
    if print_mf.is_file():
        try:
            data = json.loads(print_mf.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            data = None
        if not isinstance(data, dict):
            errors.append("dist/print/MANIFEST.json: unreadable")
    return errors


def assemble(args: argparse.Namespace) -> int:
    base_root = args.base_hand20.resolve()
    stage = args.stage_out.resolve()

    if stage.exists():
        print("FAIL  --stage-out already exists; refusing to clobber", file=sys.stderr)
        return 2
    if not (base_root / "delivery/build.py").is_file():
        print("FAIL  --base-hand20 does not contain delivery/build.py", file=sys.stderr)
        return 2

    # 1. Fresh copy/reflink of base source tree + optional clean R120 starting dist + source overlays.
    copy_tree_reflink(base_root, stage)
    if (stage / "dist").exists():
        shutil.rmtree(stage / "dist")
    if args.starting_dist:
        copy_tree_reflink(args.starting_dist.resolve(), stage / "dist")
    else:
        (stage / "dist").mkdir(parents=True, exist_ok=True)
    for sdir in args.source_overlay or []:
        overlay_tree_files(sdir.resolve(), stage)

    # 2. Apply explicit named verified R120 L8 inputs (clean rebuild — never preserving old pre-R120 digests).
    export_slots = (
        (args.mechanism_dir, "dist/slim/mechanism"),
        (args.mechanical_dir, "dist/slim/mechanical"),
        (args.working_dir, "dist/slim/working"),
        (args.a2_dir, "dist/slim/working_little_relief"),
        (args.balanced_dir, "dist/slim/balanced"),
        (args.organic_dir, "dist/slim/organic"),
    )
    for src_opt, rel_dst in export_slots:
        if src_opt:
            dst = stage / rel_dst
            if dst.exists():
                shutil.rmtree(dst)
            copy_tree_reflink(src_opt.resolve(), dst)

    if args.viewer_4look:
        copy_file_reflink(args.viewer_4look.resolve(), stage / "dist/viewer/hand20.html")
    if args.working_viewer:
        copy_file_reflink(args.working_viewer.resolve(), stage / "dist/working/hand20-working-416.html")
    if args.working_blend:
        copy_file_reflink(args.working_blend.resolve(), stage / "dist/native/hand20_slim_working416_staged_rig.blend")
    if args.working_white_blend:
        copy_file_reflink(args.working_white_blend.resolve(), stage / "dist/native/hand20_slim_working416_white.blend")
    if args.working_freecad:
        copy_file_reflink(args.working_freecad.resolve(), stage / "dist/native/hand20-slim-working-pose.FCStd")
    if args.yoke_machining_step:
        copy_file_reflink(args.yoke_machining_step.resolve(), stage / "dist/machining/R120_L8_CMC_yoke_17-4PH_H900_mm.step")
    if args.yoke_surrogate_stl:
        copy_file_reflink(args.yoke_surrogate_stl.resolve(), stage / "dist/fit-only/R120_L8_CMC_yoke_UNPOWERED_mm.stl")
    if args.yoke_surrogate_3mf:
        src_3mf = args.yoke_surrogate_3mf.resolve()
        copy_file_reflink(src_3mf, stage / "dist/fit-only" / src_3mf.name)
    for rdir in args.renders_dir or []:
        overlay_renders(rdir.resolve(), stage / "dist/renders")
    if args.working_renders_dir:
        overlay_renders(args.working_renders_dir.resolve(), stage / "dist/working/renders")
    if args.working_rig_dir:
        overlay_tree_files(args.working_rig_dir.resolve(), stage / "dist/working/rig")
    if args.drawings_dir:
        overlay_tree_files(args.drawings_dir.resolve(), stage / "dist/drawings")
    if args.intake_dir:
        in_src = args.intake_dir.resolve()
        in_dst = stage / "dist/intake"
        for fname in ("j1506_leaded_sample_request_en.txt", "j1506_leaded_sample_request_zh.txt"):
            if (in_src / fname).is_file():
                copy_file_reflink(in_src / fname, in_dst / fname)
        mi_dir = in_src / "proof/motor_intake"
        if mi_dir.is_dir():
            for fname in ("hand20-j1506-intake-A4.pdf", "hand20-j1506-intake-Letter.pdf", "j1506_first_article_intake.csv"):
                if (mi_dir / fname).is_file():
                    copy_file_reflink(mi_dir / fname, in_dst / fname)
    if args.reports_dir:
        overlay_tree_files(args.reports_dir.resolve(), stage / "dist/working/reports")
    if args.validation_dir:
        overlay_tree_files(args.validation_dir.resolve(), stage / "dist/validation")
    if args.size_check_dir:
        overlay_tree_files(args.size_check_dir.resolve(), stage / "docs/size-check")
    if args.print_dir:
        dst = stage / "dist/print"
        if dst.exists():
            shutil.rmtree(dst)
        copy_tree_reflink(args.print_dir.resolve(), dst)
    for spec in args.appendix_dir or []:
        if "=" in spec:
            aname, apath = spec.split("=", 1)
            asrc = Path(apath).resolve()
        else:
            asrc = Path(spec).resolve()
            aname = asrc.name
        dst = stage / "dist/appendix" / aname
        if dst.exists():
            shutil.rmtree(dst)
        copy_tree_reflink(asrc, dst)

    # 3. Actively reject any pre-R120-L8 CAD manifests, stamps, or pre-v39 print libraries.
    r120_errs = validate_r120_stage_inputs(stage)
    if r120_errs:
        for err in r120_errs:
            print(f"FAIL  {err}", file=sys.stderr)
        return 1

    if args.skip_build:
        print("OK  staged R120 L8 (build skipped by --skip-build)")
        return 0

    # 4. Run delivery/build.py (which also invokes strict delivery/check.py).
    py = sys.executable
    is_draft = bool(args.draft or args.engineering_handoff)
    build_cmd = [py, "-B", str(stage / "delivery/build.py"), "--root", str(stage)]
    if is_draft:
        build_cmd.append("--draft")
    res_build = subprocess.run(build_cmd)
    if res_build.returncode != 0:
        return res_build.returncode

    # 5. Optional portable ZIP creation + relocated verification via delivery/package.py.
    if args.zip_out:
        zip_out = args.zip_out.resolve()
        pkg_cmd = [py, "-B", str(stage / "delivery/package.py"), "create", "--root", str(stage), "--out", str(zip_out)]
        if is_draft:
            pkg_cmd.append("--allow-draft")
        res_pkg = subprocess.run(pkg_cmd)
        if res_pkg.returncode != 0:
            return res_pkg.returncode
        ver_cmd = [py, "-B", str(stage / "delivery/package.py"), "verify", str(zip_out)]
        if not is_draft:
            ver_cmd.append("--release")
        res_ver = subprocess.run(ver_cmd)
        if res_ver.returncode != 0:
            return res_ver.returncode

    return 0


def parse_args(argv=None) -> argparse.Namespace:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--base-hand20", type=Path, required=True, help="Read-only canonical R120 L8 HAND20 source tree (e.g. base256/hand20)")
    ap.add_argument("--stage-out", type=Path, required=True, help="New non-existent output stage directory")
    ap.add_argument("--starting-dist", type=Path, help="Optional verified R120 L8 starting dist/ folder (never pre-R120)")
    ap.add_argument("--source-overlay", type=Path, action="append", help="Optional first-party source overlay (e.g. delivery256/out/hand20)")
    ap.add_argument("--mechanism-dir", type=Path, help="Verified R120 L8 412 bare export -> dist/slim/mechanism/")
    ap.add_argument("--mechanical-dir", type=Path, help="Verified R120 L8 443 Plate export -> dist/slim/mechanical/")
    ap.add_argument("--working-dir", type=Path, help="Verified R120 L8 416 working export -> dist/slim/working/")
    ap.add_argument("--a2-dir", type=Path, help="Verified R120 L8 A2 little-cup trial export -> dist/slim/working_little_relief/")
    ap.add_argument("--balanced-dir", type=Path, help="Verified R120 L8 Seam export -> dist/slim/balanced/")
    ap.add_argument("--organic-dir", type=Path, help="Verified R120 L8 Pearl export -> dist/slim/organic/")
    ap.add_argument("--viewer-4look", type=Path, help="Verified R120 L8 combined 4-look viewer -> dist/viewer/hand20.html")
    ap.add_argument("--working-viewer", type=Path, help="Verified R120 L8 416 working viewer -> dist/working/hand20-working-416.html")
    ap.add_argument("--renders-dir", type=Path, action="append", help="Verified R120 L8 studio renders + .json sidecars -> dist/renders/")
    ap.add_argument("--working-renders-dir", type=Path, help="Verified R120 L8 416 renders + sidecars -> dist/working/renders/")
    ap.add_argument("--working-rig-dir", type=Path, help="Verified R120 L8 rig files (incl. SUMMARY.json) -> dist/working/rig/")
    ap.add_argument("--working-blend", type=Path, help="Verified R120 L8 416 animated rig .blend -> dist/native/hand20_slim_working416_staged_rig.blend")
    ap.add_argument("--working-white-blend", type=Path, help="Verified R120 L8 warm-white 416 .blend -> dist/native/hand20_slim_working416_white.blend")
    ap.add_argument("--working-freecad", type=Path, help="Verified R120 L8 416 FreeCAD pose .FCStd -> dist/native/hand20-slim-working-pose.FCStd")
    ap.add_argument("--yoke-machining-step", type=Path, help="Validated R120 L8 17-4PH H900 yoke STEP -> dist/machining/R120_L8_CMC_yoke_17-4PH_H900_mm.step")
    ap.add_argument("--yoke-surrogate-stl", type=Path, help="Validated UNPOWERED fit-only yoke surrogate STL -> dist/fit-only/R120_L8_CMC_yoke_UNPOWERED_mm.stl")
    ap.add_argument("--yoke-surrogate-3mf", type=Path, help="Optional approved UNPOWERED yoke surrogate .3mf -> dist/fit-only/<name>.3mf (never Kit 8)")
    ap.add_argument("--drawings-dir", type=Path, help="Verified R120 L8 drawings -> dist/drawings/")
    ap.add_argument("--intake-dir", type=Path, help="Verified motor intake pack -> dist/intake/")
    ap.add_argument("--reports-dir", type=Path, help="Verified working reports -> dist/working/reports/")
    ap.add_argument("--validation-dir", type=Path, help="Verified R120 L8 validation reports -> dist/validation/")
    ap.add_argument("--size-check-dir", type=Path, help="Regenerated R120 L8 docs/size-check/ folder")
    ap.add_argument("--print-dir", type=Path, help="Verified v39+ R120 L8 dist/print/ library")
    ap.add_argument("--appendix-dir", type=str, action="append", help="Optional portable fit addendum: NAME=PATH -> dist/appendix/NAME/")
    ap.add_argument("--engineering-handoff", action="store_true", help="Cohesive 416 engineering handoff before skins arrive (runs as --draft, separate from release)")
    ap.add_argument("--draft", action="store_true", help="Build as --draft instead of non-draft release")
    ap.add_argument("--skip-build", action="store_true", help="Only assemble fresh stage and run R120 input guards")
    ap.add_argument("--zip-out", type=Path, help="Optional output .zip path (runs delivery/package.py create + verify)")
    return ap.parse_args(argv)


if __name__ == "__main__":
    raise SystemExit(assemble(parse_args()))
