"""Verify and restore a reviewed print library from an already-extracted release folder.

    python3 delivery/restore_print.py verify  --from /path/to/extracted-release
    python3 delivery/restore_print.py restore --from /path/to/extracted-release --out dist/print

Standard library only. Never extracts ZIP archives, never overwrites an existing
non-empty destination, never follows symlinks, and never launches a slicer.
Enforces SHA256SUMS, MANIFEST.json parity, static safety checks (G-code, named
plater_name, private paths), forbidden historical digests, and current release
size-check / internal-review gates. Both scopes of v40 require catalog verification.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import shutil
import sys
import zipfile
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import check  # noqa: E402
import library  # noqa: E402
from common import HERE, SUMS, sha256, walk  # noqa: E402


def resolve_print_dir(source: Path) -> Path:
    """Accept either an extracted release root (holding dist/print/) or a print-library folder directly."""
    source = source.resolve()
    if (source / "dist/print/MANIFEST.json").is_file():
        return source / "dist/print"
    return source


def _safe_rel(rel: str) -> bool:
    if not isinstance(rel, str) or not rel:
        return False
    p = Path(rel)
    return not p.is_absolute() and ".." not in p.parts


WITHDRAWN_R120L8_KIT_IDS = frozenset({
    "2b-cold-sleeve-form",
    "2e-seam-film-nails",
    "4b-thumb-wire-jig",
    "4d-opposition-wire-jig",
    "8b-plate-palm-covers",
    "8d-thumb-asymmetric-trial",
})
PARTIAL_MANIFEST = "PARTIAL_MANIFEST.json"
ACTIVE_R120L8_YOKE_SURROGATE_BED_STL_SHA256 = "f7120500d7507fb0205cca3103d98373a389c522aad577bd3067085e4c61bf4f"
ACTIVE_R120L8_YOKE_SURROGATE_3MF_SHA256 = "f036c3d5c289eb7e48dde9e9be52238d24522ee79211e1d803defe35871d3482"
ACTIVE_R120L8_PASSIVE_PLATE4_3MF_SHA256 = "c9e3c95b1e3536d3bf110a0dc934c675c5953d9d4806abeb8d91da3a240c4097"
ACTIVE_R120L8_PASSIVE_TIPS_X5_3MF_SHA256 = "16a14050879486b4ee07f51fd95e22fea0598a628ef56d3d4888ec02fad6a9eb"
# Pre-R120-L8 size-check PDFs superseded by size264 (always rejected regardless of library.py state).
EXTRA_FORBIDDEN_R120L8_DIGESTS = {
    "f2f39a6ff6eda637b23ec729781e5d06711db6e9077c95cadc63b18769aa54e5":
        "size-check pre-R120-L8 hand20-size-check-A4.pdf (superseded by size264 R120 L8 A4)",
    "dfc38afb5a969b1eeb2da2ed04c5b52e88844ab99738db09b54790a3aa721977":
        "size-check pre-R120-L8 hand20-size-check-Letter.pdf (superseded by size264 R120 L8 Letter)",
}


def verify_print_dir(
    source: Path,
    hand: Path | None = None,
    *,
    allow_internal_review: bool = False,
) -> tuple[list[str], list[str]]:
    """Verify an already-extracted print library directory. Returns (errors, warnings)."""
    src = resolve_print_dir(source)
    errors: list[str] = []
    warnings: list[str] = []
    if not src.is_dir():
        return [f"source print library folder not found: {src.name}"], warnings

    # 1. Refuse any symlinks anywhere inside the source tree before reading.
    all_entries = sorted(src.rglob("*"))
    for entry in all_entries:
        if entry.is_symlink():
            errors.append(f"{entry.relative_to(src).as_posix()}: symlink refused")
    if errors:
        return errors, warnings

    # 2. Required control files (support PARTIAL_MANIFEST.json only when allow_internal_review=True).
    mf_path = src / library.MANIFEST
    partial_mf_path = src / PARTIAL_MANIFEST
    sums_path = src / SUMS
    index_path = src / "index.html"
    is_partial = (not mf_path.is_file()) and partial_mf_path.is_file()
    if is_partial:
        if not allow_internal_review:
            return [f"{PARTIAL_MANIFEST}: partial staging library is not eligible for release restore"], warnings
        warnings.append(f"{PARTIAL_MANIFEST}: partial staging library (not a complete release)")
        if not sums_path.is_file():
            return [f"missing required file: {SUMS}"], warnings
        try:
            manifest = json.loads(partial_mf_path.read_text(encoding="utf-8"))
        except (OSError, ValueError) as exc:
            return [f"{PARTIAL_MANIFEST} cannot be read ({type(exc).__name__})"], warnings
        if not isinstance(manifest, dict) or manifest.get("status") != "PARTIAL_STAGING_NOT_COMPLETE_RELEASE":
            return [f"{PARTIAL_MANIFEST}: invalid partial staging status"], warnings
    else:
        for req in (mf_path, sums_path, index_path):
            if not req.is_file():
                errors.append(f"missing required file: {req.name}")
        if errors:
            return errors, warnings

        # 3. Parse MANIFEST.json and verify schema + file list parity.
        try:
            manifest = json.loads(mf_path.read_text(encoding="utf-8"))
        except (OSError, ValueError) as exc:
            return [f"{library.MANIFEST} cannot be read ({type(exc).__name__})"], warnings
        if not isinstance(manifest, dict):
            return [f"{library.MANIFEST}: expected an object"], warnings
        if manifest.get("schema") != library.SCHEMA:
            errors.append(f"{library.MANIFEST}: unexpected schema {manifest.get('schema')!r}")
        if not isinstance(manifest.get("held_back", []), list):
            return [f"{library.MANIFEST}: expected a held_back list"], warnings
        if manifest.get("held_back"):
            errors.append(f"{library.MANIFEST}: lists {len(manifest['held_back'])} held-back item(s)")

    # 4. Verify SHA256SUMS (every listed file matches; zero unlisted extras; zero unsafe paths).
    listed: dict[str, str] = {}
    for line in sums_path.read_text(encoding="utf-8").splitlines():
        if not line.strip():
            continue
        if "  " not in line:
            errors.append(f"{SUMS}: malformed line")
            continue
        digest, rel = line.split("  ", 1)
        if not _safe_rel(rel):
            errors.append(f"{SUMS}: unsafe path {rel!r}")
            continue
        listed[rel] = digest
        target = src / rel
        if not target.is_file():
            errors.append(f"missing file listed in {SUMS}: {rel}")
        elif sha256(target) != digest:
            errors.append(f"checksum mismatch ({SUMS}): {rel}")

    actual_files = [p for p in walk(src) if p.is_file()]
    actual_rels = {p.relative_to(src).as_posix() for p in actual_files if p.name != SUMS}
    for extra in sorted(actual_rels - set(listed)):
        errors.append(f"unlisted file not in {SUMS}: {extra}")

    # 5. Verify MANIFEST.json files[] parity (catches manifest drift vs on-disk assets).
    if not isinstance(manifest.get("files", []), list):
        return [f"{library.MANIFEST}: expected a files list"], warnings
    for row in manifest.get("files", []):
        if not isinstance(row, dict):
            errors.append(f"{library.MANIFEST}: invalid file row")
            continue
        rel = row.get("path", "")
        expected = row.get("sha256", "")
        if not _safe_rel(rel):
            errors.append(f"{library.MANIFEST}: unsafe path {rel!r}")
            continue
        target = src / rel
        if not target.is_file():
            errors.append(f"missing file listed in {library.MANIFEST}: {rel}")
        elif sha256(target) != expected:
            errors.append(f"{library.MANIFEST} drift: {rel} hash does not match")

    # 6. Static safety scan (G-code, named plater_name, private paths) + internal links.
    c_errors, c_notes = check.check_contents(src, actual_files)
    errors.extend(c_errors)
    warnings.extend(c_notes)
    broken, _ = check.check_links(src, src, False)
    # Allow the single intentional --home ../index.html link when restored from dist/print/.
    broken = [b for b in broken if "'../index.html'" not in b]
    errors.extend(broken)

    # 7. Reject forbidden historical digests, outdated size-check PDFs (even if renamed), and internal-review markers.
    gate_bucket = warnings if allow_internal_review else errors
    title_str = str(manifest.get("title", ""))
    edition_str = str(manifest.get("edition", ""))
    if (manifest.get("internal_review_only")
            or "internal review" in title_str.lower()
            or "internal review" in edition_str.lower()):
        gate_bucket.append(f"{library.MANIFEST}: marked internal review only (not eligible for release restore)")

    # 7b. Enforce valid R120 L8 kit list (no withdrawn kits) and approved fit-only/machining separation.
    for wkid in sorted(WITHDRAWN_R120L8_KIT_IDS):
        if (src / wkid).exists():
            errors.append(f"{wkid}/: withdrawn R120 L8 kit must not be present")
    if not isinstance(manifest.get("kits", []), list):
        return [f"{library.MANIFEST}: expected a kits list"], warnings
    for krow in manifest.get("kits", []):
        if isinstance(krow, dict) and str(krow.get("id")) in WITHDRAWN_R120L8_KIT_IDS:
            errors.append(f"{library.MANIFEST}: lists withdrawn kit {krow['id']!r}")

    for path in actual_files:
        rel = path.relative_to(src).as_posix()
        digest = sha256(path)
        if digest in library.FORBIDDEN_PART_DIGESTS:
            errors.append(f"{rel}: forbidden historical part ({library.FORBIDDEN_PART_DIGESTS[digest]})")
        if digest in EXTRA_FORBIDDEN_R120L8_DIGESTS:
            errors.append(f"{rel}: forbidden historical part ({EXTRA_FORBIDDEN_R120L8_DIGESTS[digest]})")
        if rel == "2-passive-hand/r120l8-plate4-thumb_PETG_L0.20.3mf" and digest != ACTIVE_R120L8_PASSIVE_PLATE4_3MF_SHA256:
            errors.append(f"{rel}: SHA-256 does not match approved print-review269 Plate 4 ({ACTIVE_R120L8_PASSIVE_PLATE4_3MF_SHA256[:12]})")
        if rel == "2-passive-hand/r120l8-tips-full-x5_PETG_L0.16.3mf" and digest != ACTIVE_R120L8_PASSIVE_TIPS_X5_3MF_SHA256:
            errors.append(f"{rel}: SHA-256 does not match approved print-review269 tips-x5 ({ACTIVE_R120L8_PASSIVE_TIPS_X5_3MF_SHA256[:12]})")
        if rel.startswith("8-slim-powered-parts/") and (
            digest in (
                check.ACTIVE_R120L8_YOKE_SURROGATE_STL_SHA256,
                ACTIVE_R120L8_YOKE_SURROGATE_BED_STL_SHA256,
                ACTIVE_R120L8_YOKE_SURROGATE_3MF_SHA256,
                check.ACTIVE_R120L8_YOKE_MACHINING_STEP_SHA256,
            )
            or "yoke" in path.name.lower()
            or "unpowered" in path.name.lower()
        ):
            errors.append(f"{rel}: fit-only yoke surrogate or machining STEP must never be placed in 8-slim-powered-parts")
        if rel == "fit-only/R120_L8_CMC_yoke_UNPOWERED_mm.stl" and digest != check.ACTIVE_R120L8_YOKE_SURROGATE_STL_SHA256:
            errors.append(f"{rel}: SHA-256 does not match approved UNPOWERED yoke surrogate ({check.ACTIVE_R120L8_YOKE_SURROGATE_STL_SHA256[:12]})")
        if rel == "fit-only/R120_L8_CMC_yoke_UNPOWERED_BED_mm.stl" and digest != ACTIVE_R120L8_YOKE_SURROGATE_BED_STL_SHA256:
            errors.append(f"{rel}: SHA-256 does not match approved UNPOWERED yoke BED STL ({ACTIVE_R120L8_YOKE_SURROGATE_BED_STL_SHA256[:12]})")
        if rel == "fit-only/r120l8-cmc-yoke-unpowered-fit_PETG_L0.16.3mf" and digest != ACTIVE_R120L8_YOKE_SURROGATE_3MF_SHA256:
            errors.append(f"{rel}: SHA-256 does not match approved sliceyoke256 .3mf ({ACTIVE_R120L8_YOKE_SURROGATE_3MF_SHA256[:12]})")
        if rel == "machining/R120_L8_CMC_yoke_17-4PH_H900_mm.step" and digest != check.ACTIVE_R120L8_YOKE_MACHINING_STEP_SHA256:
            errors.append(f"{rel}: SHA-256 does not match approved R120 L8 machining STEP ({check.ACTIVE_R120L8_YOKE_MACHINING_STEP_SHA256[:12]})")
        if rel.lower().endswith(".pdf") and digest in check.NON_RELEASE_SIZE_CHECK_DIGESTS:
            gate_bucket.append(f"{rel}: {check.NON_RELEASE_SIZE_CHECK_DIGESTS[digest]}")
        elif rel.lower().endswith(".zip"):
            try:
                with zipfile.ZipFile(path, "r") as zf:
                    for member in zf.namelist():
                        if member.lower().endswith(".pdf"):
                            m_sha = hashlib.sha256(zf.read(member)).hexdigest()
                            if m_sha in check.NON_RELEASE_SIZE_CHECK_DIGESTS:
                                gate_bucket.append(
                                    f"{rel}!{member}: {check.NON_RELEASE_SIZE_CHECK_DIGESTS[m_sha]}"
                                )
            except (zipfile.BadZipFile, OSError):
                pass

    # 8. If --hand is provided and has canonical docs/size-check/*.pdf, verify packaged size-check/*.pdf matches.
    if hand is not None:
        docs_sc = hand.resolve() / "docs/size-check"
        pack_sc = src / "size-check"
        canonical = {p.name: p for p in sorted(docs_sc.glob("*.pdf"))} if docs_sc.is_dir() else {}
        packaged = {p.name: p for p in sorted(pack_sc.glob("*.pdf"))} if pack_sc.is_dir() else {}
        if canonical and packaged:
            for name, c_path in sorted(canonical.items()):
                p_path = packaged.get(name)
                if not p_path:
                    errors.append(f"size-check/{name} missing (canonical docs/size-check/{name} exists)")
                elif sha256(p_path) != sha256(c_path):
                    errors.append(f"size-check/{name} differs from canonical docs/size-check/{name}")
            for name in sorted(set(packaged) - set(canonical)):
                errors.append(f"size-check/{name} has no canonical match in docs/size-check/")

    # 9. A true v40 release needs the same catalog checks even for internal review.
    errors.extend(check.check_print_release(src, manifest))
    return errors, warnings


def restore_print_dir(
    source: Path,
    dest: Path,
    hand: Path | None = None,
    *,
    allow_internal_review: bool = False,
) -> tuple[list[str], list[str]]:
    """Verify and atomically copy an extracted print library into an empty/new destination."""
    src = resolve_print_dir(source)
    dest = dest.resolve()
    if dest.exists():
        if not dest.is_dir() or any(dest.iterdir()):
            return [f"destination already exists and is not empty: {dest.name}"], []
    if src == dest or src in dest.parents or dest in src.parents:
        return ["destination overlaps source directory"], []

    errors, warnings = verify_print_dir(src, hand=hand, allow_internal_review=allow_internal_review)
    if errors:
        return errors, warnings

    staging = dest.with_name(dest.name + ".restore-tmp")
    if staging.exists():
        return [f"temporary staging path already exists, remove it first: {staging.name}"], warnings
    staging.parent.mkdir(parents=True, exist_ok=True)
    staging.mkdir()
    try:
        for file in walk(src):
            if file.is_symlink():
                raise OSError(f"symlink appeared during copy: {file.name}")
            rel = file.relative_to(src)
            out_file = staging / rel
            out_file.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(file, out_file)
        post_errors, _ = verify_print_dir(staging, hand=hand, allow_internal_review=allow_internal_review)
        if post_errors:
            shutil.rmtree(staging)
            return post_errors, warnings
        if dest.exists():
            dest.rmdir()
        staging.rename(dest)
    except BaseException:
        if staging.exists():
            shutil.rmtree(staging)
        raise
    return [], warnings


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest="cmd", required=True)
    for name in ("verify", "restore"):
        sp = sub.add_parser(name)
        sp.add_argument("--from", dest="source", type=Path, required=True,
                        help="already-extracted release root (holding dist/print/) or print-library folder")
        sp.add_argument("--hand", type=Path, default=None,
                        help="optional hands/hand20 checkout to cross-check canonical docs/size-check/*.pdf")
        sp.add_argument("--allow-internal-review", action="store_true",
                        help="allow outdated size-check p4 or internal-review libraries with warnings")
        if name == "restore":
            sp.add_argument("--out", type=Path, required=True,
                            help="new or empty destination directory (e.g. hands/hand20/dist/print)")
    args = parser.parse_args(argv)

    if args.cmd == "verify":
        errors, warnings = verify_print_dir(
            args.source, hand=args.hand, allow_internal_review=args.allow_internal_review
        )
    else:
        errors, warnings = restore_print_dir(
            args.source, args.out, hand=args.hand, allow_internal_review=args.allow_internal_review
        )
    for w in warnings:
        print("WARN ", w)
    for e in errors:
        print("FAIL ", e)
    if errors:
        print(f"refused: {len(errors)} error(s), {len(warnings)} warning(s)")
        return 1
    if args.cmd == "verify":
        print(f"verified OK ({len(warnings)} warning(s))")
    else:
        print(f"restored OK -> {args.out.name}/ ({len(warnings)} warning(s))")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
