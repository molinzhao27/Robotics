"""Build and verify a portable HAND20 delivery ZIP with relocated-root checks.

    python3 delivery/package.py create --root HAND20 --out ARCHIVE.zip
    python3 delivery/package.py create --root HAND20 --out ARCHIVE.zip --allow-draft
    python3 delivery/package.py verify ARCHIVE.zip [--release]

Packages dist/ plus ONLY the linked sibling files listed in dist/inventory.json
(docs/, verification/, hardware/, slim/, etc. as siblings of dist/ under one
root folder). Never ships caches, symlinks, G-code, private paths, or raw
vendor/attachment directories. Never marks a draft as a release.

Standard library only, Python 3.9+.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import os
import posixpath
import re
import shutil
import stat
import sys
import tempfile
import zipfile
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import check  # noqa: E402
from common import HERE, INDEX, INVENTORY, SUMS, ignored, load_config, sha256  # noqa: E402

SCHEMA = "hand20.package.v1"
MANIFEST = "PACKAGE.json"
PKG_SUMS = "PACKAGE.SHA256SUMS"
ZIP_EPOCH = (1980, 1, 1, 0, 0, 0)
FORBIDDEN_PARTS = {"attachments", "vendor-raw", "personal", ".git", ".venv", "node_modules", ".work", "logs", "scratch"}
LIGHTWEIGHT_EXTS = {
    ".md", ".json", ".csv", ".svg", ".txt", ".py", ".pdf", ".png", ".jpg", ".jpeg", ".webp",
    ".kicad_pcb", ".kicad_sch", ".step",
}
MAX_TRANSITIVE_BYTES = 2 * 1024 * 1024
MD_LINK_FULL = re.compile(r"(?<!!)\[([^\]]+)\]\(\s*<?([^)\s>]+)>?(?:\s+\"[^\"]*\")?\s*\)")


def _rewrite_external_precedent_links(root: Path, guide: Path, text: str) -> str:
    """Rewrite personal/ or out-of-root links in portable copies to plain text (source repo untouched)."""
    def repl(match: re.Match) -> str:
        label, url = match.group(1), match.group(2)
        if url.startswith(("http:", "https:", "mailto:", "#")):
            return match.group(0)
        plain = url.split("#", 1)[0].split("?", 1)[0]
        parts = {p.lower() for p in Path(plain).parts}
        _, fault = check.resolve(url, guide, root)
        if "personal" in parts or fault == "points outside the HAND20 folder":
            return f"{label} (external precedent, not bundled)"
        return match.group(0)

    return MD_LINK_FULL.sub(repl, text)


def _transitive_doc_links(root: Path, initial_rels: list[str]) -> list[str]:
    """Pull lightweight files referenced by linked Markdown guides so relocated guides stay clickable."""
    found: set[str] = set(initial_rels)
    queue: list[str] = [r for r in initial_rels if r.lower().endswith(".md") and not r.startswith("dist/")]
    scanned: set[str] = set()
    while queue:
        rel = queue.pop()
        if rel in scanned:
            continue
        scanned.add(rel)
        guide = root / rel
        if not guide.is_file():
            continue
        text = guide.read_text(encoding="utf-8", errors="replace")
        for url in check.MARKDOWN_LINK.findall(text):
            if url.startswith(("http:", "https:", "mailto:", "#")):
                continue
            target, fault = check.resolve(url, guide, root)
            if fault or target is None or not target.is_file() or target.is_symlink():
                continue
            t_rel = target.relative_to(root).as_posix()
            if t_rel in found or t_rel.startswith("dist/"):
                continue
            if forbidden_reason(t_rel):
                continue
            if target.suffix.lower() not in LIGHTWEIGHT_EXTS or target.stat().st_size > MAX_TRANSITIVE_BYTES:
                continue
            found.add(t_rel)
            if t_rel.lower().endswith(".md"):
                queue.append(t_rel)
    return sorted(found - set(initial_rels))


def is_draft(dist: Path) -> bool:
    index = dist / INDEX
    if not index.is_file():
        return True
    return '<details class="draft">' in index.read_text(encoding="utf-8", errors="replace")


def forbidden_reason(rel: str) -> str | None:
    parts = Path(rel).parts
    if not parts or rel.startswith("/") or ".." in parts:
        return "unsafe relative path"
    if ignored(Path(rel)):
        return "cache or Finder litter"
    lower_parts = {p.lower() for p in parts}
    if FORBIDDEN_PARTS & lower_parts:
        return "forbidden proprietary, personal, or environment folder"
    lower = rel.lower()
    if lower.endswith(check.GCODE) or ".gcode." in lower:
        return "G-code must not ship"
    return None


def collect(root: Path, config: dict) -> tuple[list[tuple[str, Path]], list[str]]:
    """Return ([(rel_posix, abs_path), ...], errors) for the curated portable subset."""
    root = root.resolve()
    dist = root / "dist"
    if (not config.get("source_links", True) and config.get("profile") == "slim"
            and (root / config.get("variants", "dist/slim")).is_dir()):
        return [], ["R120 L8 portable CAD package requires source_links=true to retain canonical profile/wire evidence; standalone HTML remains browseable"]
    errors, _ = check.check(root, config, sums=True)
    if errors:
        return [], errors
    inv_path = dist / INVENTORY
    inv = json.loads(inv_path.read_text(encoding="utf-8"))
    if inv.get("schema") != "hand20.inventory.v1":
        return [], [f"dist/{INVENTORY} is not hand20.inventory.v1"]

    rels: list[str] = []
    for row in inv.get("files", []):
        rels.append(f"dist/{row['path']}")
    rels.append(f"dist/{INVENTORY}")
    rels.append(f"dist/{SUMS}")
    if config.get("source_links", True):
        outside = [row["path"] for row in inv.get("linked_outside_dist", [])]
        rels.extend(outside)
        extra = _transitive_doc_links(root, outside)
        if extra:
            extra_paths = [root / r for r in extra]
            extra_faults, _ = check.check_contents(root, extra_paths)
            if extra_faults:
                return [], extra_faults
            rels.extend(extra)

    seen: set[str] = set()
    items: list[tuple[str, Path]] = []
    bad: list[str] = []
    for rel in sorted(rels):
        norm = posixpath.normpath(rel)
        if norm in seen:
            continue
        seen.add(norm)
        reason = forbidden_reason(norm)
        if reason:
            bad.append(f"{norm}: {reason}")
            continue
        path = root / norm
        if path.is_symlink():
            bad.append(f"{norm}: symlink must not ship")
            continue
        if not path.is_file():
            bad.append(f"{norm}: missing file")
            continue
        if root not in path.resolve().parents:
            bad.append(f"{norm}: resolves outside HAND20 root")
            continue
        items.append((norm, path))
    return items, bad


def _zipinfo(arcname: str) -> zipfile.ZipInfo:
    info = zipfile.ZipInfo(arcname, date_time=ZIP_EPOCH)
    info.compress_type = zipfile.ZIP_DEFLATED
    info.external_attr = 0o100644 << 16
    return info


def _working_metadata(root: Path, config: dict) -> dict | None:
    """Derive package metadata from the included working-hand proof, not a claim."""
    wh_dir = root / (config.get("working_hand") or {}).get("folder", "dist/slim/working")
    wh_proof_path = wh_dir / "working_hand.json"
    if not wh_proof_path.is_file():
        return None
    wh_proof = json.loads(wh_proof_path.read_text(encoding="utf-8"))
    if not isinstance(wh_proof, dict) or not isinstance(wh_proof.get("parents") or {}, dict):
        raise ValueError("working_hand.json must contain an object with parent metadata")
    return {
        "variant": wh_proof.get("variant"),
        "parts": wh_proof.get("parts"),
        "manifest_sha256": wh_proof.get("manifest_sha256"),
        "bare_manifest_sha256": (wh_proof.get("parents") or {}).get("bare_manifest_sha256"),
        "plate_manifest_sha256": (wh_proof.get("parents") or {}).get("plate_manifest_sha256"),
    }


def create(root: Path, out: Path, config: dict, allow_draft: bool = False, root_name: str = "hand20") -> tuple[bool, dict, list[str]]:
    """Create a deterministic portable zip archive. Never marks a draft as a release."""
    root = root.resolve()
    out = out.resolve()
    dist = root / "dist"
    if not root_name or "/" in root_name or "\\" in root_name or root_name in (".", ".."):
        return False, {}, [f"invalid root_name {root_name!r}"]
    draft = is_draft(dist)
    if draft and not allow_draft:
        return False, {}, ["dist/index.html is a draft, not a release (pass --allow-draft for a draft test archive)"]
    items, errors = collect(root, config)
    if errors:
        return False, {}, errors

    overrides: dict[str, bytes] = {}
    for rel, path in items:
        if rel.lower().endswith(".md") and not rel.startswith("dist/"):
            orig = path.read_text(encoding="utf-8", errors="replace")
            rewritten = _rewrite_external_precedent_links(root, path, orig)
            if rewritten != orig:
                overrides[rel] = rewritten.encode("utf-8")

    if overrides:
        # Keep dist/inventory.json and dist/SHA256SUMS consistent inside the portable copy only.
        inv_rel = f"dist/{INVENTORY}"
        sums_rel = f"dist/{SUMS}"
        inv_data = json.loads((dist / INVENTORY).read_text(encoding="utf-8"))
        changed_inv = False
        for row in inv_data.get("linked_outside_dist", []):
            if row["path"] in overrides:
                blob = overrides[row["path"]]
                row["bytes"] = len(blob)
                row["sha256"] = hashlib.sha256(blob).hexdigest()
                changed_inv = True
        if changed_inv:
            inv_bytes = check.inventory_text(inv_data).encode("utf-8")
            overrides[inv_rel] = inv_bytes
            inv_sha = hashlib.sha256(inv_bytes).hexdigest()
            sums_rows = []
            for line in (dist / SUMS).read_text(encoding="utf-8").splitlines():
                digest, name = line.split("  ", 1)
                sums_rows.append(f"{inv_sha if name == INVENTORY else digest}  {name}\n")
            overrides[sums_rel] = "".join(sums_rows).encode("utf-8")

    records = []
    for rel, path in items:
        if rel in overrides:
            blob = overrides[rel]
            records.append({"path": rel, "bytes": len(blob), "sha256": hashlib.sha256(blob).hexdigest()})
        else:
            records.append({"path": rel, "bytes": path.stat().st_size, "sha256": sha256(path)})

    working_meta = _working_metadata(root, config)
    manifest = {
        "schema": SCHEMA,
        "draft": draft,
        "source_links": bool(config.get("source_links", True)),
        "root_name": root_name,
        "file_count": len(records),
        "total_bytes": sum(r["bytes"] for r in records),
        "files": records,
    }
    if working_meta is not None:
        manifest["working_hand"] = working_meta
    manifest_bytes = (json.dumps(manifest, indent=1, sort_keys=True, ensure_ascii=False) + "\n").encode("utf-8")
    manifest_sha = hashlib.sha256(manifest_bytes).hexdigest()
    sums_lines = [f"{r['sha256']}  {r['path']}\n" for r in records] + [f"{manifest_sha}  {MANIFEST}\n"]
    sums_bytes = "".join(sorted(sums_lines, key=lambda line: line.split("  ", 1)[1])).encode("utf-8")

    out.parent.mkdir(parents=True, exist_ok=True)
    tmp = out.with_name(out.name + ".tmp")
    try:
        with zipfile.ZipFile(tmp, "w", compression=zipfile.ZIP_DEFLATED, compresslevel=6, allowZip64=True) as zf:
            for rel, path in items:
                info = _zipinfo(f"{root_name}/{rel}")
                if rel in overrides:
                    zf.writestr(info, overrides[rel])
                else:
                    with path.open("rb") as src, zf.open(info, "w", force_zip64=path.stat().st_size >= (1 << 31)) as dst:
                        shutil.copyfileobj(src, dst, 1 << 20)
            zf.writestr(_zipinfo(f"{root_name}/{MANIFEST}"), manifest_bytes)
            zf.writestr(_zipinfo(f"{root_name}/{PKG_SUMS}"), sums_bytes)
        os.replace(tmp, out)
    except BaseException:
        tmp.unlink(missing_ok=True)
        raise
    return True, manifest, []


def verify(archive_path: Path, config: dict, require_release: bool = False) -> tuple[bool, dict, list[str], list[str]]:
    """Extract archive into a relocated temp folder and run full offline verification."""
    archive_path = archive_path.resolve()
    if not archive_path.is_file():
        return False, {}, [f"{archive_path.name}: archive is missing"], []

    errors: list[str] = []
    notes: list[str] = []
    manifest: dict = {}

    try:
        with zipfile.ZipFile(archive_path, "r") as zf:
            infos = zf.infolist()
            if not infos:
                return False, {}, ["archive is empty"], []
            seen: set[str] = set()
            roots: set[str] = set()
            for info in infos:
                name = info.filename
                if name in seen:
                    errors.append(f"{name}: duplicate zip entry")
                seen.add(name)
                if info.is_dir():
                    continue
                mode = (info.external_attr >> 16) & 0o170000
                if mode == stat.S_IFLNK:
                    errors.append(f"{name}: symlink entry inside zip")
                parts = Path(name).parts
                if not parts or name.startswith("/") or ".." in parts:
                    errors.append(f"{name}: unsafe zip member path")
                    continue
                roots.add(parts[0])
                if len(parts) < 2:
                    errors.append(f"{name}: file sits outside root folder")
                    continue
                rel = "/".join(parts[1:])
                if rel not in (MANIFEST, PKG_SUMS):
                    reason = forbidden_reason(rel)
                    if reason:
                        errors.append(f"{name}: {reason}")
            if len(roots) != 1:
                errors.append(f"archive must have exactly one root folder, found {sorted(roots)}")
            if errors:
                return False, {}, errors, notes

            root_name = next(iter(roots))
            with tempfile.TemporaryDirectory(prefix="hand20-reloc-") as tmp:
                base = Path(tmp).resolve()
                for info in infos:
                    if info.is_dir():
                        continue
                    dest = (base / info.filename).resolve()
                    if base not in dest.parents:
                        errors.append(f"{info.filename}: escapes extraction directory")
                        continue
                    dest.parent.mkdir(parents=True, exist_ok=True)
                    with zf.open(info, "r") as src, dest.open("wb") as dst:
                        shutil.copyfileobj(src, dst, 1 << 20)

                relocated = base / root_name
                m_path = relocated / MANIFEST
                s_path = relocated / PKG_SUMS
                if not m_path.is_file() or not s_path.is_file():
                    return False, {}, [f"{MANIFEST} or {PKG_SUMS} is missing from archive"], notes

                manifest = json.loads(m_path.read_text(encoding="utf-8"))
                if not isinstance(manifest, dict):
                    return False, {}, [f"{MANIFEST} must be an object"], notes
                for flag in ("draft", "source_links"):
                    if type(manifest.get(flag)) is not bool:
                        errors.append(f"{MANIFEST} {flag} must be a boolean")
                if manifest.get("schema") != SCHEMA:
                    errors.append(f"{MANIFEST} schema is not {SCHEMA}")
                if manifest.get("root_name") != root_name:
                    errors.append(f"{MANIFEST} root_name does not match {root_name}")

                listed = dict(reversed(line.split("  ", 1)) for line in s_path.read_text(encoding="utf-8").splitlines())
                actual: dict[str, str] = {}
                for path in sorted(relocated.rglob("*")):
                    if path.is_file():
                        rel = path.relative_to(relocated).as_posix()
                        if rel != PKG_SUMS:
                            actual[rel] = sha256(path)
                for rel in sorted(listed.keys() | actual.keys()):
                    if listed.get(rel) != actual.get(rel):
                        state = "not listed" if rel not in listed else "missing" if rel not in actual else "changed"
                        errors.append(f"{rel}: {state} vs {PKG_SUMS}")

                # The archive checksum file and its human-facing manifest must agree.
                # This verifies consistency, not the identity of an external signer.
                expected_records = [
                    {"path": rel, "bytes": (relocated / rel).stat().st_size, "sha256": digest}
                    for rel, digest in sorted(actual.items()) if rel != MANIFEST
                ]
                if manifest.get("files") != expected_records:
                    errors.append(f"{MANIFEST} files disagree with the extracted payload")
                if type(manifest.get("file_count")) is not int or manifest["file_count"] != len(expected_records):
                    errors.append(f"{MANIFEST} file_count disagrees with the extracted payload")
                expected_bytes = sum(row["bytes"] for row in expected_records)
                if type(manifest.get("total_bytes")) is not int or manifest["total_bytes"] != expected_bytes:
                    errors.append(f"{MANIFEST} total_bytes disagrees with the extracted payload")
                if manifest.get("working_hand") != _working_metadata(relocated, config):
                    errors.append(f"{MANIFEST} working_hand disagrees with the included proof")

                check_cfg = dict(config, source_links=bool(manifest.get("source_links", True)))
                check_errors, check_notes = check.check(relocated, check_cfg, sums=True)
                errors.extend(check_errors)
                notes.extend(check_notes)

                draft_page = is_draft(relocated / "dist")
                if bool(manifest.get("draft")) != draft_page:
                    errors.append(f"{MANIFEST} draft flag disagrees with dist/{INDEX}")
                if require_release and (manifest.get("draft") or draft_page):
                    errors.append("archive is a draft, not a release")
    except (zipfile.BadZipFile, OSError, ValueError, KeyError) as error:
        return False, {}, [f"{archive_path.name}: cannot be verified ({type(error).__name__}: {error})"], notes

    return not errors, manifest, errors, notes


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest="cmd", required=True)

    p_create = sub.add_parser("create", help="create a portable HAND20 zip archive")
    p_create.add_argument("--root", type=Path, default=HERE.parent, help="HAND20 folder holding dist/")
    p_create.add_argument("--out", type=Path, required=True, help="output .zip path")
    p_create.add_argument("--config", type=Path)
    p_create.add_argument("--root-name", default="hand20", help="top-level folder name inside the zip")
    p_create.add_argument("--allow-draft", action="store_true", help="allow packaging a --draft build (marked draft)")

    p_verify = sub.add_parser("verify", help="extract a zip to a relocated temp folder and verify it")
    p_verify.add_argument("archive", type=Path, help=".zip archive to verify")
    p_verify.add_argument("--config", type=Path)
    p_verify.add_argument("--release", action="store_true", help="fail if the archive is a draft")

    args = parser.parse_args(argv)
    config = load_config(args.config)
    if args.cmd == "create":
        ok, manifest, errors = create(args.root, args.out, config, allow_draft=args.allow_draft, root_name=args.root_name)
        for error in errors:
            print("FAIL ", error)
        if ok:
            kind = "DRAFT" if manifest["draft"] else "RELEASE"
            print(f"{kind} packaged: {args.out.name}, {manifest['file_count']} files, {manifest['total_bytes']} bytes")
            return 0
        print("not packaged")
        return 1

    ok, manifest, errors, notes = verify(args.archive, config, require_release=args.release)
    for note in notes:
        print("note ", note)
    for error in errors:
        print("FAIL ", error)
    if ok:
        kind = "DRAFT" if manifest.get("draft") else "RELEASE"
        print(f"OK ({kind}): {args.archive.name}, {manifest.get('file_count', 0)} files, {len(notes)} notes")
        return 0
    print(f"FAILED: {len(errors)} errors, {len(notes)} notes")
    return 1


if __name__ == "__main__":
    sys.exit(main())
