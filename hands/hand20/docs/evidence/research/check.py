#!/usr/bin/env python3
"""Read-only header, link, portability, and CSV validator for HAND20 research docs."""

from __future__ import annotations

import csv
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent
EXPECTED_CSV_HEADER = [
    "source_id",
    "title",
    "url",
    "locator",
    "revision",
    "accessed",
    "sha256",
    "status",
]

FORBIDDEN_PATTERNS = [
    (r"/Users/", "local macOS user path"),
    (r"/tmp/", "local temp path"),
    (r"file://", "file URI"),
    (r"\.cache/", "local cache path"),
    (r"research-hold", "internal staging folder"),
    (r"release13", "internal snapshot name"),
    (r"\bhandoff\b", "internal workflow term"),
    (r"\bsub-?agent\b", "agent reference"),
    (r"\bopus\b", "model/role name"),
    (r"\bworker\b", "internal role name"),
    (r"\btimed?\s*out\b|\btimeout\b", "timeout reference"),
    (r"private scratch", "internal scratch reference"),
    (r"internal cache", "internal cache reference"),
]

REF_DEF_RE = re.compile(r"^\[([^\]]+)\]:\s*(\S+)\s*$")
INLINE_LINK_RE = re.compile(r"!?\[([^\]]*)\]\(([^)\s]+)(?:\s+\"[^\"]*\")?\)")
REF_USE_RE = re.compile(r"\[([^\]]+)\]\[([^\]]*)\]")
NAKED_URL_RE = re.compile(r"https?://\S+")
SHA256_RE = re.compile(r"^[0-9a-f]{64}$")
DATE_RE = re.compile(r"^\d{4}-\d{2}-\d{2}$")


def check_forbidden(text: str, rel: str, errors: list[str]) -> None:
    for pat, label in FORBIDDEN_PATTERNS:
        m = re.search(pat, text, re.IGNORECASE)
        if m:
            errors.append(f"{rel}: forbidden {label} ({m.group(0)!r})")


def check_markdown(path: Path, errors: list[str]) -> int:
    rel = str(path.relative_to(ROOT))
    text = path.read_text(encoding="utf-8")
    lines = text.splitlines()
    check_forbidden(text, rel, errors)

    if not lines or not lines[0].startswith("# "):
        errors.append(f"{rel}: missing top-level '# ' H1 heading on line 1")

    ref_defs: dict[str, str] = {}
    in_code = False
    link_count = 0

    for idx, line in enumerate(lines, start=1):
        if line.strip().startswith("```"):
            in_code = not in_code
            continue
        if in_code:
            continue

        m_ref = REF_DEF_RE.match(line)
        if m_ref:
            key, target = m_ref.group(1), m_ref.group(2)
            ref_defs[key] = target
            link_count += 1
            if not target.startswith(("http://", "https://")):
                resolved = (path.parent / target.split("#", 1)[0]).resolve()
                if not resolved.exists():
                    errors.append(f"{rel}:{idx}: broken reference target {target!r}")
            continue

        # Check inline links
        for m in INLINE_LINK_RE.finditer(line):
            target = m.group(2)
            link_count += 1
            if target.startswith(("http://", "https://", "mailto:")):
                continue
            target_path = target.split("#", 1)[0]
            if not target_path:
                continue
            resolved = (path.parent / target_path).resolve()
            if not resolved.exists():
                errors.append(f"{rel}:{idx}: broken relative link {target!r}")

        # Strip markdown inline links and check for naked URLs
        stripped = INLINE_LINK_RE.sub("", line)
        for m in NAKED_URL_RE.finditer(stripped):
            errors.append(f"{rel}:{idx}: naked URL in prose ({m.group(0)})")

    # Verify all reference-style links resolve to definitions
    in_code = False
    for idx, line in enumerate(lines, start=1):
        if line.strip().startswith("```"):
            in_code = not in_code
            continue
        if in_code or REF_DEF_RE.match(line):
            continue
        for m in REF_USE_RE.finditer(line):
            key = m.group(2) or m.group(1)
            if key not in ref_defs:
                errors.append(f"{rel}:{idx}: undefined reference link [{key}]")

    return link_count


def check_csv(path: Path, errors: list[str]) -> int:
    rel = str(path.relative_to(ROOT))
    text = path.read_text(encoding="utf-8")
    check_forbidden(text, rel, errors)

    with path.open(newline="", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        if reader.fieldnames != EXPECTED_CSV_HEADER:
            errors.append(f"{rel}: unexpected header {reader.fieldnames}")
            return 0
        seen_ids: set[str] = set()
        count = 0
        for row_num, row in enumerate(reader, start=2):
            count += 1
            if None in row or any(v is None for v in row.values()):
                errors.append(f"{rel}:{row_num}: malformed column count")
                continue
            sid = row["source_id"].strip()
            if not sid:
                errors.append(f"{rel}:{row_num}: empty source_id")
            elif sid in seen_ids:
                errors.append(f"{rel}:{row_num}: duplicate source_id {sid!r}")
            seen_ids.add(sid)

            url = row["url"].strip()
            if not url.startswith(("http://", "https://")) or " " in url:
                errors.append(f"{rel}:{row_num}: invalid URL {url!r}")

            acc = row["accessed"].strip()
            if not DATE_RE.match(acc):
                errors.append(f"{rel}:{row_num}: invalid accessed date {acc!r}")

            sha = row["sha256"].strip()
            if sha and sha != "N/A" and not SHA256_RE.match(sha):
                errors.append(f"{rel}:{row_num}: invalid sha256 {sha!r}")

    return count


def main() -> int:
    errors: list[str] = []
    md_files = sorted(ROOT.glob("*.md"))
    csv_files = sorted((ROOT / "sources").glob("*.csv"))

    total_links = 0
    for md in md_files:
        total_links += check_markdown(md, errors)

    total_rows = 0
    for cf in csv_files:
        total_rows += check_csv(cf, errors)

    if errors:
        print(f"FAILED ({len(errors)} issue(s)):", file=sys.stderr)
        for e in errors:
            print(f"  - {e}", file=sys.stderr)
        return 1

    print(
        f"OK: {len(md_files)} markdown files ({total_links} links), "
        f"{len(csv_files)} CSV files ({total_rows} source rows), 0 issues."
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
