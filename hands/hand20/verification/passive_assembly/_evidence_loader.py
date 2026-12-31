"""Portable source-relative evidence loader & integrity validator for `verification/passive_assembly`.

Resolution order:
  1. Explicit environment variable (`env_var`): MUST exist, parse as valid JSON, match `expected_schema`,
     and contain zero host/workstation paths (`/home/`, `/Users/`, `/mnt/rw/`). Missing or invalid explicit
     paths ALWAYS fail (never skipped).
  2. Bundled source-relative real evidence (`evidence/<filename>` alongside this module): verified against
     `evidence/MANIFEST.sha256` before returning.
  3. If neither explicit env var nor bundled evidence file is present: skips cleanly via `pytest.skip` with
     an exact reproduction command (never fakes pass, never crashes with FileNotFoundError on `../../out`).
"""
from __future__ import annotations

import hashlib
import json
import os
from pathlib import Path
from typing import Any

import pytest

EVIDENCE_DIR = Path(__file__).resolve().parent / 'evidence'
MANIFEST_PATH = EVIDENCE_DIR / 'MANIFEST.sha256'
FORBIDDEN_HOST_PREFIXES = ('/Users/', '/home/', '/mnt/rw/')


def _manifest_hashes() -> dict[str, str]:
    if not MANIFEST_PATH.is_file():
        return {}
    out: dict[str, str] = {}
    for line in MANIFEST_PATH.read_text(encoding='utf-8').splitlines():
        line = line.strip()
        if not line:
            continue
        parts = line.split()
        if len(parts) >= 2:
            out[parts[1].lstrip('*')] = parts[0].lower()
    return out


def load_and_check_report(
    path: Path,
    *,
    expected_schema: str,
    verify_manifest: bool = False,
) -> dict[str, Any]:
    """Read, parse, privacy-check, and schema-check a single passive_assembly JSON report."""
    if not path.is_file():
        raise FileNotFoundError(f'Passive assembly report not found: {path}')

    raw_bytes = path.read_bytes()
    if verify_manifest:
        expected = _manifest_hashes().get(path.name)
        assert expected is not None, f'{path.name} missing from evidence/MANIFEST.sha256'
        actual = hashlib.sha256(raw_bytes).hexdigest()
        assert actual == expected, f'SHA-256 mismatch for {path.name}: got {actual}, expected {expected}'

    txt = raw_bytes.decode('utf-8')
    for bad in FORBIDDEN_HOST_PREFIXES:
        assert bad not in txt, f'Forbidden host path prefix {bad!r} leaked in {path.name}'

    try:
        rep = json.loads(txt)
    except json.JSONDecodeError as exc:
        raise AssertionError(f'Malformed JSON in {path.name}: {exc}') from exc

    assert isinstance(rep, dict), f'Report root in {path.name} must be a JSON object'
    got_schema = rep.get('schema')
    assert got_schema == expected_schema, (
        f'Swapped or wrong report schema in {path.name}: got {got_schema!r}, expected {expected_schema!r}'
    )
    return rep


def resolve_report(
    env_var: str,
    filename: str,
    *,
    expected_schema: str,
    reproduce_cmd: str,
) -> dict[str, Any]:
    """Load report from explicit env var (fail if missing/bad) or bundled `evidence/` (skip if absent)."""
    explicit = os.environ.get(env_var)
    if explicit:
        return load_and_check_report(Path(explicit), expected_schema=expected_schema, verify_manifest=False)

    bundled = EVIDENCE_DIR / filename
    if bundled.is_file():
        return load_and_check_report(bundled, expected_schema=expected_schema, verify_manifest=True)

    pytest.skip(
        f'Optional bundled evidence {filename} not present and {env_var} not set. '
        f'Regenerate with: {reproduce_cmd}'
    )
