"""Fail-closed verification tests for `white244` warm-white structural finish."""
from __future__ import annotations

import json
import os
import struct
import sys
from pathlib import Path

import pytest

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import role_map  # noqa: E402


def _png_size(path: Path) -> tuple[int, int]:
    data = path.read_bytes()
    assert data[:8] == b"\x89PNG\r\n\x1a\n", f"Not a PNG: {path.name}"
    w, h = struct.unpack(">II", data[16:24])
    return w, h


def test_role_map_self_consistent() -> None:
    assert len(role_map.EXISTING_FINGERTIP_WHITE) == 5
    assert len(role_map.STRUCTURAL_WARM_WHITE) == 40
    assert len(role_map.ALL_WARM_WHITE) == 45
    assert not (role_map.EXISTING_FINGERTIP_WHITE & role_map.STRUCTURAL_WARM_WHITE)
    for n in role_map.EXISTING_FINGERTIP_WHITE:
        assert role_map.classify_part_name(n)[0] == "fingertip_white_existing"
    for n in role_map.STRUCTURAL_WARM_WHITE:
        assert role_map.classify_part_name(n)[0] == "structural_to_white"
    with pytest.raises(ValueError):
        role_map.classify_part_name("unknown_mystery_part_xyz")


def test_audit_and_zero_host_path_leaks() -> None:
    audit_env = os.environ.get("WHITE244_AUDIT")
    if not audit_env:
        pytest.skip("WHITE244_AUDIT not set")
    p = Path(audit_env)
    raw = p.read_text(encoding="utf-8")
    for bad in ("/home/", "/Users/", "/mnt/rw/", "/tmp/"):
        assert bad not in raw, f"Host path leak {bad!r} in {p.name}"
    rep = json.loads(raw)
    assert rep["role_audit"]["ok"] is True
    assert rep["role_audit"]["total_parts"] == 416
    assert rep["role_audit"]["warm_white_total"] == 45
    assert rep["role_audit"]["kept_original_total"] == 371
    assert rep["role_audit"]["missing_expected_white"] == []
    assert rep["role_audit"]["unowned_parts"] == []
    gi = rep["geometry_integrity"]
    assert gi["parts_checked"] == 416
    assert gi["vertex_hash_mismatches"] == 0
    assert gi["max_world_matrix_delta"] == 0.0
    assert gi["cad_transforms_unchanged"] is True


def test_rendered_outputs_resolution() -> None:
    out_env = os.environ.get("WHITE244_OUT")
    if not out_env:
        pytest.skip("WHITE244_OUT not set")
    out = Path(out_env)
    prev = out / "preview.png"
    assert prev.is_file(), "Missing preview.png"
    w, h = _png_size(prev)
    assert w >= 1000 and h >= 1000

    for fname in ("hero_three_quarter.png", "side_index_ok.png", "palm_view.png"):
        fp = out / fname
        if fp.is_file():
            w, h = _png_size(fp)
            assert h >= 1800, f"{fname} height {h} < 1800 px"
