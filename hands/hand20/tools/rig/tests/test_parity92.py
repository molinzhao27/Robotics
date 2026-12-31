"""Revision-agnostic parity & companion bare inventory tests (CPython & CPU Blender).

Ported onto the revision-agnostic `guard_bridge` API without losing coverage:
  - Zero hardcoded part counts (412/446/34) or legacy boundary strings.
  - Accounts for variant (`mechanism` vs `mechanical`), cross-OS bare STL hash
    differences, updated qualification boundaries (`bare_pinned_visual_not_plate_assured`),
    and strict isolation between companion bare pins and Plate exports.
  - Runs against real `HAND20_BARE_EXPORT` / `HAND20_PLATE_EXPORT` when provided,
    and ALWAYS exercises a self-contained synthetic cross-OS bare/Plate fixture so
    all negative controls run even without external export folders.

Run in CPython:
  HAND20_PROJECT=<HAND20_SRC> python3 -m pytest -v tests/test_parity92.py

Run in stock headless CPU Blender:
  HAND20_PROJECT=<HAND20_SRC> blender -b --factory-startup --python-exit-code 1 -t 1 \
    -P tests/test_parity92.py
"""
from __future__ import annotations

import copy
import hashlib
import json
import os
import sys
import tempfile
from pathlib import Path

RIG_DIR = Path(__file__).resolve().parents[1]
for folder in (RIG_DIR, RIG_DIR / "tests"):
    if str(folder) not in sys.path:
        sys.path.insert(0, str(folder))

import guard_bridge  # noqa: E402
import guard_contract  # noqa: E402

try:
    import pytest
except ImportError:
    pytest = None


def _env_path(key: str) -> Path | None:
    val = os.environ.get(key)
    return Path(val) if val else None


def _project() -> Path:
    p = _env_path("HAND20_PROJECT")
    if p is None:
        if pytest is not None:
            pytest.skip("set HAND20_PROJECT to a HAND20 source tree")
        raise RuntimeError("set HAND20_PROJECT to a HAND20 source tree")
    return p


def _assert_raises(exc_type, match, fn, *args, **kwargs):
    try:
        fn(*args, **kwargs)
    except exc_type as exc:
        if match and match not in str(exc):
            raise AssertionError(f"Expected {match!r} in {str(exc)!r}") from exc
        return
    raise AssertionError(f"Expected {exc_type} matching {match!r}, but call succeeded")


def _build_synthetic_cross_os_exports(tmp: Path, proj: Path):
    """Create a synthetic cross-OS bare export (different STL bytes) and Plate manifest."""
    if str(proj) not in sys.path:
        sys.path.insert(0, str(proj))
    from slim.architecture import motion_guard as G

    pin = G.pinned()
    bare_dir = tmp / "bare_export"
    bare_dir.mkdir(parents=True, exist_ok=True)
    bare_parts, plate_parts = [], []
    for name, (link, group, pose_mode, role, _) in pin["parts"].items():
        # Simulate cross-OS OCCT tessellation bytes (different from pinned Plate stl_sha256)
        raw = f"HOST_LOCAL_STL::{name}".encode() * 4
        sha = hashlib.sha256(raw).hexdigest()
        row = {
            "name": name,
            "link": link,
            "group": group,
            "pose_mode": pose_mode,
            "meta": {"role": role} if role is not None else {},
            "stl": f"{name}.stl",
            "stl_sha256": sha,
        }
        plate_parts.append(row)
        if not name.startswith("plate_"):
            (bare_dir / f"{name}.stl").write_bytes(raw)
            bare_parts.append(row)

    (bare_dir / "manifest.json").write_text(json.dumps({
        "schema": "hand20.export.v1",
        "variant": "mechanism",
        "diagnostic": False,
        "errors": [],
        "skeleton_sha256": pin["skeleton_sha256"],
        "parts": bare_parts,
    }))
    m_plate = {
        "schema": "hand20.export.v1",
        "variant": "mechanical",
        "diagnostic": False,
        "errors": [],
        "skeleton_sha256": pin["skeleton_sha256"],
        "parts": plate_parts,
    }
    return bare_dir, m_plate, len(bare_parts), len(plate_parts) - len(bare_parts)


def _exercise_bare_pin_and_controls(proj: Path, bare_export: Path, m_plate: dict | None, tmp: Path):
    if str(proj) not in sys.path:
        sys.path.insert(0, str(proj))
    from slim.architecture import motion_guard as G

    pin = G.pinned()
    expected_bare = sum(1 for n in pin["parts"] if not n.startswith("plate_"))
    expected_missing_plate = len(pin["parts"]) - expected_bare

    bare_pin_path = tmp / "bare_inventory.json"
    doc = guard_bridge.pin_bare_inventory(bare_export, bare_pin_path, proj)
    assert doc["schema"] == guard_bridge.BARE_PIN_SCHEMA
    assert doc["variant"] == "mechanism"
    assert doc["parts_count"] == expected_bare

    m_bare = json.loads((bare_export / "manifest.json").read_text())

    # 1. Cross-OS bare export without companion bare pin MUST fail closed against Plate pin
    _assert_raises(ValueError, "differs from pinned Plate inventory", guard_bridge.verify_export_against_inventory, m_bare, proj)

    # 2. With companion bare pin: passes 100%, boundary explicitly NOT Plate-assured
    info = guard_bridge.verify_export_against_inventory(m_bare, proj, bare_inventory=bare_pin_path)
    assert info["qualification_boundary"] == "bare_pinned_visual_not_plate_assured"
    assert info["plate_assured"] is False and info["motor_approval"] is False
    assert info["export_parts"] == expected_bare and info["missing_plate_parts"] == expected_missing_plate

    # 3. Negative control: tampered single part hash fails closed even with companion bare pin
    m_tamper = copy.deepcopy(m_bare)
    m_tamper["parts"][0]["stl_sha256"] = "0" * 64
    _assert_raises(
        ValueError,
        "differs from companion bare inventory",
        guard_bridge.verify_export_against_inventory,
        m_tamper,
        proj,
        bare_inventory=bare_pin_path,
    )

    # 4. Negative control: stale plate_inventory_sha256 inside bare pin fails closed
    bad_pin = copy.deepcopy(doc)
    bad_pin["plate_inventory_sha256"] = "0" * 64
    bad_pin_path = tmp / "bad_bare.json"
    bad_pin_path.write_text(json.dumps(bad_pin))
    _assert_raises(
        ValueError,
        "another Plate inventory",
        guard_bridge.verify_export_against_inventory,
        m_bare,
        proj,
        bare_inventory=bad_pin_path,
    )

    # 5. Strict isolation: cannot verify a Plate export against a bare companion pin,
    #    and cross-OS Plate export without repin fails closed against Plate pin
    if m_plate is not None:
        _assert_raises(
            ValueError,
            "cannot verify a Plate-covered export against a bare companion inventory",
            guard_bridge.verify_export_against_inventory,
            m_plate,
            proj,
            bare_inventory=bare_pin_path,
        )
        _, _, G = guard_bridge._load_guard(proj)
        if G.inventory(m_plate) == G.pinned()["parts"]:  # the pinned export itself, not one from another OS
            assert guard_bridge.verify_export_against_inventory(m_plate, proj)["plate_assured"] is True
            return
        _assert_raises(
            ValueError,
            "differs from pinned Plate inventory",
            guard_bridge.verify_export_against_inventory,
            m_plate,
            proj,
        )


@guard_contract.accepted_audit()
def test_synthetic_cross_os_companion_bare_pin_and_isolation():
    """Always runs without external exports: verifies dynamic counts, cross-OS hashes & strict isolation."""
    proj = _project()
    with tempfile.TemporaryDirectory() as td:
        tmp = Path(td)
        bare_dir, m_plate, _, _ = _build_synthetic_cross_os_exports(tmp, proj)
        _exercise_bare_pin_and_controls(proj, bare_dir, m_plate, tmp)


def test_real_exports_companion_bare_pin_and_isolation():
    """When HAND20_BARE_EXPORT (and optional HAND20_PLATE_EXPORT) are set, verifies against real CAD exports."""
    proj = _project()
    bare_export = _env_path("HAND20_BARE_EXPORT")
    if bare_export is None or not bare_export.is_dir():
        return
    plate_export = _env_path("HAND20_PLATE_EXPORT")
    m_plate = json.loads((plate_export / "manifest.json").read_text()) if plate_export and plate_export.is_dir() else None
    with tempfile.TemporaryDirectory() as td:
        _exercise_bare_pin_and_controls(proj, bare_export, m_plate, Path(td))


def run_all():
    tests = [
        test_synthetic_cross_os_companion_bare_pin_and_isolation,
        test_real_exports_companion_bare_pin_and_isolation,
    ]
    for fn in tests:
        fn()
        print(f"PASS {fn.__name__}", flush=True)
    print(f"ALL {len(tests)} PORTED PARITY92 TESTS PASSED", flush=True)


if __name__ == "__main__":
    run_all()
