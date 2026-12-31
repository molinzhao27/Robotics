"""Tests for Option-C production-cup split-mold tooling (fail-closed guards + middle E2E)."""
from __future__ import annotations

import importlib.util
import sys
from pathlib import Path

import pytest

_DIR = Path(__file__).resolve().parent


def _load_local_suite():
    """Load sibling envelope/build/verify isolated from any other qualification/*/build.py."""
    saved = {k: sys.modules.pop(k, None) for k in ("envelope", "build", "verify")}
    sys.path.insert(0, str(_DIR))
    try:
        mods = {}
        for name in ("envelope", "build", "verify"):
            spec = importlib.util.spec_from_file_location(name, str(_DIR / f"{name}.py"))
            mod = importlib.util.module_from_spec(spec)
            sys.modules[name] = mod
            spec.loader.exec_module(mod)
            mods[name] = mod
        return mods["envelope"], mods["build"], mods["verify"]
    finally:
        if sys.path and sys.path[0] == str(_DIR):
            sys.path.pop(0)
        for k, v in saved.items():
            if v is not None:
                sys.modules[k] = v


_env, _build, _verify = _load_local_suite()


def test_spec_and_fail_closed_guards() -> None:
    assert _build.SPEC["kit_id"] == "hand20_slim_option_c_production_tip_224"
    assert _build.SPEC["profile_sha256"] == _env.OPTION_C_PROFILE_SHA256
    assert _build.SPEC["skeleton_sha256"] == _env.OPTION_C_SKELETON_SHA256
    assert tuple(_build.SPEC["supported_digits"]) == _build.FINGER_DIGITS
    assert _build.SPEC["option_c_l3_mm"] == _env.OPTION_C_L3_MM

    # Fail closed on pre-C length (26.187 mm)
    with pytest.raises(ValueError, match="stale pre-C"):
        _env.validate_option_c_inputs(
            "middle",
            26.187,
            _env.BBox3D(-9.5, 9.5, 7.5, 26.187, -9.3, 8.1),
            _env.BBox3D(-7.0, 7.0, 12.3, 24.187, -6.2, 5.6),
            _env.OPTION_C_PROFILE_SHA256,
            _env.OPTION_C_SKELETON_SHA256,
        )

    # Fail closed on mismatched profile hash
    with pytest.raises(ValueError, match="profile.json"):
        _env.validate_option_c_inputs(
            "middle",
            29.687,
            _env.BBox3D(-9.5, 9.5, 7.5, 29.687, -9.3, 8.1),
            _env.BBox3D(-7.0, 7.0, 12.3, 27.687, -6.2, 5.6),
            "0" * 64,
            _env.OPTION_C_SKELETON_SHA256,
        )

    # Fail closed on thumb
    with pytest.raises(ValueError):
        _build.part_names_for_digit("thumb")

    # Analytical envelope passes >= 1.25 mm void wall (incl. pour_vert_vs_cup_zmin) for all 4 Option-C digits
    for d, l3 in _env.OPTION_C_L3_MM.items():
        env = _env.derive_envelope_from_geometry(d, _env.BBox3D(-9.51, 9.51, 7.49, l3, -9.31, 8.12), apex_z_mm=4.0)
        assert env.wall_audit_passed, f"{d}: {env.worst_void_pair}={env.worst_void_wall_mm}"
        assert env.worst_void_wall_mm >= 1.25
        assert env.pour_channel_z_mm <= -12.0
        # Regression control: old cast218 pour_z=-10.0 (+1.50=-8.50) collided with palmar cup zmin=-9.31
        assert (-9.31) - (-10.0 + 1.50) < 0.0
        assert (-9.31) - (env.pour_channel_z_mm + 1.50) >= 1.25


def test_middle_option_c_build_and_verify(tmp_path: Path) -> None:
    summary = _build.build_digit("middle", tmp_path)
    names = _build.part_names_for_digit("middle")
    for nm in names.values():
        assert summary["parts"][nm]["brep_valid"] is True
        assert (tmp_path / f"{nm}.step").is_file()
        assert (tmp_path / f"{nm}.stl").is_file()

    rep = _verify.verify_digit("middle", tmp_path)
    failed = {k: v for k, v in rep["checks"].items() if not v["passed"]}
    assert rep["all_passed"], f"Option-C middle verification failed: {failed}"
    assert rep["brep_parity"]["cast_void_genus"] == 0
    assert rep["brep_parity"]["vol_diff_pct"] <= 1.0
    assert rep["brep_parity"]["mesh_sym_p99_mm"] <= 0.025
    assert rep["checks"]["fcl_registration_zero_interference"]["mandrel_vs_pos_min_mm"] >= 0.08
    assert rep["checks"]["fcl_registration_zero_interference"]["mandrel_vs_neg_min_mm"] >= 0.08
    assert rep["checks"]["nozzle_thin_wall_free"]["passed"] is True
    assert rep["checks"]["nozzle_thin_wall_free"]["mold_pos_hits"] == 0
    assert rep["checks"]["nozzle_thin_wall_free"]["mold_neg_hits"] == 0
    assert rep["extraction_and_walls"]["projected_powered_seat_floor_min_mm"] >= 0.50
