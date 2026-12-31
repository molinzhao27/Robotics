"""Regression and negative tests for tools/thumbaudit/audit_ok_tips.py.

Run offline with explicit working export path via env var HAND20_WORKING_EXPORT:
    HAND20_WORKING_EXPORT=<path/to/working> pytest -q tools/thumbaudit/test_thumbaudit.py
"""
from __future__ import annotations

import json
import os
from pathlib import Path
import shutil
import sys

import pytest

HERE = Path(__file__).resolve().parent
PROJECT = HERE.parents[1]
FIXTURES = HERE / "fixtures"

if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))
import audit_ok_tips as A  # noqa: E402


def _working_export() -> Path:
    val = os.environ.get("HAND20_WORKING_EXPORT")
    if not val:
        pytest.skip("set HAND20_WORKING_EXPORT to a verified 416 working-hand neutral export")
    p = Path(val)
    if not (p / "manifest.json").is_file():
        pytest.skip(f"working export not found: {p}")
    return p


def _stage_minimal_export(src: Path, dst: Path) -> Path:
    """Copy manifest.json and only the local rigid tip STLs into a temp dir for fast negative tests."""
    dst.mkdir(parents=True, exist_ok=True)
    shutil.copy2(src / "manifest.json", dst / "manifest.json")
    mf = json.loads((src / "manifest.json").read_text())
    for row in mf["parts"]:
        if row["link"] in (*A.INDEX_LINKS, *A.THUMB_LINKS) and row.get("pose_mode") == "rigid":
            rel = Path(row["stl"])
            (dst / rel.parent).mkdir(parents=True, exist_ok=True)
            shutil.copy2(src / rel, dst / rel)
    return dst


def test_verified_index_display_and_blocked_timing_control():
    report = A.run_audit(PROJECT, _working_export())
    assert report["regression_checks"]["all_passed"] is True
    assert "wire_stamp" not in report
    assert report["wires_audited"] is False and report["intra_bundle_audited"] is False
    assert report["scope"] == "local_rigid_tips_only"
    assert report["physical_release"] is False and report["motor_approval"] is False
    assert report["round_ok_display_only"] is True and report["strict_round_ok_contact"] is False
    for name, gap in (("pinch_index", .1700), ("round_ok", .1650)):
        row = report["cases"][name]
        assert row["total_local_pairs"] == 27 * 24
        assert row["target_pads"]["fcl_distance_mm"] == gap
        assert row["cup_vs_thumb_ip_blade"]["fcl_distance_mm"] > 4.5
        assert row["tightest_non_pad_pair"]["fcl_distance_mm"] > 1.5
        assert not row["target_pads"]["colliding"] and not row["non_pad_collisions"]
    held = report["cases"]["thumb_late_control"]
    assert held["total_local_pairs"] == 648
    assert held["target_pads"]["colliding"] and not held["non_pad_collisions"]
    assert report["negative_control"]["playable"] is False
    assert report["negative_control"]["stress_percent"] == -10


@pytest.mark.parametrize("field,value", [
    ("parent_manifest_sha256", "f" * 64), ("motor_approval", True),
    ("physical_release", True), ("strict_contact_released", True),
    ("terminal_leg", "near_ok>round_ok"), ("terminal_id", "x" * 64),
    ("extra", 1), ("signed_stress_percent", [10]),
])
def test_display_binding_rejects_edits(tmp_path, field, value):
    from slim import profile as P
    expected = json.loads((FIXTURES / "round_ok_pose.json").read_text())
    path = tmp_path / "wrong.json"
    path.write_text(json.dumps({**expected, field: value}))
    with pytest.raises(ValueError, match="exact sealed"):
        A.bound_pose(path, P, expected)


@pytest.mark.parametrize("angle", [True, "0", 0.001, 95., float("inf"), float("nan")])
def test_wrong_joint_value_or_type(tmp_path, angle):
    from slim import profile as P
    expected = json.loads((FIXTURES / "round_ok_pose.json").read_text())
    q = expected["joint_degrees"] | {"middle_spread": angle}
    path = tmp_path / "wrong.json"
    path.write_text(json.dumps(expected | {"joint_degrees": q}))
    with pytest.raises(ValueError):
        A.bound_pose(path, P, expected)


def test_rejects_duplicate_keys_and_pose_substitution(tmp_path):
    from slim import profile as P
    path = tmp_path / "wrong.json"
    text = (FIXTURES / "round_ok_pose.json").read_text()
    path.write_text('{"motor_approval":false,' + text.split('{', 1)[1])
    with pytest.raises(ValueError, match="duplicate"):
        A.validate_pose_json(path, P)
    with pytest.raises(ValueError, match="exact sealed"):
        A.bound_pose(FIXTURES / "fit_index.json", P, json.loads(text))


def test_rejects_missing_stl(tmp_path: Path):
    exp = _stage_minimal_export(_working_export(), tmp_path / "exp")
    (exp / "reference/thumb_ip_blade.stl").unlink()
    with pytest.raises(FileNotFoundError, match="missing STL"):
        A.run_audit(PROJECT, exp, FIXTURES / "fit_index.json", FIXTURES / "round_ok_pose.json")


def test_rejects_corrupted_stl_hash(tmp_path: Path):
    exp = _stage_minimal_export(_working_export(), tmp_path / "exp")
    blade = exp / "reference/thumb_ip_blade.stl"
    blade.write_bytes(blade.read_bytes() + b"\x00")
    with pytest.raises(ValueError, match="STL sha256 mismatch"):
        A.run_audit(PROJECT, exp, FIXTURES / "fit_index.json", FIXTURES / "round_ok_pose.json")


def test_rejects_wrong_skeleton_in_manifest(tmp_path: Path):
    exp = _stage_minimal_export(_working_export(), tmp_path / "exp")
    mf_path = exp / "manifest.json"
    mf = json.loads(mf_path.read_text())
    mf["skeleton_sha256"] = "0" * 64
    mf_path.write_text(json.dumps(mf))
    with pytest.raises(ValueError, match="skeleton_sha256"):
        A.run_audit(PROJECT, exp, FIXTURES / "fit_index.json", FIXTURES / "round_ok_pose.json")


def test_rejects_wrong_manifest_variant_and_sha(tmp_path: Path):
    exp = _stage_minimal_export(_working_export(), tmp_path / "exp")
    with pytest.raises(ValueError, match="manifest.json sha256 mismatch"):
        A.run_audit(
            PROJECT,
            exp,
            FIXTURES / "fit_index.json",
            FIXTURES / "round_ok_pose.json",
            expected_manifest_sha256="f" * 64,
        )
    mf_path = exp / "manifest.json"
    mf = json.loads(mf_path.read_text())
    mf["variant"] = "mechanism"
    mf_path.write_text(json.dumps(mf))
    with pytest.raises(ValueError, match="variant='working'"):
        A.run_audit(PROJECT, exp, FIXTURES / "fit_index.json", FIXTURES / "round_ok_pose.json")


def test_rejects_invalid_pose_joints_and_wrong_pose_skeleton(tmp_path: Path):
    exp = _stage_minimal_export(_working_export(), tmp_path / "exp")
    bad_pose = tmp_path / "bad_pose.json"
    doc = json.loads((FIXTURES / "fit_index.json").read_text())
    del doc["q_deg"]["thumb_ip"]
    bad_pose.write_text(json.dumps(doc))
    with pytest.raises(ValueError, match="joint set mismatch"):
        A.run_audit(PROJECT, exp, bad_pose, FIXTURES / "round_ok_pose.json")

    bad_skel = tmp_path / "bad_skel.json"
    doc2 = json.loads((FIXTURES / "round_ok_pose.json").read_text())
    doc2["skeleton_sha256"] = "1" * 64
    bad_skel.write_text(json.dumps(doc2))
    with pytest.raises(ValueError, match="skeleton_sha256"):
        A.run_audit(PROJECT, exp, FIXTURES / "fit_index.json", bad_skel)
