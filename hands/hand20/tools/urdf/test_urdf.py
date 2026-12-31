"""Regression tests for HAND20 Slim URDF export, coupled limits, and physics verification.

Run with:
    HAND20_URDF_DIR=/path/to/hand20_slim_urdf HAND20_SLIM_MANIFEST=/path/to/manifest.json \\
        pytest tools/urdf/test_urdf.py -v
"""

from __future__ import annotations

import json
import math
import os
from pathlib import Path

import numpy as np
import pytest

from slim import profile as P
from slim.loads import ledger
from tools.urdf.export import (
    _check_inertia_pd,
    _check_variant_header,
    _matrix_to_urdf_rpy,
    export_urdf,
    load_validated_manifest,
)
from tools.urdf.limits import (
    BROAD_SCREEN_DISCLAIMER,
    build_coupled_limits_spec,
    example_cases,
    pip_caps_deg,
    repair_pose,
    validate_arbitrary_move,
    validate_coupled_limits_spec,
    validate_pose,
    validate_staged_move,
)
from tools.urdf.verify import verify_urdf


def test_joint_origins_rpy_roundtrip_and_drive_signs():
    """Every Slim joint origin matrix converts losslessly to URDF RPY and aligns with drive +X."""
    F0 = P.frames("neutral")
    signs = {}
    for j in P.joints():
        rpy = _matrix_to_urdf_rpy(j.origin[:3, :3])
        assert rpy.shape == (3,)
        assert np.all(np.isfinite(rpy))
        axis_w = F0[j.name][:3, :3] @ np.asarray(j.axis, dtype=float)
        drive_x = P.drive_frame(j.name, "neutral")[:3, 0]
        dot = float(np.dot(axis_w, drive_x))
        assert abs(abs(dot) - 1.0) < 1e-12
        signs[j.name] = int(np.sign(dot))
    # Contract: only thumb_opposition has drive_sign == +1
    assert signs["thumb_opposition"] == 1
    assert all(v == -1 for k, v in signs.items() if k != "thumb_opposition")


def test_inertia_positive_definiteness_guard():
    """Inertial validator accepts valid PD tensors and rejects non-PD or triangle-violating tensors."""
    valid = np.diag([1e-4, 2e-4, 2.5e-4])
    res = _check_inertia_pd("ok_link", 0.05, valid)
    assert res["positive_definite"] is True
    assert res["triangle_inequality_ok"] is True

    with pytest.raises(ValueError, match="not positive definite"):
        _check_inertia_pd("bad_neg", 0.05, np.diag([-1e-4, 2e-4, 2e-4]))

    with pytest.raises(ValueError, match="triangle inequality"):
        _check_inertia_pd("bad_tri", 0.05, np.diag([1e-4, 1e-4, 5e-4]))


def test_all_named_poses_pass_coupled_limits():
    """All 12 named poses in slim/architecture/profile.json (including 4 pinches, hero, neutral) pass."""
    expected_required = {
        "neutral", "personal", "spread", "rest", "open", "hero", "fist",
        "pinch", "pinch_index", "pinch_middle", "pinch_ring", "pinch_little",
    }
    assert expected_required <= set(P.POSES.keys())
    for name in expected_required:
        chk = validate_pose(name, units="deg")
        assert chk.ok, f"Named pose {name} failed: {chk.warnings}"
        # Also verify radian input matches identically
        q_rad = {k: math.radians(v) for k, v in P.POSES[name].items()}
        chk_rad = validate_pose(q_rad, units="rad")
        assert chk_rad.ok


def test_coupled_limits_catch_urdf_box_legal_violations():
    """Companion validator catches coupled violations that plain URDF <limit> cannot block."""
    cases = example_cases()
    for name, info in cases.items():
        if name.startswith("pass_"):
            assert info["ok"], f"{name} should pass"
        elif name.startswith("fail_"):
            assert not info["ok"], f"{name} should fail"
            assert len(info["warnings"]) > 0
            assert info["repaired_ok"] is True, f"{name} should repair cleanly"

    # Explicit radian API check for little_pip derating
    bad_rad = {"little_mcp": math.radians(95.0), "little_pip": math.radians(110.0)}
    chk = validate_pose(bad_rad, units="rad")
    assert not chk.ok
    assert any("little_pip" in w for w in chk.warnings)
    repaired = repair_pose(bad_rad, units="rad")
    assert validate_pose(repaired, units="rad").ok
    assert math.degrees(repaired["little_pip"]) <= 102.5 + 1e-6


def test_coupled_limits_spec_schema():
    spec = build_coupled_limits_spec()
    assert spec["schema"] == "hand20.slim.urdf.coupled_limits.v1"
    assert spec["broad_screen_only"] is True
    assert "BROAD SCREEN ONLY" in spec["broad_screen_disclaimer"]
    assert len(spec["joint_order"]) == 20
    assert all(v["ok"] for v in spec["named_pose_checks"].values())
    assert validate_coupled_limits_spec(spec)["verified"] is True
    mg = spec["motion_guard_pinned"]
    if mg["available"]:
        assert mg["skeleton_sha256"] == spec["skeleton_sha256"]
    else:
        assert "skeleton" in mg.get("error", "").lower() or mg.get("error")


def test_broad_screen_disclaimer_and_motion_guard_blocking(monkeypatch):
    """Verify broad-screen disclaimer on validate_pose and fail-closed blocking of unverified/refused/stale moves."""
    chk = validate_pose("hero", units="deg")
    assert chk.ok is True
    assert chk.broad_screen_only is True
    assert chk.disclaimer == BROAD_SCREEN_DISCLAIMER

    spec = build_coupled_limits_spec()
    ok_move = validate_staged_move("open", "contact_index")
    if spec["motion_guard_pinned"]["available"]:
        assert ok_move.accepted is True
        assert ok_move.verdict == "clear"
        assert ok_move.inventory_sha256 is not None
    else:
        # When motion_allowlist.json is pinned to a prior skeleton, staged moves MUST fail closed
        assert ok_move.accepted is False
        assert ok_move.verdict == "blocked_inventory_error"

    # Both endpoints pass broad screen; verify any refused allowlist verdict is ALWAYS blocked fail-closed
    assert validate_pose("rest", units="deg").ok is True
    assert validate_pose("fist", units="deg").ok is True
    if spec["motion_guard_pinned"]["available"]:
        from slim.architecture import motion_guard as _mg

        al = _mg.allowlist()
        refused_ids = [rid for rid, e in al["moves"].items() if e.get("verdict") != "clear"]
        if refused_ids:
            a, b = refused_ids[0].split(">")
            refused = validate_staged_move(a, b)
            assert refused.accepted is False
            assert refused.verdict in ("blocked", "blocked_inventory_error")
        else:
            # All 44 Option C staged routes are clear for exact synchronized staged motion.
            sync_rf = validate_staged_move("rest", "fist")
            assert sync_rf.accepted is True
            assert sync_rf.verdict == "clear"
            assert sync_rf.inventory_sha256 is not None
            # Distinguish exact synchronized staged path from tighter +-10% lag proof:
            # allowlist covers only in-step straight joint-space legs (not lag/control error),
            # while slim/reach/results/verify.json records rest>fist failing 10% lag (gap_mm=0.0).
            assert any("in step" in note.lower() for note in al.get("not_checked", []))
            reach_verify = Path(P.__file__).resolve().parent / "reach" / "results" / "verify.json"
            if reach_verify.is_file():
                rv_rows = {r["id"]: r for r in json.loads(reach_verify.read_text())}
                rf_rv = rv_rows["rest>fist"]
                assert rf_rv["lag"]["out_of_step"] == pytest.approx(0.1)
                assert rf_rv["lag"]["gap_mm"] == pytest.approx(0.0)
                assert rf_rv["ok"] is False

            # Prove fail-closed refusal via synthetic refused verdict counterexample.
            bad_al = {
                **al,
                "moves": {
                    **al["moves"],
                    "rest>fist": {
                        **al["moves"]["rest>fist"],
                        "verdict": "blocked",
                        "cause": "contact",
                        "reasons": ["synthetic refusal test"],
                    },
                },
            }
            monkeypatch.setattr(_mg, "allowlist", lambda: bad_al)
            refused = validate_staged_move("rest", "fist")
            assert refused.accepted is False
            assert refused.verdict == "blocked"

    # Unqualified direct route (rest -> fist) and unlisted arbitrary moves are ALWAYS blocked fail-closed
    direct_rf = validate_arbitrary_move(["rest", "fist"], units="deg")
    assert direct_rf.accepted is False
    assert direct_rf.verdict == "blocked_unverified"
    arb = validate_arbitrary_move(["neutral", "fist"], units="deg")
    assert arb.accepted is False
    assert arb.verdict == "blocked_unverified"
    assert "broad pose screen alone NEVER approves a move" in arb.reasons[0]


def test_generalized_pip_derate_guards_all_configured_digits_and_rejects_mismatched_spec(monkeypatch):
    """Adversarial check: adding derate rules to index/middle/ring is enforced automatically without little-only hardcoding."""
    orig_derate = dict(P.CONFIG["finger_limits"]["pip_derate"])
    expanded = {**orig_derate, "index": [75, 0.4], "middle": [85, 0.5], "ring": [80, 0.25]}
    monkeypatch.setitem(P.CONFIG["finger_limits"], "pip_derate", expanded)

    q_hi = P.pose({f"{d}_mcp": 95.0 for d in P.FINGERS})
    caps = pip_caps_deg(q_hi)
    assert caps["index"] == pytest.approx(110.0 - 0.4 * 20.0)
    assert caps["middle"] == pytest.approx(110.0 - 0.5 * 10.0)
    assert caps["ring"] == pytest.approx(110.0 - 0.25 * 15.0)
    assert caps["little"] == pytest.approx(110.0 - 0.5 * 15.0)

    # Every derated digit must fail at (mcp=95, pip=110) and repair cleanly below its own cap
    cases = example_cases()
    for d in ("index", "middle", "ring", "little"):
        assert f"fail_{d}_pip_derate" in cases
        assert cases[f"fail_{d}_pip_derate"]["ok"] is False
        assert cases[f"fail_{d}_pip_derate"]["repaired_ok"] is True
        chk = validate_pose({f"{d}_mcp": math.radians(95.0), f"{d}_pip": math.radians(110.0)}, units="rad")
        assert not chk.ok and any(f"{d}_pip" in w for w in chk.warnings)
        assert chk.pip_caps_deg[d] == pytest.approx(caps[d])
        rep = repair_pose({f"{d}_mcp": math.radians(95.0), f"{d}_pip": math.radians(110.0)}, units="rad")
        assert validate_pose(rep, units="rad").ok
        assert math.degrees(rep[f"{d}_pip"]) <= caps[d] + 1e-6

    # Mismatched guard specs MUST be rejected fail-closed
    spec = build_coupled_limits_spec()
    assert validate_coupled_limits_spec(spec)["verified"] is True

    bad_derate = {**spec, "coupled_rules": {**spec["coupled_rules"], "pip_derate": orig_derate}}
    with pytest.raises(ValueError, match="pip_derate"):
        validate_coupled_limits_spec(bad_derate)

    bad_skel = {**spec, "skeleton_sha256": "0" * 64}
    with pytest.raises(ValueError, match="skeleton_sha256"):
        validate_coupled_limits_spec(bad_skel)

    bad_mg = {**spec, "motion_guard_pinned": {"available": True, "skeleton_sha256": "0" * 64}}
    with pytest.raises(ValueError, match="motion_guard_pinned"):
        validate_coupled_limits_spec(bad_mg)


def test_limit_cube_curl_all_fingers_and_urdf_fk_consistency():
    """Verify coupled curl guard across all 4 fingers and exact URDF RPY forward-kinematic consistency."""
    # 1. Limit-cube corner (MCP_max, PIP_max, DIP_max) must be checked on all 4 fingers
    m_hi = float(P.CONFIG["finger_limits"]["mcp"][1])
    p_hi = float(P.CONFIG["finger_limits"]["pip"][1])
    d_hi = float(P.CONFIG["finger_limits"]["dip"][1])
    curl_min = float(P.CONFIG["spread_plan"]["curl_gap"])
    for f in P.FINGERS:
        q_corner = {f"{f}_mcp": m_hi, f"{f}_pip": p_hi, f"{f}_dip": d_hi}
        chk = validate_pose(q_corner, units="deg")
        if chk.curl_gaps_mm[f] < curl_min:
            assert not chk.ok, f"{f} limit-cube corner with negative/sub-floor curl_gap must fail"
            rep = repair_pose(q_corner, units="deg")
            rep_chk = validate_pose(rep, units="deg")
            assert rep_chk.ok and rep_chk.curl_gaps_mm[f] >= curl_min - 1e-6

    # 2. Real 3D forward-kinematic consistency of URDF joint origins + RPY + axes against slim.profile
    from scipy.spatial.transform import Rotation as _Rot

    joints = P.joints()
    for pose_name in ("neutral", "rest", "hero", "fist"):
        q_deg = P.pose(pose_name)
        ref_frames = P.frames(q_deg)
        ref_tips = P.tips(q_deg)
        tf: dict[str, np.ndarray] = {"palm": np.eye(4)}
        for j in joints:
            rpy = _matrix_to_urdf_rpy(j.origin[:3, :3])
            T_orig = np.eye(4)
            T_orig[:3, :3] = _Rot.from_euler("xyz", rpy).as_matrix()
            T_orig[:3, 3] = j.origin[:3, 3]
            R_j = np.eye(4)
            R_j[:3, :3] = _Rot.from_rotvec(np.asarray(j.axis, dtype=float) * math.radians(q_deg[j.name])).as_matrix()
            tf[j.child] = tf[j.parent] @ T_orig @ R_j
            np.testing.assert_allclose(tf[j.child], ref_frames[j.child], atol=1e-9)
        for d in P.DIGITS:
            tip_link = "thumb_ip" if d == "thumb" else f"{d}_dip"
            tip_local = np.array([0.0, float(P.lengths(d)[2]), 0.0, 1.0])
            tip_w = (tf[tip_link] @ tip_local)[:3]
            np.testing.assert_allclose(tip_w, ref_tips[d], atol=1e-9)


def test_plate_curl_rule_is_separate_from_the_bare_check():
    """A deep curl may be fine bare and is never fine with Plate. Named poses pass both."""
    from slim.architecture import motion_guard as mg

    deep = {"index_spread": -15.0, "index_mcp": 87.0, "index_pip": 110.0, "index_dip": 80.0}
    chk = validate_pose(deep, units="deg")
    assert chk.ok and not chk.plate_ok and "Plate cover" in chk.plate_warnings[0]
    assert repair_pose(deep, units="deg") == pytest.approx(P.pose(deep))
    fixed = validate_pose(repair_pose(deep, units="deg", plate=True), units="deg")
    assert fixed.ok and fixed.plate_ok and fixed.curl_gaps_mm["index"] >= mg.PLATE_CURL_GAP - 1e-5
    assert all(validate_pose(name).plate_ok for name in P.POSES)
    assert not validate_pose({"index_mcp": 96.0}, units="deg").plate_ok
    move = validate_arbitrary_move(["neutral", deep], units="deg")
    assert not move.accepted and any("Plate cover" in r for r in move.reasons)
    spec = build_coupled_limits_spec()
    assert spec["coupled_rules"]["plate_curl_gap_mm"] == mg.PLATE_CURL_GAP
    old = {**spec, "coupled_rules": {k: v for k, v in spec["coupled_rules"].items() if k != "plate_curl_gap_mm"}}
    with pytest.raises(ValueError, match="plate_curl_gap_mm"):
        validate_coupled_limits_spec(old)


def test_strict_complete_rejects_partial_manifest(tmp_path):
    """--strict-complete (allow_partial=False) must reject a 4-module partial manifest without electronics."""
    partial_manifest = os.environ.get("HAND20_PARTIAL_MANIFEST")
    if not partial_manifest:
        pytest.skip("Set HAND20_PARTIAL_MANIFEST to test --strict-complete rejection on partial CAD")
    with pytest.raises(ledger.Rejected, match="electronics"):
        export_urdf(Path(partial_manifest), tmp_path / "should_fail", allow_partial=False)


def test_deformable_moving_part_rejected(tmp_path):
    """Non-reference posed_world / deformable geometry on a moving link must be rejected."""
    src_manifest = os.environ.get("HAND20_SLIM_MANIFEST")
    if not src_manifest:
        pytest.skip("Set HAND20_SLIM_MANIFEST to test deformable moving part rejection")
    import json

    m = json.loads(Path(src_manifest).read_text())
    # Mutate one moving link part to simulate an unflagged posed_world moving wire
    mutated = False
    for p in m["parts"]:
        if p["link"] != "palm" and p["process"] != "reference":
            p["pose_mode"] = "posed_world"
            mutated = True
            break
    assert mutated
    bad_manifest = tmp_path / "bad_manifest.json"
    bad_manifest.write_text(json.dumps(m))
    with pytest.raises(
        ledger.Rejected,
        match=r"unsupported pose_mode|dynamic/moving non-reference|not a rigid Slim link part",
    ):
        load_validated_manifest(bad_manifest, allow_partial=True, live=False)


def test_exported_urdf_reopen_and_physics_verification():
    """Full end-to-end Pinocchio + MuJoCo + check_urdf verification outside the dev folder."""
    urdf_dir = os.environ.get("HAND20_URDF_DIR")
    if not urdf_dir:
        pytest.skip("Set HAND20_URDF_DIR to run exported URDF physics verification")
    manifest = os.environ.get("HAND20_SLIM_MANIFEST")
    report = verify_urdf(Path(urdf_dir), source_manifest=manifest, reopen_outside_dev=True)
    assert report["all_checks_passed"] is True
    assert report["dof"]["pinocchio"] == 20
    assert report["dof"]["mujoco"] == 20
    assert report["max_errors"]["pin_fk_pos_m"] < 1e-6
    assert report["max_errors"]["mj_fk_pos_m"] < 1e-6
    assert report["max_errors"]["pin_tip_pos_m"] < 1e-6
    assert report["max_errors"]["mj_tip_pos_m"] < 1e-6
    assert report["max_errors"]["pin_com_err_m"] < 1e-6
    assert report["max_errors"]["mj_com_err_m"] < 1e-6
    assert report["max_errors"]["pin_gravity_3axis_Nm"] < 1e-6
    assert report["max_errors"]["mj_gravity_3axis_Nm"] < 1e-6


def test_variant_header_rejects_unsupported_and_stale():
    """Fail-closed negative controls: unsupported variants (deformable/knit/organic/pearl) and stale skeletons."""
    for bad_variant in ("organic", "seam", "pearl", "glove", "unknown", None):
        with pytest.raises(ledger.Rejected, match="unsupported URDF variant"):
            _check_variant_header({"variant": bad_variant}, allow_partial=False)

    stale_manifest = {
        "schema": "hand20.export.v1",
        "profile": "slim",
        "variant": "working",
        "profile_schema": P.CONFIG["schema"],
        "skeleton_sha256": "0" * 64,
        "diagnostic": False,
        "errors": [],
        "units": "mm",
        "pose": "neutral",
        "joint_degrees": {},
        "modules": [],
        "parts": [],
        "world_from_body": {},
    }
    with pytest.raises(ledger.Rejected, match="stale export"):
        _check_variant_header(stale_manifest, allow_partial=False)
