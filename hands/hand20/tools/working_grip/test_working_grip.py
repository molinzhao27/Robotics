"""Offline unit tests for `tools.working_grip` (imports, hashes, controls, coverage, tamper/stale rejection)."""
from __future__ import annotations

import copy
from hashlib import sha256
import json
from pathlib import Path

import numpy as np
import pytest

from handcad.export import SCHEMA as EXPORT_SCHEMA
from slim import mechanical_digits
from slim.architecture import motion_guard
from slim.simulation import audit as audits, rig as rigs
from tools.working_hand import core as wh_core
from tools.working_grip import (
    BLIND16_BLOCK_BOUND_MM,
    BLIND16_BLOCK_GRIP225,
    BLIND16_BLOCK_SEED,
    BLIND16_BLOCK_SHA256,
    BLIND32_BALL_BOUND_MM,
    BLIND32_BALL_GRIP224,
    BLIND32_BALL_SEED,
    BLIND32_BALL_SHA256,
    CMC_RESERVE_MAX_DEG,
    LOCKED_BALL_FINGERPRINT_SHA256,
    LOCKED_BLOCK_FINGERPRINT_SHA256,
    PRIOR_HISTORICAL_BENCHMARK,
    SCHEMA,
    SELF_CURL_MIN_MM,
    Working416ManifestError,
    build_locked_ball_spec,
    build_locked_block_spec,
    load_verified_working_416,
    verify_locked_integrity,
)
from tools.working_grip.locked import (
    LOCKED_BALL_DICT,
    LOCKED_BLOCK_DICT,
    build_blind16_block,
    build_blind32_ball,
)
from tools.working_grip.replay import (
    CONTROL_SPEC,
    _controls_verdict,
    compute_motion_min_ref_clearances_mm,
    evaluate_safety_and_clean,
    measure_trajectory_curl_gaps,
    require_contact_list,
)
from slim.simulation.search.ball_oblique.search import _require_contact_list as ball_oblique_require
from slim.simulation.search.ball_cmc60.search import _require_contact_list as ball_cmc60_require


def test_imports_schema_and_locked_hashes():
    assert SCHEMA == "hand20.working_grip.replay.v0.1"
    assert SELF_CURL_MIN_MM == 2.2
    assert CMC_RESERVE_MAX_DEG == 60.0
    hashes = verify_locked_integrity()
    assert hashes["ball_recipe_sha256"] == LOCKED_BALL_FINGERPRINT_SHA256
    assert hashes["block_recipe_sha256"] == LOCKED_BLOCK_FINGERPRINT_SHA256
    assert hashes["blind32_ball_sha256"] == BLIND32_BALL_SHA256
    assert hashes["blind16_block_sha256"] == BLIND16_BLOCK_SHA256
    assert build_locked_ball_spec().name == "fixed_dd+1.2_bi55_bm30"
    assert build_locked_block_spec().oblique.name == "optC_pinch2_c52_i-10_sq34_y10"
    # Preserve honest 2/32 prior ball drop benchmark
    assert PRIOR_HISTORICAL_BENCHMARK["grip224_ball"]["blind32_drops"] == 2
    assert PRIOR_HISTORICAL_BENCHMARK["grip224_ball"]["blind32_clean"] == 30
    assert PRIOR_HISTORICAL_BENCHMARK["grip225_block"]["blind16_clean"] == 16


def test_deterministic_splits_octant_balance_and_bounds():
    assert len(BLIND32_BALL_GRIP224) == 32
    assert build_blind32_ball(BLIND32_BALL_SEED) == BLIND32_BALL_GRIP224
    ball_octs = {}
    for _, off in BLIND32_BALL_GRIP224:
        for v in off.values():
            assert -BLIND32_BALL_BOUND_MM <= v <= BLIND32_BALL_BOUND_MM
        o = (off["up"] > 0, off["along"] > 0, off["depth"] > 0)
        ball_octs[o] = ball_octs.get(o, 0) + 1
    assert len(ball_octs) == 8 and all(c == 4 for c in ball_octs.values())

    assert len(BLIND16_BLOCK_GRIP225) == 16
    assert build_blind16_block(BLIND16_BLOCK_SEED) == BLIND16_BLOCK_GRIP225
    blk_octs = {}
    for _, off in BLIND16_BLOCK_GRIP225:
        for v in off:
            assert -BLIND16_BLOCK_BOUND_MM <= v <= BLIND16_BLOCK_BOUND_MM
        o = (off[0] > 0, off[1] > 0, off[2] > 0)
        blk_octs[o] = blk_octs.get(o, 0) + 1
    assert len(blk_octs) == 8 and all(c == 2 for c in blk_octs.values())


def test_tampered_locked_recipes_rejected():
    bad_ball = copy.deepcopy(LOCKED_BALL_DICT)
    bad_ball["tilt_x_deg"] = 19.0
    with pytest.raises(ValueError, match="tampered"):
        build_locked_ball_spec(bad_ball)

    bad_blk = copy.deepcopy(LOCKED_BLOCK_DICT)
    bad_blk["yaw_deg"] = 11.0
    with pytest.raises(ValueError, match="tampered"):
        build_locked_block_spec(bad_blk)


def test_cast_contact_designation_robustness():
    for cup in wh_core.CUPS:
        assert audits.classify_contact_part(cup, mechanical_digits.CUP_MATERIAL) == "soft_elastomer_pad"
    assert audits.classify_contact_part(wh_core.THUMB_PAD, "Polyurethane elastomer, nominal Shore A 40") == "soft_elastomer_pad"


def test_controls_matrix_and_verdict():
    names = [c for c, _ in CONTROL_SPEC]
    assert names == ["unpowered_limp", "zero_friction_mu0.001", "half_step_dt0.0005"]
    good = [
        {"case": "unpowered_limp", "sim_retained": False, "peak_torque_Nm": 0.0, "end_lift_mm": -0.01, "clean_working_416": False},
        {"case": "zero_friction_mu0.001", "sim_retained": False, "peak_torque_Nm": 0.05, "end_lift_mm": 0.0, "clean_working_416": False},
        {"case": "half_step_dt0.0005", "sim_retained": True, "peak_torque_Nm": 0.12, "end_lift_mm": 59.5, "clean_working_416": True},
    ]
    assert _controls_verdict(good)["controls_ok"] is True
    bad_limp = copy.deepcopy(good)
    bad_limp[0]["sim_retained"] = True
    assert _controls_verdict(bad_limp)["controls_ok"] is False


def _make_minimal_working_export(tmp_path: Path, *, variant: str = "working", omit_proof: bool = False, bad_skel: bool = False, tamper_sums: bool = False, total_parts: int = 416) -> tuple[Path, str]:
    rig = rigs.load("slim")
    root = tmp_path / "export"
    (root / "stl").mkdir(parents=True)
    (root / "reference").mkdir(parents=True)
    neutral = rig.sk.frames()
    skel_sha = ("0" * 64) if bad_skel else motion_guard.profile_sha()
    dummy_stl = b"solid dummy\nendsolid dummy\n"
    dummy_sha = sha256(dummy_stl).hexdigest()

    parts = []
    # 5 required contacts
    for cup, link in wh_core.CUPS.items():
        (root / "stl" / f"{cup}.stl").write_bytes(dummy_stl)
        parts.append({
            "name": cup, "link": link, "body": link, "group": "mechanical",
            "process": mechanical_digits.CUP_PROCESS, "material": mechanical_digits.CUP_MATERIAL,
            "stl": f"stl/{cup}.stl", "stl_sha256": dummy_sha,
            "world_from_stl": neutral[link].tolist(), "body_from_stl": np.eye(4).tolist(), "solids": 1,
        })
    (root / "stl" / "thumb_ip_pad.stl").write_bytes(dummy_stl)
    parts.append({
        "name": "thumb_ip_pad", "link": "thumb_ip", "body": "thumb_ip", "group": "thumb",
        "process": "cast", "material": "Polyurethane elastomer, nominal Shore A 40",
        "stl": "stl/thumb_ip_pad.stl", "stl_sha256": dummy_sha,
        "world_from_stl": neutral["thumb_ip"].tolist(), "body_from_stl": np.eye(4).tolist(), "solids": 1,
    })
    # Required non-mechanical groups
    for idx, grp in enumerate(("finger", "palm", "drive", "electronics")):
        nm = f"part_{grp}_{idx}"
        (root / "stl" / f"{nm}.stl").write_bytes(dummy_stl)
        parts.append({
            "name": nm, "link": "palm", "body": "palm", "group": grp,
            "process": "print", "material": "PETG",
            "stl": f"stl/{nm}.stl", "stl_sha256": dummy_sha,
            "world_from_stl": neutral["palm"].tolist(), "body_from_stl": np.eye(4).tolist(), "solids": 1,
        })
    # Pad to requested total_parts (leaving 55 reference)
    while len(parts) < total_parts:
        i = len(parts)
        is_ref = i >= (total_parts - 55)
        sub = "reference" if is_ref else "stl"
        nm = f"{'ref' if is_ref else 'sol'}_{i}"
        (root / sub / f"{nm}.stl").write_bytes(dummy_stl)
        parts.append({
            "name": nm, "link": "palm", "body": "palm", "group": "electronics" if is_ref else "palm",
            "process": "reference" if is_ref else "machine", "material": "wire" if is_ref else "7075-T6",
            "stl": f"{sub}/{nm}.stl", "stl_sha256": dummy_sha,
            "world_from_stl": neutral["palm"].tolist(), "body_from_stl": np.eye(4).tolist(), "solids": 0 if is_ref else 1,
        })

    manifest = {
        "schema": EXPORT_SCHEMA, "units": "mm", "pose": "neutral", "profile": "slim",
        "variant": variant, "diagnostic": False, "errors": [],
        "skeleton_sha256": skel_sha,
        "motion": wh_core.MOTION,
        "world_from_body": {k: v.tolist() for k, v in neutral.items()},
        "joint_limits_degrees": {j.name: list(j.limits) for j in rig.joints},
        "parts": parts,
    }
    mp = root / "manifest.json"
    mp.write_text(json.dumps(manifest), encoding="utf-8")
    msha = sha256(mp.read_bytes()).hexdigest()

    if not omit_proof:
        proof = {
            "schema": wh_core.PROOF_SCHEMA, "variant": wh_core.VARIANT, "pose": "neutral",
            "parts": total_parts, "manifest_sha256": msha,
            "parents": {"skeleton_sha256": skel_sha, "wire_stamp": "test_stamp_123"},
            "proof": {"altered": 0, "removed": 0, "identical_to_plate": 4},
            "contacts": {n: {} for n in (*wh_core.CUPS, wh_core.THUMB_PAD)},
            "motion": wh_core.MOTION,
        }
        (root / "working_hand.json").write_text(json.dumps(proof), encoding="utf-8")
        sums = wh_core._sums(root)
        if tamper_sums:
            sums = sums.replace(msha[:8], "deadbeef", 1)
        (root / "SHA256SUMS").write_text(sums, encoding="utf-8")
    return mp, msha


def test_rejects_tampered_stale_and_fallback_manifests(tmp_path: Path):
    rig = rigs.load("slim")

    # 1. Rejects non-64-hex expected SHA
    mp, msha = _make_minimal_working_export(tmp_path / "c1")
    with pytest.raises(Working416ManifestError, match="64-character"):
        load_verified_working_416(rig, mp, expected_manifest_sha256=msha[:16])

    # 2. Rejects mismatched expected SHA
    with pytest.raises(Working416ManifestError, match="SHA-256 mismatch"):
        load_verified_working_416(rig, mp, expected_manifest_sha256="a" * 64)

    # 3. Rejects non-working variant (no silent fallback to mechanism/mechanical)
    mp_mech, sha_mech = _make_minimal_working_export(tmp_path / "c2", variant="mechanism")
    with pytest.raises(Working416ManifestError, match="Refusing non-working variant"):
        load_verified_working_416(rig, mp_mech, expected_manifest_sha256=sha_mech)

    # 4. Rejects missing working_hand.json proof
    mp_np, sha_np = _make_minimal_working_export(tmp_path / "c3", omit_proof=True)
    with pytest.raises(Working416ManifestError, match="Missing working_hand.json"):
        load_verified_working_416(rig, mp_np, expected_manifest_sha256=sha_np)

    # 5. Rejects stale skeleton_sha256
    mp_sk, sha_sk = _make_minimal_working_export(tmp_path / "c4", bad_skel=True)
    with pytest.raises(Working416ManifestError, match="Stale working_hand.json skeleton_sha256"):
        load_verified_working_416(rig, mp_sk, expected_manifest_sha256=sha_sk)

    # 6. Rejects tampered SHA256SUMS
    mp_ts, sha_ts = _make_minimal_working_export(tmp_path / "c5", tamper_sums=True)
    with pytest.raises(Working416ManifestError, match="SHA256SUMS"):
        load_verified_working_416(rig, mp_ts, expected_manifest_sha256=sha_ts)

    # 7. Rejects wrong part count (e.g. 412 bare)
    mp_412, sha_412 = _make_minimal_working_export(tmp_path / "c6", total_parts=412)
    with pytest.raises(Working416ManifestError, match="412 parts, expected 416"):
        load_verified_working_416(rig, mp_412, expected_manifest_sha256=sha_412)

    # 8. Rejects stale wire_stamp when expected_wire_stamp is supplied
    with pytest.raises(Working416ManifestError, match="Stale wire_stamp"):
        load_verified_working_416(rig, mp, expected_manifest_sha256=msha, expected_wire_stamp="other_stamp")


def test_positive_416_coverage_and_rejects_wrong_reference_count(tmp_path: Path):
    """Verify full positive path (361/361 solids + 55 references + 5 cast contacts) and reference-count gate."""
    import trimesh

    rig = rigs.load("slim")
    box_stl = trimesh.creation.box(extents=(2.0, 2.0, 2.0)).export(file_type="stl")

    def _build_real_stl_export(dest: Path, ref_count: int = 55) -> tuple[Path, str]:
        (dest / "stl").mkdir(parents=True)
        (dest / "reference").mkdir(parents=True)
        neutral = rig.sk.frames()
        skel_sha = motion_guard.profile_sha()
        stl_sha = sha256(box_stl).hexdigest()
        parts = []
        for cup, link in wh_core.CUPS.items():
            (dest / "stl" / f"{cup}.stl").write_bytes(box_stl)
            parts.append({
                "name": cup, "link": link, "body": link, "group": "mechanical",
                "process": mechanical_digits.CUP_PROCESS, "material": mechanical_digits.CUP_MATERIAL,
                "stl": f"stl/{cup}.stl", "stl_sha256": stl_sha,
                "world_from_stl": neutral[link].tolist(), "body_from_stl": np.eye(4).tolist(), "solids": 1,
            })
        (dest / "stl" / "thumb_ip_pad.stl").write_bytes(box_stl)
        parts.append({
            "name": "thumb_ip_pad", "link": "thumb_ip", "body": "thumb_ip", "group": "thumb",
            "process": "cast", "material": "Polyurethane elastomer, nominal Shore A 40",
            "stl": "stl/thumb_ip_pad.stl", "stl_sha256": stl_sha,
            "world_from_stl": neutral["thumb_ip"].tolist(), "body_from_stl": np.eye(4).tolist(), "solids": 1,
        })
        for idx, grp in enumerate(("finger", "palm", "drive", "electronics")):
            nm = f"part_{grp}_{idx}"
            (dest / "stl" / f"{nm}.stl").write_bytes(box_stl)
            parts.append({
                "name": nm, "link": "palm", "body": "palm", "group": grp,
                "process": "print", "material": "PETG",
                "stl": f"stl/{nm}.stl", "stl_sha256": stl_sha,
                "world_from_stl": neutral["palm"].tolist(), "body_from_stl": np.eye(4).tolist(), "solids": 1,
            })
        while len(parts) < 416:
            i = len(parts)
            is_ref = i >= (416 - ref_count)
            sub = "reference" if is_ref else "stl"
            nm = f"{'ref' if is_ref else 'sol'}_{i}"
            (dest / sub / f"{nm}.stl").write_bytes(box_stl)
            parts.append({
                "name": nm, "link": "palm", "body": "palm", "group": "electronics" if is_ref else "palm",
                "process": "reference" if is_ref else "machine", "material": "wire" if is_ref else "7075-T6",
                "stl": f"{sub}/{nm}.stl", "stl_sha256": stl_sha,
                "world_from_stl": neutral["palm"].tolist(), "body_from_stl": np.eye(4).tolist(), "solids": 0 if is_ref else 1,
            })
        manifest = {
            "schema": EXPORT_SCHEMA, "units": "mm", "pose": "neutral", "profile": "slim",
            "variant": "working", "diagnostic": False, "errors": [],
            "skeleton_sha256": skel_sha, "motion": wh_core.MOTION,
            "world_from_body": {k: v.tolist() for k, v in neutral.items()},
            "joint_limits_degrees": {j.name: list(j.limits) for j in rig.joints},
            "parts": parts,
        }
        mp = dest / "manifest.json"
        mp.write_text(json.dumps(manifest), encoding="utf-8")
        msha = sha256(mp.read_bytes()).hexdigest()
        proof = {
            "schema": wh_core.PROOF_SCHEMA, "variant": wh_core.VARIANT, "pose": "neutral",
            "parts": 416, "manifest_sha256": msha,
            "parents": {"skeleton_sha256": skel_sha, "wire_stamp": "test_stamp_ok"},
            "proof": {"altered": 0, "removed": 0, "identical_to_plate": 4},
            "contacts": {n: {} for n in (*wh_core.CUPS, wh_core.THUMB_PAD)},
            "motion": wh_core.MOTION,
        }
        (dest / "working_hand.json").write_text(json.dumps(proof), encoding="utf-8")
        (dest / "SHA256SUMS").write_text(wh_core._sums(dest), encoding="utf-8")
        return mp, msha

    mp_ok, sha_ok = _build_real_stl_export(tmp_path / "ok416", ref_count=55)
    data, pieces, cov, proof = load_verified_working_416(
        rig, mp_ok, expected_manifest_sha256=sha_ok, expected_wire_stamp="test_stamp_ok"
    )
    assert len(data["parts"]) == 416
    assert cov["solid_part_count"] == 361
    assert cov["covered_solid_part_count"] == 361
    assert cov["omitted_reference_count"] == 55
    assert not cov["missing_solid_parts"]
    assert proof["manifest_sha256"] == sha_ok

    mp_bad_ref, sha_bad_ref = _build_real_stl_export(tmp_path / "bad_ref", ref_count=54)
    with pytest.raises(Working416ManifestError, match="Collision coverage gate failed"):
        load_verified_working_416(rig, mp_bad_ref, expected_manifest_sha256=sha_bad_ref)


def test_hand_self_contacts_non_silent_and_fails_safety():
    """Positive & negative tests for `hand_self_contacts` across working_grip, ball_oblique, and ball_cmc60."""
    for fn in (require_contact_list, ball_oblique_require, ball_cmc60_require):
        # Positive: real hand_self_contacts counted accurately
        contacts = {"hand_self_contacts": [{"geom_a": "a", "geom_b": "b"}], "hand_fixture_contacts": []}
        assert len(fn(contacts, "hand_self_contacts")) == 1
        assert len(fn(contacts, "hand_fixture_contacts")) == 0

        # Negative: old wrong key `self_contacts` must NOT satisfy `hand_self_contacts` (fail closed!)
        with pytest.raises(KeyError, match="hand_self_contacts"):
            fn({"self_contacts": []}, "hand_self_contacts")

        # Negative: wrong type (None / int / dict) must fail closed instead of returning 0
        for bad in (None, 0, {"a": 1}, "none"):
            with pytest.raises(TypeError, match="Expected list"):
                fn({"hand_self_contacts": bad}, "hand_self_contacts")

    # Safety & clean verdict: any self_hits > 0 MUST flip safety_contact_failure=True and clean_working_416=False
    s_ok, c_ok = evaluate_safety_and_clean(
        clean_whole_pickup_full_soft=True, within_60deg_cmc=True, curl_rule_2_2mm_ok=True,
        forb_peak_N=0.0, fixture_hits=0, self_hits=0,
        motion_min_loom_mm=2.5, wire_table_min_mm=10.0, wire_stand_min_mm=5.0,
    )
    assert s_ok is False and c_ok is True

    s_hit, c_hit = evaluate_safety_and_clean(
        clean_whole_pickup_full_soft=True, within_60deg_cmc=True, curl_rule_2_2mm_ok=True,
        forb_peak_N=0.0, fixture_hits=0, self_hits=1,
        motion_min_loom_mm=2.5, wire_table_min_mm=10.0, wire_stand_min_mm=5.0,
    )
    assert s_hit is True and c_hit is False

    # Wire clearance failure (object, table, or stand <= 0) must fail clean_working_416
    _, c_obj = evaluate_safety_and_clean(
        clean_whole_pickup_full_soft=True, within_60deg_cmc=True, curl_rule_2_2mm_ok=True,
        forb_peak_N=0.0, fixture_hits=0, self_hits=0,
        motion_min_loom_mm=-0.1, wire_table_min_mm=10.0, wire_stand_min_mm=5.0,
    )
    _, c_tbl = evaluate_safety_and_clean(
        clean_whole_pickup_full_soft=True, within_60deg_cmc=True, curl_rule_2_2mm_ok=True,
        forb_peak_N=0.0, fixture_hits=0, self_hits=0,
        motion_min_loom_mm=2.5, wire_table_min_mm=-0.2, wire_stand_min_mm=5.0,
    )
    _, c_std = evaluate_safety_and_clean(
        clean_whole_pickup_full_soft=True, within_60deg_cmc=True, curl_rule_2_2mm_ok=True,
        forb_peak_N=0.0, fixture_hits=0, self_hits=0,
        motion_min_loom_mm=2.5, wire_table_min_mm=10.0, wire_stand_min_mm=-0.3,
    )
    assert c_obj is False and c_tbl is False and c_std is False


def test_time_resolved_curl_catches_mid_motion_violation_hidden_by_planned_poses():
    """Planned pre/grip pass >= 2.2 mm, but achieved simulated q violates < 2.2 mm -> MUST fail."""
    rig = rigs.load("slim")
    ball_spec = build_locked_ball_spec()
    pre = np.ravel(ball_spec.trial.pre)
    grip = np.ravel(ball_spec.trial.grip)
    n = 30
    targets_rad = np.deg2rad(np.tile(pre, (n, 1)))
    q_rad = targets_rad.copy()
    q_final_rad = targets_rad[-1].copy()

    # Positive: clean trajectory passes both planned and actual
    res_ok = measure_trajectory_curl_gaps(rig, pre, grip, targets_rad, q_rad, q_final_rad, dt=0.05)
    assert res_ok["planned_min_curl_gap_mm"] >= SELF_CURL_MIN_MM
    assert res_ok["actual_min_curl_gap_mm"] >= SELF_CURL_MIN_MM
    assert res_ok["curl_rule_2_2mm_ok"] is True

    # Negative: inject a mid-motion achieved extreme curl on index (MCP=95, PIP=110, DIP=80 -> curl_gap < 0)
    q_bad = q_rad.copy()
    q_bad[15, 1:4] = np.deg2rad([95.0, 110.0, 80.0])
    res_bad = measure_trajectory_curl_gaps(rig, pre, grip, targets_rad, q_bad, q_final_rad, dt=0.05)
    assert res_bad["planned_min_curl_gap_mm"] >= SELF_CURL_MIN_MM  # planned preserved independently!
    assert res_bad["actual_min_curl_gap_mm"] < SELF_CURL_MIN_MM    # achieved excursion caught!
    assert res_bad["curl_rule_2_2mm_ok"] is False


def test_ball_55_ref_clearance_detects_object_stand_and_table_penetration():
    """Verify moving 55-body reference clearance catches ball, stand, and table hits accurately."""
    import fcl
    import trimesh

    rig = rigs.load("slim")
    box = trimesh.creation.box(extents=(2.0, 2.0, 2.0))
    verts = np.asarray(box.vertices, float)
    faces = np.asarray(box.faces, np.int64)
    c = 0.5 * (verts.min(0) + verts.max(0))
    r = float(np.linalg.norm(verts - c, axis=1).max())

    ref_names = [f"ref_{i}" for i in range(55)]
    ref_bodies = {rn: "palm" for rn in ref_names}
    ref_bounds = {rn: (c, r, verts) for rn in ref_names}
    ref_bvhs = {}
    for rn in ref_names:
        m = fcl.BVHModel()
        m.beginModel(len(faces), len(verts))
        m.addSubModel(verts, faces)
        m.endModel()
        ref_bvhs[rn] = fcl.CollisionObject(m)

    ball_fcl = fcl.Sphere(20.0)
    q_rad = np.zeros((4, 20))
    palm_quat = np.tile(np.array([1.0, 0.0, 0.0, 0.0]), (4, 1))
    obj_quat = palm_quat.copy()
    samples = [(0, True), (1, True), (2, False), (3, False)]

    # Clear case: palm at z=120 mm, x=80 mm (far from stand at x=0, table z=0, ball at x=0, z=115)
    palm_pos = np.tile(np.array([0.080, 0.0, 0.120]), (4, 1))
    obj_pos = np.tile(np.array([0.0, 0.0, 0.115]), (4, 1))
    clr_ok = compute_motion_min_ref_clearances_mm(
        rig, ref_names, ref_bodies, ref_bvhs, ref_bounds, ball_fcl, 20.0,
        q_rad, palm_pos, palm_quat, obj_pos, obj_quat, samples, stand_mm=95.0,
    )
    assert clr_ok["motion_min_loom_mm"] > 50.0
    assert clr_ok["wire_stand_min_mm"] > 50.0
    assert clr_ok["wire_table_min_mm"] > 100.0

    # Penetration case: step 2 moves palm directly into ball, stand, and table
    palm_bad = palm_pos.copy()
    palm_bad[2] = np.array([0.0, 0.0, 0.0005])  # z = 0.5 mm -> box [-1..1] hits table (z=-0.5) & stand!
    obj_bad = obj_pos.copy()
    obj_bad[2] = np.array([0.0, 0.0, 0.005])    # ball overlaps box too!
    clr_bad = compute_motion_min_ref_clearances_mm(
        rig, ref_names, ref_bodies, ref_bvhs, ref_bounds, ball_fcl, 20.0,
        q_rad, palm_bad, palm_quat, obj_bad, obj_quat, samples, stand_mm=95.0,
    )
    assert clr_bad["motion_min_loom_mm"] < 0.0
    assert clr_bad["wire_stand_min_mm"] < 0.0
    assert clr_bad["wire_table_min_mm"] < 0.0
