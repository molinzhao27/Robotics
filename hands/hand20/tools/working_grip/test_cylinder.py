"""Focused offline unit tests for `tools.working_grip.cylinder`."""
from __future__ import annotations

import copy

import pytest

from slim import mechanical_digits
from tools.working_grip.cylinder import (
    ADVERSE_BASELINE_CYL_DICT,
    ADVERSE_BASELINE_FINGERPRINT_SHA256,
    CYL_HOLDOUT16_BOUND_MM,
    CYL_HOLDOUT16_CASES,
    CYL_HOLDOUT16_SEED,
    CYL_HOLDOUT16_SHA256,
    CYLINDER_SCHEMA,
    LOCKED_CYL_DICT,
    LOCKED_CYL_FINGERPRINT_SHA256,
    PRIOR_STOCK227_BENCHMARK,
    STOCK227_CHECK_CASES,
    STOCK227_CHECK_SHA256,
    TORQUE_CAP_NM,
    build_adverse_baseline_cylinder_spec,
    build_cyl_holdout16,
    build_locked_cylinder_spec,
    classify_cylinder_contact_role,
    evaluate_cylinder_controls,
    verify_cylinder_locked_integrity,
)


def test_cylinder_locked_hashes_and_baseline_preserved():
    assert CYLINDER_SCHEMA == "hand20.working_grip.cylinder_replay.v0.1"
    assert TORQUE_CAP_NM == 0.21
    hashes = verify_cylinder_locked_integrity()
    assert hashes["locked_cylinder_sha256"] == LOCKED_CYL_FINGERPRINT_SHA256
    assert hashes["locked_cylinder_sha256"].startswith("180643c5a78ded22")
    assert hashes["adverse_baseline_sha256"] == ADVERSE_BASELINE_FINGERPRINT_SHA256
    assert hashes["stock227_check2_sha256"] == STOCK227_CHECK_SHA256
    assert hashes["cylinder_holdout16_sha256"] == CYL_HOLDOUT16_SHA256

    win = build_locked_cylinder_spec()
    base = build_adverse_baseline_cylinder_spec()
    assert win.name == "s3_ease_hi_tilt10" and win.tilt_x_deg == 10.0
    assert base.name == "stock226_cyl_baseline" and base.tilt_x_deg == 0.0
    assert PRIOR_STOCK227_BENCHMARK["adverse_baseline"]["peak_torque_Nm"] == 0.210
    assert PRIOR_STOCK227_BENCHMARK["adverse_baseline"]["at_cap_s"] == 3.122


def test_cylinder_tampered_recipe_rejected():
    bad_win = copy.deepcopy(LOCKED_CYL_DICT)
    bad_win["tilt_x_deg"] = 12.0
    with pytest.raises(ValueError, match="tampered"):
        build_locked_cylinder_spec(bad_win)

    bad_base = copy.deepcopy(ADVERSE_BASELINE_CYL_DICT)
    bad_base["tilt_x_deg"] = 1.0
    with pytest.raises(ValueError, match="tampered"):
        build_adverse_baseline_cylinder_spec(bad_base)


def test_cylinder_holdout16_deterministic_balanced_and_disjoint():
    assert len(STOCK227_CHECK_CASES) == 2
    assert len(CYL_HOLDOUT16_CASES) == 16
    assert build_cyl_holdout16(CYL_HOLDOUT16_SEED) == CYL_HOLDOUT16_CASES

    octs = {}
    pts16 = set()
    for _, off in CYL_HOLDOUT16_CASES:
        for v in off.values():
            assert -CYL_HOLDOUT16_BOUND_MM <= v <= CYL_HOLDOUT16_BOUND_MM
            assert abs(v) >= 0.01
        o = (off["up"] > 0, off["along"] > 0, off["depth"] > 0)
        octs[o] = octs.get(o, 0) + 1
        pts16.add((off["up"], off["along"], off["depth"]))
    assert len(pts16) == 16
    assert len(octs) == 8 and all(c == 2 for c in octs.values())

    chk_pts = {(o["up"], o["along"], o["depth"]) for _, o in STOCK227_CHECK_CASES} | {(0.0, 0.0, 0.0)}
    assert pts16.isdisjoint(chk_pts)


def test_honest_three_bucket_contact_classification():
    # 1. Soft elastomer pads
    assert classify_cylinder_contact_role("plate_index_dip_cup", mechanical_digits.CUP_MATERIAL) == "soft_elastomer_pad"
    assert classify_cylinder_contact_role("thumb_ip_pad", "Polyurethane elastomer, nominal Shore A 40") == "soft_elastomer_pad"

    # 2. Structural bare-palm finger/thumb wrap contacts (explicitly labeled, NEVER pad-only)
    for part in ("index_mcp_cheek", "little_mcp_link", "middle_mcp_cheek", "thumb_ip_blade", "thumb_mcp_yoke"):
        assert classify_cylinder_contact_role(part, "7075-T6 aluminium") == "structural_finger_wrap"

    # 3. Unacceptable contacts (motor stators, screws, wires/taps/looms, nails, hoods, unknown)
    for bad_part, mat in (
        ("drive_thumb_mcp_stator", "SUS304 / motor assembly"),
        ("index_dip_ear_screw_1", "1.4567 stainless steel"),
        ("tap_little_pip", "copper / PTFE"),
        ("loom_thumb_cmc", "silicone wire"),
        ("plate_index_dip_nail", "PETG"),
        ("plate_thumb_ip_shell", "TPU 95A"),
        ("palm_frame", "7075-T6 aluminium"),
        ("mystery_part", ""),
    ):
        assert classify_cylinder_contact_role(bad_part, mat) == "unacceptable_contact"


def test_cylinder_controls_verdict_enforces_all_five():
    good = [
        {"case": "held_open", "sim_retained": False, "end_lift_mm": -0.01, "end_normal_N": 0.0, "peak_torque_Nm": 0.05, "power_wrap_safe_retained": False},
        {"case": "unpowered_limp", "sim_retained": False, "end_lift_mm": -0.01, "end_normal_N": 0.0, "peak_torque_Nm": 0.0, "power_wrap_safe_retained": False},
        {"case": "release", "sim_retained": False, "end_lift_mm": -0.01, "end_normal_N": 0.0, "peak_torque_Nm": 0.14, "power_wrap_safe_retained": False},
        {"case": "low_friction_mu0.08", "sim_retained": False, "end_lift_mm": 0.36, "end_normal_N": 0.13, "peak_torque_Nm": 0.14, "power_wrap_safe_retained": False},
        {"case": "half_step_dt0.0005", "sim_retained": True, "end_lift_mm": 60.2, "end_normal_N": 8.9, "peak_torque_Nm": 0.146, "power_wrap_safe_retained": True},
    ]
    assert evaluate_cylinder_controls(good)["controls_ok"] is True

    # Negative: if half_step fails power_wrap_safe_retained (e.g. torque saturation or unacceptable hit) -> fails
    bad_half = copy.deepcopy(good)
    bad_half[4]["power_wrap_safe_retained"] = False
    assert evaluate_cylinder_controls(bad_half)["controls_ok"] is False

    # Negative: if unpowered_limp reports nonzero torque -> fails
    bad_limp = copy.deepcopy(good)
    bad_limp[1]["peak_torque_Nm"] = 0.005
    assert evaluate_cylinder_controls(bad_limp)["controls_ok"] is False
