"""Portable unit tests & negative controls for `slim.simulation.short_card`."""
from __future__ import annotations

from types import SimpleNamespace

import numpy as np
import pytest

from ..rig import SERVO
from ..search.card_balance.search import NEW_HELD_OUT_CARD170
from ..search.card_oblique.search import HELD_OUT_WORLD, TRAIN_WORLD_2MM
from .replay_locked import verify_locked_recipe_fingerprint
from .search import (
    LOCKED_SPLIT_SHA256,
    MAX_PRECLOSE_COLD_DRIFT_DEG,
    NEW_HELD_OUT_SHORTCARD177,
    build_balanced_effort_sidecar,
    evaluate_thumb_cmc_bound,
    verify_locked_split,
)


def test_thumb_cmc_bound_accepts_strictly_bounded():
    cmd = np.linspace(57.8, 52.0, 100)
    act = cmd + 0.5  # max_actual = 58.3 <= 60.0
    res = evaluate_thumb_cmc_bound(cmd, act, limit_deg=60.0)
    assert res["bounded_ok"] is True
    assert res["cold_drift_ok"] is True
    assert res["max_cmd_deg"] == 57.8
    assert res["max_actual_deg"] == 58.3
    assert res["max_limit_overshoot_deg"] == 0.0
    assert abs(res["max_tracking_overshoot_deg"] - 0.5) < 1e-6


def test_negative_control_rejects_actual_overshoot():
    cmd = np.linspace(59.6, 54.0, 100)
    act = cmd + 0.7  # actual peaks at 60.3 > 60.0 even though cmd <= 60.0
    res = evaluate_thumb_cmc_bound(cmd, act, limit_deg=60.0)
    assert res["bounded_ok"] is False
    assert res["cmd_limit_overshoot_deg"] == 0.0
    assert res["actual_limit_overshoot_deg"] > 0.25
    assert res["max_limit_overshoot_deg"] > 0.25


def test_negative_control_rejects_command_overshoot():
    cmd = np.linspace(60.4, 54.0, 100)
    act = np.minimum(cmd, 59.9)  # actual stays under 60.0, but command exceeds 60.0
    res = evaluate_thumb_cmc_bound(cmd, act, limit_deg=60.0)
    assert res["bounded_ok"] is False
    assert res["cmd_limit_overshoot_deg"] > 0.35
    assert res["actual_limit_overshoot_deg"] == 0.0


def test_negative_control_rejects_final_post_step_overshoot():
    cmd = np.linspace(57.5, 53.0, 100)
    act = cmd + 0.2  # all pre-step values <= 57.7 <= 60.0
    res = evaluate_thumb_cmc_bound(cmd, act, limit_deg=60.0, final_actual_deg=60.15)
    assert res["bounded_ok"] is False
    assert res["max_actual_deg"] == 60.15
    assert res["actual_limit_overshoot_deg"] > 0.1


def test_negative_control_rejects_preclose_cold_drift():
    cmd = np.full(100, 52.7)
    act = np.full(100, 52.7)
    pre_close = np.zeros(100, dtype=bool)
    pre_close[:30] = True
    act[15] = 52.7 + MAX_PRECLOSE_COLD_DRIFT_DEG + 0.25  # stays <= 55 deg, but cold-drifts > 1 deg
    res = evaluate_thumb_cmc_bound(
        cmd,
        act,
        limit_deg=55.0,
        pre_close_mask=pre_close,
        max_cold_drift_deg=MAX_PRECLOSE_COLD_DRIFT_DEG,
    )
    assert res["cold_drift_ok"] is False
    assert res["bounded_ok"] is False
    assert res["pre_close_cold_drift_deg"] > MAX_PRECLOSE_COLD_DRIFT_DEG


def test_heldout_shortcard177_is_strictly_disjoint_and_locked():
    assert verify_locked_split() == LOCKED_SPLIT_SHA256
    ho177 = {off for _, off in NEW_HELD_OUT_SHORTCARD177}
    train = {off for _, off in TRAIN_WORLD_2MM}
    ho165 = {off for _, off in HELD_OUT_WORLD}
    ho170 = {off for _, off in NEW_HELD_OUT_CARD170}
    assert len(ho177) == 6
    assert ho177.isdisjoint(train)
    assert ho177.isdisjoint(ho165)
    assert ho177.isdisjoint(ho170)


def test_locked_recipe_fingerprint_guard_rejects_tamper():
    spec_dict = {
        "name": "smoke_spec",
        "trial": {
            "name": "lateral",
            "shape": "box",
            "size_mm": [5.0, 12.0, 45.0],
            "mass_g": 32.0,
            "center_mm": [0.0, 0.0, 0.0],
            "pre": [[0.0] * 4 for _ in range(5)],
            "grip": [[0.0] * 4 for _ in range(5)],
            "digits": ["index", "thumb"],
            "across": False,
            "stand_mm": 0.0,
            "geometry_id": "test_geom",
        },
        "r_world_from_palm": [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
        "approach_axis_world": [0.0, 0.0, 1.0],
        "wrist_arrived_world_mm": [0.0, 0.0, 58.0],
        "tilt_deg": 20.0,
        "z_grab_mm": 58.0,
        "yaw_deg": 10.0,
        "f_finger_touch": 0.5,
        "f_thumb_touch": 0.5,
        "sync_u_target": 0.55,
    }
    from ..search.card_balance.search import _bs_from_dict, balanced_fingerprint

    expected = balanced_fingerprint(_bs_from_dict(spec_dict))
    _, fp = verify_locked_recipe_fingerprint(spec_dict, expected)
    assert fp == expected
    tampered = {**spec_dict, "yaw_deg": 10.5}
    with pytest.raises(ValueError, match="fingerprint mismatch"):
        verify_locked_recipe_fingerprint(tampered, expected)


def test_effort_sidecar_enforces_1khz_cap_and_non_publishable_qualification():
    fake_rig = SimpleNamespace(
        sk=SimpleNamespace(JOINTS=tuple(f"j{i}" for i in range(20))),
        geometry_id=lambda: "fake_geom",
    )
    steps = 10
    t = np.arange(steps) * 0.001
    q = np.zeros((steps, 20))
    speed = np.zeros((steps, 20))
    targets = np.full((steps, 20), 0.01)
    cap = float(SERVO["torque_cap_Nm"])
    kp = float(SERVO["kp_Nm_rad"])
    torque = np.clip(kp * (targets - q), -cap, cap)
    replay_doc = {"schema": "hand20.slim.short_card_replay.v0.1", "spec": {"name": "smoke"}}
    minfo = {"variant": "mechanical", "manifest_sha256": "a" * 64, "skeleton_sha256": "b" * 64}

    sidecar = build_balanced_effort_sidecar(
        replay_doc,
        t=t,
        q=q,
        speed=speed,
        torque=torque,
        targets=targets,
        rig=fake_rig,
        data={},
        minfo=minfo,
        replay_bytes=b"{}",
        replay_file="smoke.replay.json",
        qualification="interim_non_publishable_test",
    )
    assert sidecar["qualification"] == "interim_non_publishable_test"
    assert sidecar["eligible_or_publishable"] is False
    assert sidecar["publishable"] is False
    assert sidecar["thermal_or_current_model"] is None
    assert sidecar["actuators"]["pre_cap_clamp_max_err_Nm"] == 0.0

    # Negative control: torque exceeding 1 kHz actuator cap must fail closed
    bad_torque = torque.copy()
    bad_torque[0, 0] = cap + 0.01
    with pytest.raises(RuntimeError, match="exceeded 1 kHz cap"):
        build_balanced_effort_sidecar(
            replay_doc,
            t=t,
            q=q,
            speed=speed,
            torque=bad_torque,
            targets=targets,
            rig=fake_rig,
            data={},
            minfo=minfo,
            replay_bytes=b"{}",
            replay_file="smoke.replay.json",
        )
