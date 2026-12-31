"""Parity, staleness-guard, and v0.2 schema tests for slim.simulation.trial_replay."""
from dataclasses import replace
import json
import numpy as np
import pytest

from slim.simulation import grasp, inertia, rig as rigs, score
from slim.simulation.trial_replay.recorder import SCHEMA, _validate_manifest_header, record_trial


def test_recorder_matches_grasp_simulate_bit_for_bit():
    """Recording + full-step whole-pickup instrumentation must NEVER alter physics (zero drift)."""
    rig = rigs.load("slim")
    inert = inertia.resolve(rig, None)
    trial = grasp.load(rig)[0]
    v_ref = grasp.simulate(rig, inert, trial)
    doc, v_rec = record_trial(rig, inert, None, trial, fps=30, case_label="parity_check")

    assert np.allclose(v_ref["center"], v_rec["center"], atol=1e-9)
    assert np.allclose(v_ref["q"], v_rec["q"], atol=1e-9)
    assert np.allclose(v_ref["torque"], v_rec["torque"], atol=1e-9)
    assert score.score(rig, trial, "parity_check", v_ref) == doc["verdict"]["historical_lift_only"]["score"]
    assert doc["schema"] == SCHEMA
    assert doc["publishable"] is False
    assert doc["controller_or_hardware_claim"] is False
    assert "moving palm frame" in doc["slip_definition"]
    assert len(doc["commanded"]["pre_deg"]) == 20 and len(doc["commanded"]["grip_deg"]) == 20
    assert len(doc["excluded_pivot_pairs"]) == 20
    assert doc["simulation_config"]["solver_steps_instrumented"] == 4550
    assert "grasp_py" in doc["provenance"]["sha256"] and len(doc["provenance"]["sha256"]["grasp_py"]) == 64
    assert "whole_pickup" in doc["verdict"]
    phases = {f["phase"] for f in doc["frames"]}
    assert {"settle", "approach", "close", "preload", "raise", "hold"} <= phases


def test_recorder_negative_controls_never_pass_whole_pickup():
    rig = rigs.load("slim")
    inert = inertia.resolve(rig, None)
    trial = grasp.load(rig)[0]
    for label, tr, kw in (
        ("held_open", replace(trial, grip=trial.pre), {}),
        ("unpowered", trial, dict(unpowered=True)),
    ):
        doc, _ = record_trial(rig, inert, None, tr, fps=30, case_label=label, **kw)
        wp = doc["verdict"]["whole_pickup"]
        assert wp["clean_whole_pickup_full_soft"] is False
        assert wp["clean_whole_pickup_hybrid"] is False
        assert wp["whole_pickup_class"] == "rejected_dropped"


def test_recorder_guards_against_stale_or_invalid_inputs(tmp_path):
    rig = rigs.load("slim")
    inert = inertia.resolve(rig, None)
    trial = grasp.load(rig)[0]

    with pytest.raises(ValueError, match="fps"):
        record_trial(rig, inert, None, trial, fps=25)
    with pytest.raises(ValueError, match="Unsupported object shape"):
        record_trial(rig, inert, None, replace(trial, shape="ellipsoid"), fps=30)
    with pytest.raises(ValueError, match="another geometry"):
        record_trial(rig, inert, None, replace(trial, geometry_id="stale_hash"), fps=30)

    mp = tmp_path / "manifest.json"
    for bad, msg in (
        ({"diagnostic": True, "errors": [], "pose": "neutral"}, "Diagnostic"),
        ({"diagnostic": False, "errors": ["bad"], "pose": "neutral"}, "errors"),
        ({"diagnostic": False, "errors": [], "pose": "hero"}, "neutral"),
    ):
        mp.write_text(json.dumps(bad))
        with pytest.raises(ValueError, match=msg):
            _validate_manifest_header(mp, {"variant": "mechanical", "parts": []})
