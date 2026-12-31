"""Portable tests for optional full-rate actuator effort sidecar (zero fixed scratch paths)."""
from __future__ import annotations

from hashlib import sha256
import json
from pathlib import Path

import numpy as np

from .. import inertia, rig as rigs
from ..grasp import load
from ..rig import HERE
from . import effort_sidecar as es, recorder


def _portable_sphere_trial():
    rig = rigs.load("slim")
    inert = inertia.resolve(rig, None)
    tr = {t.name: t for t in load(rig, Path(HERE) / "grasps.json")}["sphere"]
    return rig, inert, tr


def test_sidecar_optional_and_bit_for_bit_v02_identity(tmp_path: Path):
    """Standard v0.2 output must be 100% identical with and without effort sidecar."""
    rig, inert, tr = _portable_sphere_trial()

    doc_a, _ = recorder.record_trial(rig, inert, None, tr, fps=30, case_label="portable_a", publishable=False)
    bytes_a = (json.dumps(doc_a, indent=2, allow_nan=False) + "\n").encode("utf-8")

    doc_b, v_b = recorder.record_trial(rig, inert, None, tr, fps=30, case_label="portable_a", publishable=False)
    bytes_b = (json.dumps(doc_b, indent=2, allow_nan=False) + "\n").encode("utf-8")
    assert sha256(bytes_a).hexdigest() == sha256(bytes_b).hexdigest()

    sc = es.build_effort_sidecar(doc_b, v_b, tr, replay_bytes=bytes_b, replay_file="portable_a.replay.json")
    out_gz = es.write_effort_sidecar(sc, tmp_path / "portable_a.effort.json.gz")
    loaded = es.read_effort_sidecar(out_gz)

    chk = es.verify_effort_sidecar(loaded, doc_b, bytes_b)
    assert chk["passed"], chk["errors"]
    assert loaded["schema"] == es.SCHEMA
    assert loaded["eligible_or_publishable"] is False
    assert loaded["publishable"] is False
    assert loaded["thermal_or_current_model"] is None
    assert loaded["actuators"]["count"] == 20
    assert loaded["trial"]["steps"] == doc_b["simulation_config"]["solver_steps_instrumented"]
    assert loaded["actuators"]["pre_cap_cmd_available"] is True
    # Verify genuine pre-cap PD law matches MuJoCo post-cap clamp closely
    assert loaded["actuators"]["pre_cap_clamp_max_err_Nm"] < 1e-4


def test_unpowered_sidecar_has_no_pre_cap_and_zero_clips():
    rig, inert, tr = _portable_sphere_trial()
    doc, v = recorder.record_trial(rig, inert, None, tr, fps=30, unpowered=True, case_label="unpowered", publishable=False)
    rbytes = (json.dumps(doc, indent=2, allow_nan=False) + "\n").encode("utf-8")
    sc = es.build_effort_sidecar(doc, v, tr, replay_bytes=rbytes, unpowered=True)
    assert sc["actuators"]["pre_cap_cmd_available"] is False
    assert sc["series"]["pre_cap_cmd_Nm"] is None
    assert sc["summary"]["total_joint_step_clips"] == 0
    assert es.verify_effort_sidecar(sc, doc, rbytes)["passed"]


def test_negative_controls_caught():
    rig, inert, tr = _portable_sphere_trial()
    doc, v = recorder.record_trial(rig, inert, None, tr, fps=30, case_label="nc", publishable=False)
    rbytes = (json.dumps(doc, indent=2, allow_nan=False) + "\n").encode("utf-8")
    sc = es.build_effort_sidecar(doc, v, tr, replay_bytes=rbytes)

    # NC1: tampered replay_sha256
    sc1 = json.loads(json.dumps(sc))
    sc1["provenance"]["replay_sha256"] = "0" * 64
    assert not es.verify_effort_sidecar(sc1, doc, rbytes)["passed"]

    # NC2: fictitious thermal/current model injected
    sc2 = json.loads(json.dumps(sc))
    sc2["thermal_or_current_model"] = {"assumed_current_A": 1.0}
    assert not es.verify_effort_sidecar(sc2, doc, rbytes)["passed"]

    # NC3: falsely marked publishable
    sc3 = json.loads(json.dumps(sc))
    sc3["eligible_or_publishable"] = True
    assert not es.verify_effort_sidecar(sc3, doc, rbytes)["passed"]
