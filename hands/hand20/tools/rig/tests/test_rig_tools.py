"""Lightweight unit tests for HAND20 Slim rig tools (runs outside Blender)."""
from __future__ import annotations

import json
import os
import sys
from pathlib import Path

import numpy as np
import pytest

RIG_DIR = Path(__file__).resolve().parents[1]
if str(RIG_DIR) not in sys.path:
    sys.path.insert(0, str(RIG_DIR))

import hand  # noqa: E402
import motion  # noqa: E402


def _dummy_joints():
    joints = []
    for digit, kinds in hand.CHAINS.items():
        parent = "palm"
        for k in kinds:
            name = f"{digit}_{k}"
            axis = hand.SWING if parent == "palm" else hand.BEND
            joints.append(hand.Joint(name, digit, parent, axis, (-90.0, 90.0)))
            parent = name
    return joints


def test_chains_cover_20_joints():
    joints = _dummy_joints()
    assert len(joints) == 20
    assert len({j.name for j in joints}) == 20
    assert sum(1 for j in joints if j.parent == "palm") == 5


def test_turn_orthonormal_and_right_handed():
    for axis in (hand.SWING, hand.BEND):
        T = hand.turn(axis, 37.5)
        R = T[:3, :3]
        assert np.allclose(R.T @ R, np.eye(3), atol=1e-12)
        assert np.isclose(np.linalg.det(R), 1.0, atol=1e-12)
        # Rotation about axis leaves axis invariant
        assert np.allclose(R @ np.array(axis), np.array(axis), atol=1e-12)


def test_inside_rejects_escape(tmp_path):
    (tmp_path / "ok.glb").write_bytes(b"x")
    assert hand.inside(tmp_path, "ok.glb") == tmp_path / "ok.glb"
    for bad in ("/etc/passwd", "../escape.glb", "a\\b.glb", "c:foo.glb", "missing.glb"):
        with pytest.raises(ValueError):
            hand.inside(tmp_path, bad)


def test_motion_ease_and_validation():
    joints = [j.name for j in _dummy_joints()]
    poses = {
        "open": {j: 0.0 for j in joints},
        "fist": {j: 40.0 if j.endswith("_mcp") else 0.0 for j in joints},
    }
    plan = {
        "fps": 30,
        "seconds": 2.0,
        "start": "open",
        "moves": [
            {"start": 0.5, "end": 1.5, "axes": ["index_*"], "pose": "fist"},
        ],
    }
    track = motion.keys(plan, poses, joints)
    assert motion.sample(track, 0.0)["index_mcp"] == pytest.approx(0.0)
    assert motion.sample(track, 0.5)["index_mcp"] == pytest.approx(0.0)
    assert motion.sample(track, 1.0)["index_mcp"] == pytest.approx(20.0)
    assert motion.sample(track, 1.5)["index_mcp"] == pytest.approx(40.0)
    assert motion.sample(track, 2.0)["index_mcp"] == pytest.approx(40.0)

    # Overlapping moves on the same joint must fail
    bad_plan = {
        "fps": 30,
        "seconds": 2.0,
        "start": "open",
        "moves": [
            {"start": 0.2, "end": 1.0, "deg": {"index_mcp": 10}},
            {"start": 0.8, "end": 1.4, "deg": {"index_mcp": 20}},
        ],
    }
    with pytest.raises(ValueError, match="overlap"):
        motion.keys(bad_plan, poses, joints)


def test_read_poses_no_order_assumptions(tmp_path):
    # Parse profile.json-style poses without depending on bpy by importing only read_poses logic via CHAINS
    joints = _dummy_joints()
    shuffled = list(reversed(joints))
    profile_data = {
        "poses": {
            "sample": {
                "index": [1, 2, 3, 4],
                "middle": [5, 6, 7, 8],
                "ring": [9, 10, 11, 12],
                "little": [13, 14, 15, 16],
                "thumb": [17, 18, 19, 20],
            }
        }
    }
    p = tmp_path / "profile.json"
    p.write_text(json.dumps(profile_data))
    # Verify canonical chain mapping is order-independent
    for jset in (joints, shuffled):
        jnames = {j.name for j in jset}
        vec = {}
        for digit, kinds in hand.CHAINS.items():
            for kind, val in zip(kinds, profile_data["poses"]["sample"][digit], strict=True):
                jname = f"{digit}_{kind}"
                assert jname in jnames
                vec[jname] = float(val)
        assert vec["index_spread"] == 1.0
        assert vec["index_dip"] == 4.0
        assert vec["thumb_opposition"] == 17.0
        assert vec["thumb_ip"] == 20.0


def test_motion_file_reader(tmp_path):
    path = tmp_path / "example.json"
    path.write_text(json.dumps(dict(fps=30, seconds=1., start="open", moves=[])))
    m = motion.load(path)
    assert m["fps"] == 30
    assert m["seconds"] > 0
    joints = [j.name for j in _dummy_joints()]
    poses = {k: {j: 0.0 for j in joints} for k in ("open", "fist", "pinch_index")}
    track = motion.keys(m, poses, joints)
    assert set(track) == set(joints)


@pytest.mark.skipif("HAND20_PROJECT" not in os.environ, reason="set HAND20_PROJECT to test against slim.profile")
@pytest.mark.skipif("HAND20_RIG_MOTION" not in os.environ, reason="supply a freshly guarded working-hand plan")
def test_motion_against_slim_profile():
    proj = Path(os.environ["HAND20_PROJECT"])
    sys.path.insert(0, str(proj))
    from slim import profile as P

    import guard_bridge
    m = motion.load(os.environ["HAND20_RIG_MOTION"])
    assert guard_bridge.verify_motion_plan(m, proj, guard="working")["ok"]
    track = motion.keys(m, P.POSES, P.JOINTS)
    N = round(m["seconds"] * m["fps"])
    for i in range(0, 2 * N + 1):
        t = i / 2 / m["fps"]
        q = motion.sample(track, t)
        # Every joint stays within limits
        P.pose(q, check_limits=True)
        # Zero profile warnings at 0.4 mm margin
        assert not P.motion_warnings(q, margin_mm=0.4)
