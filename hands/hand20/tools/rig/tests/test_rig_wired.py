"""Unit tests and negative controls for 355-part rigid & 412-part wired rig tools."""
from __future__ import annotations

import os
import sys
from pathlib import Path

import numpy as np
import pytest

RIG_DIR = Path(__file__).resolve().parents[1]
if str(RIG_DIR) not in sys.path:
    sys.path.insert(0, str(RIG_DIR))

import hand  # noqa: E402
import wires  # noqa: E402


def test_tube_sweep_manifold_and_centerline_recovery():
    t = np.linspace(0.0, 1.0, 46)
    # 4 parallel curved conductors in metres
    pts = np.stack([
        np.c_[0.001 * w * np.ones_like(t), 0.04 * t, 0.008 * np.sin(np.pi * t)]
        for w in range(4)
    ])
    r = 0.000315
    faces = wires.tube_topology(4, 46, sides=10)
    verts = wires.sweep_tubes(pts, r, np.array([1.0, 0.0, 0.0]), sides=10)
    mq = wires.mesh_quality(verts, faces, 4, 46, 10, r)
    assert mq["ok"] is True
    assert mq["non_manifold_edges"] == 0
    assert mq["max_radius_err"] < 1e-6

    rec = wires.recover_centerlines(verts, 4, 46, sides=10)
    assert np.allclose(rec, pts, atol=1e-12)


def test_negative_control_mesh_quality_catches_radius_and_nan():
    t = np.linspace(0.0, 1.0, 12)
    pts = np.stack([np.c_[np.zeros_like(t), 0.02 * t, np.zeros_like(t)]])
    r = 0.000315
    faces = wires.tube_topology(1, 12, sides=8)
    verts = wires.sweep_tubes(pts, r, np.array([1.0, 0.0, 0.0]), sides=8)
    # Wrong radius expectation must fail
    bad_r = wires.mesh_quality(verts, faces, 1, 12, 8, r * 2.0)
    assert bad_r["ok"] is False
    # NaN vertex must fail
    verts_nan = verts.copy()
    verts_nan[0, 0] = np.nan
    assert wires.mesh_quality(verts_nan, faces, 1, 12, 8, r)["ok"] is False


def test_world_to_link_inverts_rigid_frame():
    T = hand.turn(hand.SWING, 35.0)
    T[:3, 3] = [0.012, -0.045, 0.007]
    v_local = np.array([[0.001, 0.002, 0.003], [-0.004, 0.005, -0.001]])
    v_world = v_local @ T[:3, :3].T + T[:3, 3]
    recovered = hand.world_to_link(v_world, T)
    assert np.allclose(recovered, v_local, atol=1e-12)


@pytest.mark.skipif("HAND20_PROJECT" not in os.environ, reason="set HAND20_PROJECT to test against slim.profile & slim.wiring")
def test_named_poses_and_wiring():
    proj = Path(os.environ["HAND20_PROJECT"])
    sys.path.insert(0, str(proj))
    from slim import profile as P
    from slim.wiring import routes, shapes

    for pname in ("neutral", "open", "pinch_index", "fist"):
        q = P.pose(pname, check_limits=True)
        assert not P.motion_warnings(q, margin_mm=0.4)
        W = shapes.world(pname, tails=True)
        assert len(W) == len(routes.CROSSINGS) + 2 * len(routes.CHAIN)
        for name, pts in W.items():
            assert pts.shape[0] == routes.WIRES
            assert np.isfinite(pts).all()
            lens = wires.arc_lengths_mm(pts)
            assert all(L > 5.0 for L in lens)
