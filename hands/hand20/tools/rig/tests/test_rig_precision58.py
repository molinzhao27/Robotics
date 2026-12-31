"""Lightweight unit tests for HAND20 Slim precision58 412-part wired rig tools."""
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
import motion  # noqa: E402
import wires  # noqa: E402


def test_tube_sweep_manifold_and_centerline_recovery():
    t = np.linspace(0.0, 1.0, 46)
    pts = np.stack([np.c_[0.001 * w * np.ones_like(t), 0.04 * t, 0.008 * np.sin(np.pi * t)] for w in range(4)])
    r = 0.000315
    faces = wires.tube_topology(4, 46, sides=10)
    verts = wires.sweep_tubes(pts, r, np.array([1.0, 0.0, 0.0]), sides=10)
    mq = wires.mesh_quality(verts, faces, 4, 46, 10, r)
    assert mq["ok"] is True
    assert mq["non_manifold_edges"] == 0
    assert np.allclose(wires.recover_centerlines(verts, 4, 46, sides=10), pts, atol=1e-12)


def test_negative_controls_mesh_quality_and_path_escape(tmp_path):
    t = np.linspace(0.0, 1.0, 12)
    pts = np.stack([np.c_[np.zeros_like(t), 0.02 * t, np.zeros_like(t)]])
    r = 0.000315
    faces = wires.tube_topology(1, 12, sides=8)
    verts = wires.sweep_tubes(pts, r, np.array([1.0, 0.0, 0.0]), sides=8)
    assert wires.mesh_quality(verts, faces, 1, 12, 8, r * 2.0)["ok"] is False
    verts_nan = verts.copy()
    verts_nan[0, 0] = np.nan
    assert wires.mesh_quality(verts_nan, faces, 1, 12, 8, r)["ok"] is False
    with pytest.raises(ValueError):
        hand.inside(tmp_path, "../escape.glb")


@pytest.mark.skipif("HAND20_PROJECT" not in os.environ, reason="set HAND20_PROJECT to test against precision58")
def test_precision58_44_staged_paths_and_wiring():
    proj = Path(os.environ["HAND20_PROJECT"])
    sys.path.insert(0, str(proj))
    from slim import profile as P, reach
    from slim.wiring import shapes

    table = reach.load_table()
    assert len(reach.list_paths(table=table)) == 44
    for pname in ("neutral", "open", "personal", "pinch_index", "pinch_middle", "pinch_ring", "pinch_little", "fist"):
        W = shapes.world(pname, tails=True)
        assert len(W) == 25
        for pts in W.values():
            assert pts.shape[0] == 4 and np.isfinite(pts).all()
