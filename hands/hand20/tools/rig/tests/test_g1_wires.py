"""The shape-key mesh follows the CAD curves even when the number of biarcs changes."""
import os
import sys
from pathlib import Path

import numpy as np
import pytest

RIG = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(RIG))
sys.path.insert(0, os.environ.get("HAND20_PROJECT", str(RIG.parents[1])))
import motion  # noqa: E402
import wires  # noqa: E402
from slim.architecture import motion_guard as G  # noqa: E402
from slim.wiring import routes, shapes  # noqa: E402


@pytest.mark.parametrize("crossing", routes.CROSSINGS)
def test_solved_rod_midpoints_biarc_joins_and_guard(crossing):
    angles = shapes._data()[crossing + ".angles"]
    samples = [angles[0], 0., angles[-1], (angles[0] + angles[1]) / 2]
    if crossing == "thumb_cmc":
        samples.append(60.)
    topology = set()
    for angle in samples:
        raw = shapes._tails(shapes.crossing(crossing, angle))
        centers = wires.moving_centerlines_mm(raw)
        topology.add(centers.shape)
        np.testing.assert_array_equal(centers[:, [0, 1, -2, -1]], raw[:, [0, 1, -2, -1]])
        mid = (raw[:, 1:-2] + raw[:, 2:-1]) / 2
        np.testing.assert_array_equal(centers[:, 2:-2:wires.ARC_STEPS], mid)
        assert np.all(np.linalg.norm(np.diff(centers, axis=1), axis=-1) > 0.)
        for x, line in zip(raw, centers, strict=True):
            # One chord per guard arc exposes every true join independently.
            knots = G._moving_curve(x, tails=True, sag=1e3)[1:-1]
            candidates = line[2:-2:wires.ARC_STEPS // 2]
            assert np.linalg.norm(knots[:, None] - candidates, axis=-1).min(axis=1).max() < 1e-10
        assert wires.guard_error_mm(centers, raw) < 0.0021
    assert len(topology) == 1


def test_straight_segments_have_distinct_rings_and_invalid_geometry_fails():
    x = np.zeros((1, 7, 3))
    x[0, :, 1] = [-2., 0., 1., 2., 3.1, 4., 5.]
    y = wires.moving_centerlines_mm(x)
    assert np.all(np.diff(y[0, :, 1]) > 0.)
    assert wires.guard_error_mm(y, x) < 1e-12
    x[:, 2] = x[:, 1]
    with pytest.raises(ValueError, match="zero-length"):
        wires.moving_centerlines_mm(x)
    x[:, 2] = np.nan
    with pytest.raises(ValueError, match="finite"):
        wires.moving_centerlines_mm(x)
    bend = np.array([[[-2, 0, 0], [0, 0, 0], [2, 0, 0], [2, 2, 0], [2, 4, 0]]], float)
    with pytest.raises(ValueError, match="chord tolerance"):
        wires.moving_centerlines_mm(bend)


def test_round_trip_float32_outward_walls_and_guard_negative_control():
    raw = shapes._tails(shapes.crossing("thumb_cmc", 60.))
    c = wires.moving_centerlines_mm(raw)
    nw, nn, _ = c.shape
    r = routes.OD / 2000.
    v = wires.sweep_tubes(c * 1e-3, r, np.array([1., 0., 0.])).astype("f4").astype(float)
    faces = wires.tube_topology(nw, nn)
    assert wires.mesh_quality(v, faces, nw, nn, 10, r)["ok"]
    p, q, z = v[faces[:2]].transpose(1, 0, 2)
    outward = p - c[0, 0] * 1e-3
    assert np.all(np.sum(np.cross(q - p, z - p) * outward, axis=1) > 0.)
    got = wires.recover_centerlines(v * 1e3, nw, nn)
    assert wires.guard_error_mm(got, raw) < 0.0021
    assert wires.guard_error_mm(raw, raw) > 0.003
    got[0, nn // 2, 0] += 0.1
    assert wires.guard_error_mm(got, raw) > 0.003
    with pytest.raises(ValueError, match="topology"):
        wires.recover_centerlines(v[:-1], nw, nn)


def test_batched_transport_matches_sequential_minimum_rotation():
    c = wires.moving_centerlines_mm(shapes._tails(shapes.crossing("thumb_cmc", 60.)))[0]
    n, b = wires._bishop_frames(c, np.array([1., 0., 0.]))
    t = np.gradient(c, axis=0)
    t /= np.linalg.norm(t, axis=1, keepdims=True)
    reference = [n[0]]
    for a, z in zip(t[:-1], t[1:], strict=True):
        v = np.cross(a, z)
        prev = reference[-1]
        reference.append(prev + np.cross(v, prev) + np.cross(v, np.cross(v, prev)) / (1 + a @ z))
    np.testing.assert_allclose(n, reference, atol=1e-11, rtol=0.)
    np.testing.assert_allclose(np.cross(n, b), t, atol=1e-11)


def test_fractional_knots_do_not_turn_holds_into_slow_motion():
    track = {"bend": [(0., 0.), (0.318, 0.), (0.746, 0.0008), (1.2, 0.0008), (1.58, 40.)]}
    keep = wires.select_crossing_frames(track, "bend", 30, 2.)
    q = np.array([motion.sample(track, i / 30.)["bend"] for i in range(60)])
    assert len(keep) < len(q)
    np.testing.assert_array_equal(np.interp(np.arange(1, 61), keep, q[np.array(keep) - 1]), q)
