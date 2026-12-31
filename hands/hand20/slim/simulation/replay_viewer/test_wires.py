"""Checks of the wire check. Set REPLAY_MANIFEST, REPLAY_FILES (colon separated) and REPLAY_PIN to run the last ones on real recordings.

    python -m pytest slim/simulation/replay_viewer/test_wires.py -q
"""
from copy import deepcopy
import json
import os
from pathlib import Path

import numpy as np
import pytest

pytest.importorskip("fcl")
from slim import profile as P
from slim.simulation import rig as rigs
from slim.simulation.replay_viewer import contract as C, wires as W
from slim.wiring import routes, shapes

BALL = dict(shape="sphere", size_mm=[20], stand_mm=95)
FILES = [Path(p) for p in os.environ.get("REPLAY_FILES", "").split(":") if p.endswith(".replay.json")]
real = pytest.mark.skipif(not (FILES and os.environ.get("REPLAY_MANIFEST") and os.environ.get("REPLAY_PIN")), reason="set REPLAY_MANIFEST, REPLAY_FILES and REPLAY_PIN")


def test_many_points_measure_like_one():
    x = np.random.default_rng(1).uniform(-60, 60, (300, 3))
    for trial in (BALL, dict(shape="box", size_mm=[5, 12, 45]), dict(shape="cylinder", size_mm=[16, 40])):
        assert np.allclose(W.to_object(trial, x), [C.object_distance(trial, p) for p in x])


def test_a_pass_between_two_frames_is_found():
    def ball(x):
        return W.to_object(BALL, x).min()

    def least(points):
        track = np.array(points, float)[:, None]
        return W.between(track, np.array([ball(x) for x in track]), ball)
    mm, i = least([[-90, 0, 21], [-30, 0, 21], [30, 0, 21], [90, 0, 21]])      # 1 mm over the top, never seen in a frame
    assert .5 < mm <= 1 and i == 2
    assert least([[-90, 0, 19], [-30, 0, 19], [30, 0, 19], [90, 0, 19]])[0] < 0
    # Free fall past a point: the straight line misses the curve by g dt^2 / 8.
    fall = [[0, 40, -.5 * 9810 * (k * .033) ** 2] for k in range(4)]
    assert least(fall)[0] <= min(ball(np.array([p], float)) for p in fall) - 9810 * .033 ** 2 / 8 + 1e-6


def test_a_wire_is_never_bent_past_its_solved_travel():
    lo, hi = P._BY_NAME["index_pip"].limits
    for q in (lo - .003, hi + .003):
        with pytest.raises(ValueError, match="outside the solved travel"):
            shapes.crossing("index_pip", q)


def test_a_solved_angle_comes_back_unchanged():
    a = shapes._data()["thumb_mcp.angles"]
    assert abs(W.solved("thumb_mcp", float(a[4])) - shapes.crossing("thumb_mcp", float(a[4]))).max() < 1e-4
    assert abs(W.solved("thumb_mcp", float(a[4:6].mean())) - shapes.crossing("thumb_mcp", float(a[4:6].mean()))).max() < .05


def test_two_wires_drawn_into_each_other_show():
    line = np.c_[np.linspace(0, 30, 40), np.zeros((40, 2))]
    apart = [line + [0, k * routes.PITCH, 0] for k in range(4)]
    assert W.bundle_gap(apart) == pytest.approx(routes.PITCH - routes.OD, abs=1e-6)
    assert W.bundle_gap([*apart[:3], apart[2] + [0, .5, 0]]) == pytest.approx(.5 - routes.OD, abs=1e-6)


@pytest.fixture(scope="module")
def wired():
    return W.Wired(Path(os.environ["REPLAY_MANIFEST"]).parent, os.environ["REPLAY_PIN"])


def short(path, spoil=lambda f: None):
    """Three neighbouring frames of the hold, placed as `contract.check` places them."""
    doc = json.loads(path.read_text())
    doc = dict(trial=doc["trial"], verdict=doc["verdict"], frames=deepcopy(doc["frames"][80:83]))
    rig = rigs.load("slim")
    for f in doc["frames"]:
        spoil(f)
    return doc, [{k: C.matrix(f["palm_pos_mm"], f["palm_quat_wxyz"]) @ T for k, T in rig.sk.frames(rig.named(np.array(f["q_deg"]))).items()} for f in doc["frames"]]


@real
def test_every_wire_is_checked_and_only_known_pairs_are_exempt(wired):
    ends = {(f"loom_{b}", f"tap_{t}") for d in routes.CHAIN.values() for a, b in zip([j.name for j in d], [j.name for j in d][1:]) for t in (a, b)}
    assert {(a.names[0], b.names[0]) for a, b in wired.own} == ends
    assert len(wired.looms) == 25 and sum(len(wired.lines(b, P.pose({}))) for b in wired.looms) == 100
    assert {a.names[0] for p in wired.pairs for a in p if a.loom} == {b.names[0] for b in wired.looms}


@real
def test_a_planted_contact_is_caught(wired):
    plain = wired.check(*short(FILES[0]))
    assert not plain["wrong"]

    def into_a_wire(f):
        q = dict(zip(P.JOINTS, f["q_deg"]))
        x = shapes.world(q)["loom_index_dip"][1, 20]
        f["object_pos_mm"] = (C.matrix(f["palm_pos_mm"], f["palm_quat_wxyz"]) @ [*x, 1])[:3].tolist()
    assert any("loom_index_dip touch" in w for w in wired.check(*short(FILES[0], into_a_wire))["wrong"])

    def into_the_table(f):
        f["palm_pos_mm"] = [*f["palm_pos_mm"][:2], 0.]
    assert wired.check(*short(FILES[0], into_the_table))["least"]["wire_to_table"]["mm"] < 0

    def past_the_limit(f):
        f["q_deg"][P.JOINTS.index("index_pip")] = -.01
    with pytest.raises(ValueError, match="outside the solved travel"):
        wired.check(*short(FILES[0], past_the_limit))
