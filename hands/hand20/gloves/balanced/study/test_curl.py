"""python -m pytest -q gloves/balanced/study/test_curl.py   (from hands/hand20, about 1 minute)"""
import sys
from pathlib import Path

import numpy as np
import trimesh

ROOT = Path(__file__).resolve().parents[3]
sys.path[:0] = [str(ROOT), str(ROOT / "tests"), str(Path(__file__).resolve().parent)]
import curl  # noqa: E402
from deep_grip import register  # noqa: E402
from handcad import balanced_shape as B  # noqa: E402
from slim import balanced  # noqa: E402
from test_balanced import _crossings  # noqa: E402


def outer(shape, n=9):
    """Welded triangles of the outer skin above the hem."""
    S = shape.layout.cage.sampler(n)[0] @ shape.control
    k = np.arange(n - 1)
    a = (k[:, None] * n + k[None]).ravel()
    quad = np.concatenate([np.c_[a, a + 1, a + n + 1], np.c_[a, a + n + 1, a + n]])
    f = (quad[None] + np.arange(len(shape.layout.cage.quads))[:, None, None] * n * n).reshape(-1, 3)
    return trimesh.Trimesh(S, f[S[f][:, :, 1].mean(1) > balanced.RIG.hem], process=False)


def test_crease_keeps_order_and_leaves_the_far_ends_alone():
    y, h, bend = np.linspace(-15, 15, 121), 9., np.radians(95)
    p = np.array([curl.crease(v, h, bend, 15., 15.)[0] for v in y])
    step = np.linalg.norm(np.diff(p, axis=0), axis=1)
    assert step.min() > .01 and step.max() < 1.5 * np.median(step), "rings pass each other or jump"
    far = np.array([np.cos(bend), -np.sin(bend)]) * 15 + 9. * np.array([-np.sin(bend), -np.cos(bend)])
    assert np.allclose(p[0], (-15, -9)) and np.allclose(p[-1], far, atol=1e-6)


def test_study_leaves_the_released_fit_alone():
    released, before = B.targets, B.fit.__wrapped__(balanced.RIG, "neutral").control
    pose = register(.55)
    shape = curl.fit_curl(balanced.RIG, pose)
    assert not _crossings(outer(shape)), "the study drape passes through itself"
    assert _crossings(outer(B.fit.__wrapped__(balanced.RIG, pose))), "the released drape is the control that should"
    assert B.targets is released and balanced.RIG.web_fill
    assert np.array_equal(B.fit(balanced.RIG, "neutral").control, before)
