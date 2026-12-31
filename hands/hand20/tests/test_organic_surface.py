"""Surface engine of the Pearl skin, no mechanism needed."""
import numpy as np
import pytest

from handcad.organic_surface import Cage, solid, solve_limits


def _ball(n=3):
    """Closed quad box, blown up to radius 10."""
    ids, points, quads = {}, [], []

    def at(p):
        return ids.setdefault(p, len(ids)) if p in ids or points.append(p) is None else ids[p]
    for axis in range(3):
        for side in (0, n):
            for i in range(n):
                for j in range(n):
                    q = []
                    for u, v in ((i, j), (i + 1, j), (i + 1, j + 1), (i, j + 1)):
                        p = [0, 0, 0]
                        p[axis], p[(axis + 1) % 3], p[(axis + 2) % 3] = side, u, v
                        q.append(at(tuple(p)))
                    quads.append(tuple(q if side else q[::-1]))
    P = np.array(points, float) - n / 2
    return Cage(quads, len(P)), 10 * P / np.linalg.norm(P, axis=1)[:, None]


def test_limit_surface_meets_targets_and_sews_shut():
    cage, target = _ball()
    C = solve_limits(cage, target, target)
    assert np.abs(cage.limit @ C - target).max() < 1e-9
    body = solid(cage, C)
    assert body.isValid() and len(body.Shells()) == 1
    assert body.Volume() == pytest.approx(4 / 3 * np.pi * 1000, rel=.04)


def test_sampled_normals_point_outward():
    cage, target = _ball()
    C = solve_limits(cage, target, target)
    S, Su, Sv = cage.sampler(4)
    N = np.cross(Su @ C, Sv @ C)
    assert (np.einsum("ij,ij->i", S @ C, N) > 0).all()
