"""Checks of the PIP layout study. Each has a case that must fail, so a passing run means something."""
import json
from pathlib import Path

import numpy as np
import pytest

from slim.wiring import rod, routes
from verification.pip_route import layout as L, verify
from verification.pip_route.skin import Glove
from verification.pip_route.stability import stiffness

HERE = Path(__file__).parent


def settled(route, digit, q, nodes=30):
    name = f'{digit}_pip'
    x, info = L.follow(name, route, [55., 85., q] if q > 85 else [q], nodes, 400, 1e-6)[q]
    return x, L.lengths(name, route) / (nodes - 1), info


@pytest.mark.parametrize('digit', L.DIGITS)
def test_candidate_fits_the_foil_and_clears_the_mcp_strip(digit):
    r = verify.load('own')[digit]
    assert L.foil(r) >= L.MARGIN and L.strips(r) >= 2.
    assert L.foil(L.ROUTES['route168']) < 0                      # the older layout hangs off the foil


def test_stiffness_matches_the_released_energy():
    r, n = L.ROUTES['pip175'], 'middle_pip'
    x, h, _ = settled(r, 'middle', 110., 16)
    rows = []
    for w in range(4):
        for k in range(2, 14):
            g = []
            for s in (1e-4, -1e-4):
                y = x.copy()
                y[w, k, 0] += s
                g.append(rod._assemble(y[None], h[None], routes.OD, ())[1][0].reshape(4, 12, 3)[..., 0].ravel())
            rows.append((g[0] - g[1]) / 2e-4)
    H = np.array(rows)
    assert stiffness(x, h) == pytest.approx(np.linalg.eigvalsh((H + H.T) / 2)[0] / h.mean(), rel=.02)


def solved(route, digit, nodes=44):
    s = routes.solve(f'{digit}_pip', route, nodes=nodes, step=14.)
    return {q: x for q, (x, _) in s['shapes'].items()}, s['lengths'] / (nodes - 1)


@pytest.mark.parametrize('digit', L.DIGITS)
def test_candidate_stays_flat_and_keeps_its_radius(digit):
    X, h = solved(verify.load('own')[digit], digit)
    assert min(stiffness(x, h) for x in X.values()) > 0 and min(L.radius(x) for x in X.values()) >= 7.
    assert min(L.segments_gap(x, L.mcp_wires(digit)) for x in X.values()) - routes.OD >= .37


def test_route172_middle_fails_the_same_checks():
    X, h = solved(L.ROUTES['route172'], 'middle')
    assert stiffness(X[110.], h) < 0 and min(L.radius(x) for x in X.values()) < 7.


def test_knit_left_on_a_flat_sheet(tmp_path):
    y, z = (a.ravel() for a in np.meshgrid(np.arange(-5, 5, .1), np.arange(-5, 5, .1)))
    p = np.stack([np.zeros_like(y), y, z], 1)
    np.savez(tmp_path / 's.npz', p=p, n=np.tile([-1., 0, 0], (len(p), 1)), t=np.full(len(p), .4))
    left, full = Glove(tmp_path / 's.npz').left(np.array([[1., 0, 0], [.2, 0, 0], [50., 0, 0]]))
    assert left[:2] == pytest.approx([1 - routes.OD / 2, .2 - routes.OD / 2]) and np.isinf(left[2]) and full[0] == .4


def test_study_changes_no_released_layout():
    assert routes.LAYOUT['pip'] == L.ROUTES['route172']


def test_recorded_results_belong_to_the_recorded_candidates():
    rows = json.loads((HERE / 'results.json').read_text())
    for name, digits in rows['routes'].items():
        for d, v in digits.items():
            assert v == list(vars(verify.load(name)[d]).values())
