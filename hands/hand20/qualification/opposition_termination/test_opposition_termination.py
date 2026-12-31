"""Guards for a trial. The heights come from the solver, so the tests keep it honest and keep production untouched."""
import json
from pathlib import Path

import numpy as np
import pytest

from qualification.opposition_termination import study
from qualification.opposition_wire_jig import jig
from slim.wiring import rod, routes, shapes

R = json.loads((Path(__file__).parent / 'results.json').read_text())
S = R['summary']


def test_height_is_put_back_even_after_an_error():
    keep = routes.TERM, routes.WIRE_X
    with pytest.raises(ZeroDivisionError), study.height(.30):
        assert routes.WIRE_X == pytest.approx(-(9.55 + .30 + .63 / 2))
        assert study.solids(0., False)[0].x0 == pytest.approx(-9.85)
        assert study.solids(0., True)[0].x0 == pytest.approx(-9.55)
        1 / 0
    assert (routes.TERM, routes.WIRE_X) == keep == (.5, -10.365)


def test_no_imaginary_walls():
    assert not any(isinstance(w, rod.Wall) for q in (-20., 85.) for w in study.solids(q, False))


def test_banded_solve_is_the_production_solve():
    r = jig.CANDIDATE
    x = shapes.crossing(jig.JOINT, 40.)
    h = np.array([routes.wire_length(jig.JOINT, r, o) for o in routes.OFFSETS]) / (x.shape[1] - 1)
    x = rod.pin(routes.carry(x, jig.JOINT, 40., 42.5), routes.start_strip(r), routes.ends(jig.JOINT, 42.5, r), h)
    a, b = (f(x, h, routes.OD, study.solids(42.5, False), 4000, 1e-6) for f in (rod.relax, study.relax))
    assert np.abs(a[0] - b[0]).max() < 1e-8
    assert a[1]['energy'] == pytest.approx(b[1]['energy'], abs=1e-10)


def test_every_sweep_is_complete_and_converged():
    assert len(study.GRID) == 43 and np.diff(study.GRID).max() == 2.5
    for name, v in S.items():
        assert v['complete'] and v['residual'] <= 1e-6, name


def test_what_the_report_says():
    out = lambda c: [S[c]['furthest_out'][s][0] for s in ('fixed', 'moving')]
    assert out('back050_t50_n87')[0] > study.ZONE > out('back050_t38_n87')[0] > out('back050_t30_n87')[0]
    assert study.ZONE - out('back050_t38_n87')[0] < .02                  # too close to call a pass
    assert all(max(out(c)) > study.LANE_END + .15 for c in S)            # nothing meets 10.85
    assert all(max(v['fixed'], v['moving']) > study.LANE_END + .1 for v in R['route_screen_at_030'].values())
