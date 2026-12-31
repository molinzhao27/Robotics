"""Guards for the thin wire trial."""
import json
from pathlib import Path

import numpy as np
import pytest

from qualification.opposition_termination import center, study, wire_od as w
from slim.wiring import rod, routes

R = json.loads((Path(__file__).parent / 'wire_od.json').read_text())
S = R['sweeps']
SPOT = lambda key: R['spots'][key]['out']


def test_diameter_moves_both_clamps_and_is_put_back():
    keep = routes.OD, routes.WIRE_X
    with pytest.raises(ZeroDivisionError), w.wire(.406):
        axis = -(10.05 + .203)
        assert routes.start_strip(w.SHORT)[0][0][0] == pytest.approx(axis)
        for q in (-20., 85.):
            T = np.linalg.inv(routes._relative(w.OPP, q))
            assert all((T[:3, :3] @ p + T[:3, 3])[0] == pytest.approx(axis) for p, _ in routes.ends(w.OPP, q, w.SHORT))
        1 / 0
    assert (routes.OD, routes.WIRE_X) == keep == (.63, -10.365)


def test_real_solids_only_with_the_full_disc():
    for q in (-20., 85.):
        s = w.solids(w.OPP, q)
        assert [type(v) for v in s] == [rod.Can] * 4 + [rod.Box]
        assert [v.x0 for v in s[:2]] == pytest.approx([-10.05] * 2) and [v.radius for v in s[:2]] == [8., 8.]
    assert all(isinstance(v, rod.Can) for v in w.solids(w.CMC, 0.))


def test_control_is_the_same_as_the_first_study():
    old = json.loads((Path(__file__).parent / 'results.json').read_text())['summary']['back050_t50_n87']['furthest_out']
    assert S['back050_od630_n87']['full']['out'] == [old['fixed'], old['moving']]


def test_trial_rows_fit_on_the_motors():
    assert all(center.strips_ok(r) for r in (w.SHORT, w.LONG, w.BACK))


def test_sweeps_are_complete_and_opposition_converged():
    assert all(v['complete'] for v in S.values())
    assert all(v['full']['residual'] <= 1e-6 for k, v in S.items() if not k.startswith('cmc'))
    assert all(v['residual'] <= 1e-6 for v in R['spots'].values())


def test_what_the_report_says():
    peak = lambda k, span: max(v for v, _ in S[k][span]['out'])
    for od in (406, 450, 500):                                        # today's trial route: inside 11.25, never inside 10.85
        assert study.LANE_END + .2 < peak(f'back050_od{od}_n87', 'full') < study.ZONE - .1
    assert peak('short_od406_n87', 'reserved') < study.LANE_END < peak('short_od406_n87', 'full')
    assert 0 < study.LANE_END - max(SPOT('short_od0.406_trim+0.0_q77.5_n131')) < .01      # no real margin
    assert max(SPOT('short_od0.450_trim+0.0_q77.5_n87')) > study.LANE_END
    assert S['double_od406_n44']['two_way'] > .2                      # rejected, two shapes
    assert min(max(SPOT(f'cmc_od{o}_trim+0.0_q-15_n87')) for o in ('0.630', '0.406')) > 12.3
