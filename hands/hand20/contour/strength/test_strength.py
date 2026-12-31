"""Analytical solver controls and recorded Contour feasibility evidence checks."""
import json
from pathlib import Path

import cadquery as cq
import numpy as np
import pytest

from contour.strength import fem, study

HERE = Path(__file__).parent
D_H900 = fem.elasticity(197000., 0.272)


@pytest.fixture(scope='module')
def bar():
    return fem.mesh(cq.Solid.makeBox(1.2, 12.0, 7.6, (0, 0, -3.8)), lambda *_: 1.0)


def test_patch(bar):
    H = np.array([[1., 2, 3], [4, 5, 6], [7, 8, 10]]) * 1e-5
    u = bar.xyz @ H.T
    e = (H + H.T) / 2
    exact = D_H900 @ [e[0, 0], e[1, 1], e[2, 2], 2*e[0, 1], 2*e[1, 2], 2*e[0, 2]]
    s, scat = fem.stress(bar, D_H900, u)
    assert np.allclose(s, exact, atol=1e-7) and scat.max() < 1e-7


def test_hand_calcs():
    h = study.hand_calcs()
    assert h['MR106_loctite_axial_shear_MPa']['0.35_Nm'] == pytest.approx(0.231, abs=0.005)
    assert h['wire_cheek_5N_side_couple_N'] == pytest.approx(31.4, abs=0.5)
    assert h['bridge_rod_pin_force_5N_side_N'] == pytest.approx(79.7, abs=1.0)


def test_recorded_results():
    r = json.loads((HERE / 'results.json').read_text())
    assert r['release'] is False
    assert len(r['mcp_cap_runs']) >= 6 and len(r['bridge_dorsal_runs']) >= 3
    for run in r['mcp_cap_runs'] + r['bridge_dorsal_runs']:
        assert run['mesh_volume_mm3'] == pytest.approx(run['cad_volume_mm3'], rel=2e-3)
        for c in run['cases'].values():
            assert c['relative_residual'] < 1e-6 and c['force_balance_error'] < 1e-6
    ccx = r['crosscheck_solver_ccx']
    assert max(ccx['peak_difference'].values()) < 1e-3
    assert ccx['displacement_field_difference'] < 1e-4
