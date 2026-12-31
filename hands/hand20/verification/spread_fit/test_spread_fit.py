"""Targeted unit tests for hand20/verification/spread_fit/audit.py."""
from __future__ import annotations

import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

import pytest

from slim.wiring import routes
import audit as SF

# Archived pre-route172 spread route (slack=1.76 mm before the -0.60 mm trim was adopted into production).
HIST_PRE_ROUTE172_SPREAD = routes.Route(46.6, 2.91, 0.06, -4.5, -5.78, 32.84, 1.76, 0.3)


def test_historical_pre_route172_index_spread_trim_reduces_protrusion_and_converges():
    """Historical replay of archived pre-route172 spread route (1.76 -> 1.16 mm) with unchanged thresholds."""
    base = SF.solve_crossing_trim(
        "index_spread", 0.0, route=HIST_PRE_ROUTE172_SPREAD, with_phantom=False, check_reverse=False
    )
    cand = SF.solve_crossing_trim(
        "index_spread", -0.6, route=HIST_PRE_ROUTE172_SPREAD, with_phantom=False, check_reverse=True
    )
    for sol in (base, cand):
        assert all(v["residual"] <= 1e-5 for v in sol["solved"].values())
        assert all(s > 0.5 for s in sol["min_slack_mm"])
    p_base = max(v["protrusion_past_outer_x_mm"] for v in base["solved"].values())
    p_cand = max(v["protrusion_past_outer_x_mm"] for v in cand["solved"].values())
    assert p_cand < p_base - 0.30
    assert cand["reverse_hysteresis_mm"] < 0.01
    assert min(v["min_R_mm"] for v in cand["solved"].values()) >= 8.0


@pytest.mark.parametrize("name", ("index_spread", "middle_spread", "ring_spread", "little_spread"))
def test_live_spread_crossings_converge_across_full_travel(name):
    """Live production routes.route(name) (trim=0.0) must converge across all angles without phantom walls."""
    sol = SF.solve_crossing_trim(name, 0.0, with_phantom=False, check_reverse=True)
    assert all(v["residual"] <= 1e-5 for v in sol["solved"].values())
    assert all(s > 0.5 for s in sol["min_slack_mm"])
    assert sol["reverse_hysteresis_mm"] < 0.01
    assert min(v["min_R_mm"] for v in sol["solved"].values()) >= 8.0
    assert min(v["wire_to_wire_gap_mm"] for v in sol["solved"].values()) > -1e-3
