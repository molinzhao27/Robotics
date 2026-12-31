"""Unit and regression tests for HAND20 Slim *_spread Plate + wire + mixed-trim + biarc audit."""
from __future__ import annotations

import numpy as np

from slim.wiring import routes
from verification.spread_fit.plate_audit import (
    OD,
    SPREADS,
    _biarc_length_and_deviation,
    solve_crossing,
)


def test_candidate_converges_and_clears_bend_radius():
    cache = {}
    for name in SPREADS:
        lo, hi = routes.following(name)[0].limits
        for q in (float(lo), 0.0, float(hi)):
            sol = solve_crossing(name, q, slack=1.16, skew=0.30, with_phantom=False, stored_cache=cache)
            assert sol["res"] <= 1e-6, f"{name} q={q} residual {sol['res']}"
            assert sol["min_R_mm"] >= 8.0, f"{name} q={q} min_R {sol['min_R_mm']}"
            assert sol["wire_gap_mm"] >= -0.001, f"{name} q={q} pairwise penetration {sol['wire_gap_mm']}"
            assert sol["max_strain"] <= 1e-4, f"{name} q={q} strain {sol['max_strain']}"


def test_mixed_trim_020_no_penetration_and_healthy_bend():
    cache = {}
    patterns = (
        (-0.20, 0.20, -0.20, 0.20),
        (0.20, -0.20, 0.20, -0.20),
        (-0.20, -0.067, 0.067, 0.20),
        (-0.20, 0.20, 0.20, -0.20),
    )
    for dL in patterns:
        for name in ("index_spread", "little_spread"):
            lo, hi = routes.following(name)[0].limits
            for q in (float(lo), 0.0, float(hi)):
                sol = solve_crossing(
                    name, q, slack=1.16, skew=0.30, delta_L=dL,
                    with_phantom=False, stored_cache=cache,
                )
                assert sol["res"] <= 1e-6
                assert sol["wire_gap_mm"] >= -0.001
                assert sol["min_R_mm"] >= 5.5


def test_biarc_smoothing_preserves_length_and_centerline():
    cache = {}
    sol = solve_crossing("index_spread", 0.0, slack=1.16, skew=0.30, with_phantom=False, stored_cache=cache)
    b = _biarc_length_and_deviation(sol["x"])
    assert b["max_abs_biarc_delta_mm"] <= 0.01
    assert b["max_centerline_dev_mm"] <= 0.02


def test_negative_control_inward_exit_shift_degrades_bend_radius():
    """Deliberate +0.20 mm inward WIRE_X shift into tap keepout must degrade min_R below 3 mm."""
    cache = {}
    sol_nom = solve_crossing("index_spread", 0.0, slack=1.16, skew=0.30, wire_x_shift=0.0, stored_cache=cache)
    sol_bad = solve_crossing("index_spread", 0.0, slack=1.16, skew=0.30, wire_x_shift=0.20, stored_cache=cache)
    assert sol_nom["min_R_mm"] >= 8.0
    assert sol_bad["min_R_mm"] < 3.0


def test_with_phantom_toggle_uses_explicit_include_outer_x_flag():
    """with_phantom=True must explicitly activate OUTER_X walls (not rely on obsolete [:4] slicing)."""
    cache = {}
    sol_free = solve_crossing("index_spread", 0.0, slack=1.76, skew=0.30, with_phantom=False, stored_cache=cache)
    sol_ph = solve_crossing("index_spread", 0.0, slack=1.76, skew=0.30, with_phantom=True, stored_cache=cache)
    assert sol_free["res"] <= 1e-6 and sol_ph["res"] <= 1e-6
    assert sol_free["outer_x_protrusion_mm"] > 0.05
    assert sol_ph["outer_x_protrusion_mm"] <= 0.01
