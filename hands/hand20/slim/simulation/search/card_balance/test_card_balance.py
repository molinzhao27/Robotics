"""Unit tests for slim.simulation.search.card_balance."""
import numpy as np

from slim.simulation.search.card_balance.search import (
    NEW_HELD_OUT_CARD170,
    OBLIQUE165_HELD_OUT,
    TRAIN_WORLD_2MM,
    monotone_sync_ramp,
)


def test_new_heldout_is_disjoint_from_train_and_prior_heldout():
    tr = {off for _, off in TRAIN_WORLD_2MM}
    old_ho = {off for _, off in OBLIQUE165_HELD_OUT}
    new_ho = {off for _, off in NEW_HELD_OUT_CARD170}
    assert len(new_ho) == 6
    assert new_ho.isdisjoint(tr)
    assert new_ho.isdisjoint(old_ho)


def test_monotone_sync_ramp_hits_exact_touch_fraction_at_sync_time():
    u = np.linspace(0.0, 1.0, 1001)
    for f_touch in (0.25, 0.55, 0.80):
        f = monotone_sync_ramp(u, f_touch, u_sync=0.55)
        assert np.all(np.diff(f) >= -1e-12)
        assert np.isclose(f[0], 0.0, atol=1e-9)
        assert np.isclose(f[-1], 1.0, atol=1e-9)
        assert np.isclose(f[550], f_touch, atol=1e-6)
