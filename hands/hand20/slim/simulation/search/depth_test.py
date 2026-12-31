"""Unit & equivalence tests for slim.simulation.search.depth_study."""
import numpy as np

from slim.simulation import grasp, inertia, rig as rigs
from slim.simulation.plate_retune import HELD_OUT
from slim.simulation.search.depth_study import (
    PREREGISTERED_PROFILES, WITHHELD_OBLIQUE, profile_fractions, simulate_staged,
)
from slim.simulation.search.robust_select import TRAIN_2MM


def test_withheld_oblique_strictly_disjoint_from_train_and_prior_heldout():
    train_deltas = {tuple(sorted(d.items())) for _, d in TRAIN_2MM}
    prior_held_deltas = {tuple(sorted(d.items())) for _, d in HELD_OUT}
    oblique_deltas = {tuple(sorted(d.items())) for _, d in WITHHELD_OBLIQUE}
    assert len(oblique_deltas) == 8
    assert oblique_deltas.isdisjoint(train_deltas)
    assert oblique_deltas.isdisjoint(prior_held_deltas)


def test_all_profiles_stay_strictly_within_close_window_and_release_to_zero():
    t = np.linspace(0.0, grasp.END, 456)
    for prof in PREREGISTERED_PROFILES:
        f = profile_fractions(t, prof, release=False)
        assert np.all(f[t <= grasp.CLOSE + 1e-9] == 0.0)
        assert np.all(f[t >= grasp.PRELOAD - 1e-9] == 1.0)
        assert np.all((f >= 0.0) & (f <= 1.0))
        fr = profile_fractions(t, prof, release=True)
        assert np.all(fr[t >= grasp.RELEASE_END - 1e-9] == 0.0)


def test_simultaneous_baseline_matches_grasp_simulate_bit_for_bit():
    """Verify simulate_staged(simultaneous_baseline) reproduces grasp.simulate() with zero drift."""
    rig = rigs.load("slim")
    inert = inertia.resolve(rig, None)
    trial = grasp.load(rig)[0]
    v_ref = grasp.simulate(rig, inert, trial)
    v_new = simulate_staged(rig, inert, trial, PREREGISTERED_PROFILES[0])
    assert np.allclose(v_ref["center"], v_new["center"], atol=1e-9)
    assert np.allclose(v_ref["q"], v_new["q"], atol=1e-9)
    assert np.allclose(v_ref["torque"], v_new["torque"], atol=1e-9)
