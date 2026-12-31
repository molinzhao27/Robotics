"""Unit & timing-envelope tests for slim.simulation.search.card_approach."""
import numpy as np

from slim.simulation import grasp, rig as rigs
from slim.simulation.search.card_approach.search import (
    TIMINGS, generate_level_card_candidates, timing_fractions,
)


def test_bilateral_timings_respect_close_and_release_windows():
    t = np.linspace(0.0, grasp.END, 456)
    for tm in TIMINGS:
        f = timing_fractions(t, tm, release=False)
        assert np.all(f[t <= grasp.CLOSE + 1e-9] == 0.0)
        assert np.all(f[t >= grasp.PRELOAD - 1e-9] == 1.0)
        assert np.all((f >= 0.0) & (f <= 1.0))
        fr = timing_fractions(t, tm, release=True)
        assert np.all(fr[t >= grasp.RELEASE_END - 1e-9] == 0.0)


def test_level_card_candidates_obey_rules_and_keep_object_unmodified():
    rig = rigs.load("slim")
    seed = {t.name: t for t in grasp.load(rig)}["lateral"]
    cands = generate_level_card_candidates(rig, seed)
    assert len(cands) >= 10
    for _, tr in cands[:10]:
        grasp.check(rig, tr)
        assert tr.size_mm == seed.size_mm and tr.mass_g == seed.mass_g and tr.stand_mm == seed.stand_mm
