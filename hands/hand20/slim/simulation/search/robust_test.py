"""Unit & hygiene tests for slim.simulation.search.robust_select."""
from slim.simulation import grasp, rig as rigs
from slim.simulation.plate_retune import HELD_OUT
from slim.simulation.search.robust_select import TRAIN_2MM, generate_physical_candidates


def test_train_and_heldout_sets_are_strictly_disjoint():
    train_names = {k for k, _ in TRAIN_2MM}
    held_names = {k for k, _ in HELD_OUT}
    assert train_names.isdisjoint(held_names)
    assert len(train_names) == 6
    assert len(held_names) == 8


def test_physical_candidate_grid_is_deterministic_and_rule_compliant():
    rig = rigs.load("slim")
    base = {t.name: t for t in grasp.load(rig)}["sphere"]
    a = generate_physical_candidates(rig, base)
    b = generate_physical_candidates(rig, base)
    assert len(a) >= 12
    assert [x[0] for x in a] == [x[0] for x in b]
    for _, cand in a:
        grasp.check(rig, cand)
        assert cand.mass_g == base.mass_g
        assert cand.size_mm == base.size_mm
