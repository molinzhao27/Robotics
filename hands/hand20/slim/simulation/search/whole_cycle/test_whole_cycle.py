"""Unit & hygiene tests for slim.simulation.search.whole_cycle."""
from slim.simulation import grasp, rig as rigs
from slim.simulation.search.whole_cycle.search import (
    HELD_OUT_WHOLE_CYCLE, TRAIN_AXIAL_2MM, candidate_fingerprint,
    generate_lateral_candidates, generate_sphere_candidates,
)


def test_train_and_heldout_are_strictly_disjoint():
    tr = {tuple(sorted(d.items())) for _, d in TRAIN_AXIAL_2MM}
    ho = {tuple(sorted(d.items())) for _, d in HELD_OUT_WHOLE_CYCLE}
    assert len(tr) == 6 and len(ho) == 6
    assert tr.isdisjoint(ho)


def test_candidate_generators_and_fingerprint_are_deterministic_and_rule_compliant():
    rig = rigs.load("slim")
    pl = {t.name: t for t in grasp.load(rig)}
    ba = {t.name: t for t in grasp.load_presets(rig)}
    sp_a = generate_sphere_candidates(rig, pl["sphere"], ba["sphere"])
    sp_b = generate_sphere_candidates(rig, pl["sphere"], ba["sphere"])
    assert len(sp_a) >= 10
    assert [x[0] for x in sp_a] == [x[0] for x in sp_b]
    assert candidate_fingerprint(sp_a[0][1]) == candidate_fingerprint(sp_b[0][1])
    assert len(candidate_fingerprint(sp_a[0][1])) == 64

    la = generate_lateral_candidates(rig, pl["lateral"])
    assert len(la) >= 10
    for _, cand in (*sp_a[:5], *la[:5]):
        grasp.check(rig, cand)
