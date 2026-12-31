"""Unit tests for slim.simulation.search.ball_oblique (research-only)."""
from dataclasses import replace
from pathlib import Path

import numpy as np
import pytest

from slim.simulation import inertia, rig as rigs
from slim.simulation.rig import CONTACT
from slim.simulation.search.ball_cmc60.search import (
    CMC_RESERVE_MAX_DEG,
    SEALED_HELD_OUT_BALL180,
    SEALED_HELD_OUT_BALL183,
)
from slim.simulation.search.ball_cmc60.seeds import load_r120_spec
from slim.simulation.search.ball_oblique.search import (
    ObliqueBallSpec,
    REGRIP158_HELD_OUT,
    SEALED_HELD_OUT_12_BALL191,
    SEALED_HELD_OUT_12_SHA256,
    TRAIN_AXIAL_2MM,
    evaluate_controls_gate,
    rank_oblique_candidates,
    simulate_oblique_ball,
    spec_fingerprint,
)


def _key(d: dict[str, float]) -> tuple[float, float, float]:
    return (float(d.get("up", 0.0)), float(d.get("along", 0.0)), float(d.get("depth", 0.0)))


def test_sealed_12_is_symmetric_disjoint_and_hashed():
    tr = {_key(kw) for _, kw in TRAIN_AXIAL_2MM}
    old_158 = {_key(kw) for _, kw in REGRIP158_HELD_OUT}
    old_175 = {
        (1.3, 1.1, -0.9), (1.3, -1.1, 0.9), (-1.3, 1.3, 0.7),
        (-1.3, -1.3, -0.7), (0.9, 1.5, 0.9), (-0.9, -1.5, 1.1),
    }
    old_180 = {_key(kw) for _, kw in SEALED_HELD_OUT_BALL180}
    old_183 = {_key(kw) for _, kw in SEALED_HELD_OUT_BALL183}
    s12 = [_key(kw) for _, kw in SEALED_HELD_OUT_12_BALL191]
    s12_set = set(s12)
    assert len(s12_set) == 12
    for prior in (tr, old_158, old_175, old_180, old_183):
        assert s12_set.isdisjoint(prior)
    arr = np.asarray(s12, dtype=float)
    assert np.allclose(arr.mean(axis=0), 0.0, atol=1e-9)
    assert np.all(np.linalg.norm(arr, axis=1) <= 2.01)
    assert SEALED_HELD_OUT_12_SHA256 == "b2ece93b7d92c7f545589942ede26cadcbbaca064a2db63db071ddde1b5e9068"
    assert CMC_RESERVE_MAX_DEG == 60.0


def test_deterministic_ranking_and_holdout_leakage_guard():
    def _row(cand, case, split="train_prescreen", soft=True, rot=4.0, slip=3.0, cmc_ok=True):
        return dict(
            candidate=cand, case=case, split=split, within_60deg_cmc=cmc_ok,
            clean_whole_pickup_full_soft=soft, sim_retained=soft,
            hood_peak_N=0.0, stator_peak_N=0.0, nail_peak_N=0.0, metal_peak_N=0.0,
            fixture_hits=0, prelift_rot_deg=rot, max_slip_mm=slip,
        )

    rows = {
        "tilt6_ep100": [_row("tilt6_ep100", "nominal", rot=4.5), _row("tilt6_ep100", "up_-2mm", rot=3.5)],
        "tilt18_ep100": [_row("tilt18_ep100", "nominal", rot=3.6), _row("tilt18_ep100", "up_-2mm", rot=4.1)],
        "cmc_over": [_row("cmc_over", "nominal", rot=1.0, cmc_ok=False), _row("cmc_over", "up_-2mm", rot=1.0)],
    }
    ranked_a = rank_oblique_candidates(rows)
    ranked_b = rank_oblique_candidates(rows)
    assert [nm for _, nm, _ in ranked_a] == ["tilt18_ep100", "tilt6_ep100", "cmc_over"]
    assert ranked_a == ranked_b

    # Any held-out case or split in candidate ranking MUST raise ValueError
    with pytest.raises(ValueError, match="Holdout leakage"):
        rank_oblique_candidates({"leak": [_row("leak", "ho191_oct_+++", split="train_prescreen")]})
    with pytest.raises(ValueError, match="Holdout leakage"):
        rank_oblique_candidates({"leak": [_row("leak", "nominal", split="sealed_heldout_12_winner")]})


def test_controls_gate_retains_negatives_and_flags_unpowered_drift():
    def _ctrl(case, retained, lift, tau, end_n, act_cmc, soft=False, fix=0):
        return dict(
            case=case, sim_retained=retained, end_lift_mm=lift, peak_torque_Nm=tau,
            end_normal_N=end_n, max_cmd_thumb_cmc_deg=58.5, max_actual_thumb_cmc_deg=act_cmc,
            within_60deg_cmc=(act_cmc <= CMC_RESERVE_MAX_DEG),
            clean_whole_pickup_full_soft=soft, fixture_hits=fix,
        )

    ctrls = [
        _ctrl("held_open", False, -0.04, 0.086, 0.0, 58.728),
        _ctrl("unpowered", False, -95.04, 0.0, 0.0, 65.074, fix=1),
        _ctrl("release", False, -0.04, 0.125, 0.0, 58.724),
        _ctrl("slick_mu0.08", False, -95.04, 0.122, 0.0, 58.724),
        _ctrl("half_step", True, 56.35, 0.125, 3.88, 58.714, soft=True),
    ]
    powered = [_ctrl("nominal", True, 56.35, 0.125, 3.88, 58.724, soft=True)]
    gate = evaluate_controls_gate(ctrls, powered)
    assert gate["controls_ok"] is True
    assert gate["retained_control_misses"] == []
    assert gate["half_step_clean_soft"] is True
    assert gate["all_powered_within_60deg"] is True
    assert gate["powered_suite_max_actual_cmc_deg"] == 58.728
    # Unpowered passive gravity sag to 65.074 deg MUST be explicitly surfaced, never hidden
    assert gate["unpowered_max_actual_cmc_deg"] == 65.074
    assert gate["unpowered_exceeds_60deg_reserve"] is True
    assert gate["unpowered_fixture_hits"] == 1

    # Negative test: a retained slick control MUST fail controls_ok
    bad_ctrls = [dict(r, sim_retained=True) if r["case"] == "slick_mu0.08" else r for r in ctrls]
    bad_gate = evaluate_controls_gate(bad_ctrls, powered)
    assert bad_gate["controls_ok"] is False
    assert bad_gate["retained_control_misses"] == ["slick_mu0.08"]


def test_proxy_1000hz_cmc60_controls_and_half_step():
    rig = rigs.load("slim")
    inert = inertia.resolve(rig, None)
    spec = load_r120_spec(rig)
    tr = spec.trial
    assert len(spec_fingerprint(spec)) == 64

    r_nom, rep_nom, eff_nom = simulate_oblique_ball(
        rig, inert, None, spec, cad=None, solids=None, case_label="nominal",
        record_frames=True, record_effort_1000hz=True, calibration_key="proxy_test",
    )
    assert r_nom["sim_retained"] and not r_nom["clean_whole_pickup_full_soft"]
    assert r_nom["within_60deg_cmc"] is True and r_nom["max_actual_thumb_cmc_deg"] <= CMC_RESERVE_MAX_DEG
    assert rep_nom is not None and rep_nom["publishable"] is False and len(rep_nom["frames"]) > 0
    assert eff_nom is not None and eff_nom["publishable"] is False and eff_nom["n_steps"] == 4550
    assert len(eff_nom["thumb_cmc_actual_deg"]) == 4550

    r_unp, _, _ = simulate_oblique_ball(
        rig, inert, None, spec, cad=None, solids=None, case_label="unpowered", unpowered=True,
    )
    assert r_unp["peak_torque_Nm"] == 0.0 and r_unp["sim_retained"] is False
    # Passive gravity sag under disableactuator=1 at +18 deg tilt exceeds 60 deg even on proxy
    assert r_unp["max_actual_thumb_cmc_deg"] > CMC_RESERVE_MAX_DEG

    r_open, _, _ = simulate_oblique_ball(
        rig, inert, None, replace(spec, trial=replace(tr, grip=tr.pre)),
        cad=None, solids=None, case_label="held_open",
    )
    assert r_open["sim_retained"] is False

    r_rel, _, _ = simulate_oblique_ball(
        rig, inert, None, spec, cad=None, solids=None, case_label="release", release=True,
    )
    assert r_rel["sim_retained"] is False

    r_slick, _, _ = simulate_oblique_ball(
        rig, inert, None, spec, cad=None, solids=None, case_label="slick_mu0.08", mu=CONTACT["slick_friction"],
    )
    assert r_slick["sim_retained"] is False

    r_hs, _, _ = simulate_oblique_ball(
        rig, inert, None, spec, cad=None, solids=None, case_label="half_step", dt=0.0005,
    )
    assert r_hs["sim_retained"]
    assert r_hs["within_60deg_cmc"] is True and r_hs["max_actual_thumb_cmc_deg"] <= CMC_RESERVE_MAX_DEG


def test_research_only_no_hardcoded_interim_paths_or_release_unlock():
    pkg_dir = Path(__file__).resolve().parent
    for py in sorted(pkg_dir.glob("*.py")):
        if py.name == Path(__file__).name:
            continue
        txt = py.read_text()
        for banned in ("preplate179", "master58", "/Users/", "publishable=True", "publishable: True"):
            assert banned not in txt, f"Disallowed token {banned!r} found in {py.name}"
