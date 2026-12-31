"""Portable unit & proxy-physics tests for slim.simulation.search.ball_cmc60."""
from __future__ import annotations

from dataclasses import replace
from pathlib import Path

import numpy as np
import pytest

from slim.simulation import grasp, inertia, rig as rigs
from slim.simulation.search.ball_cmc60.search import (
    CMC_RESERVE_MAX_DEG,
    REGRIP158_HELD_OUT,
    SEALED_HELD_OUT_BALL180,
    SEALED_HELD_OUT_BALL183,
    SEALED_HELD_OUT_BALL183_SHA256,
    TRAIN_AXIAL_2MM,
    _eval_with_lead,
    candidate_fingerprint_with_lead,
    evaluate_controls_gate,
    monotone_lead_ramp,
    rank_nominal_rows,
    select_frozen_winner,
    staged_controls,
)
from slim.simulation.search.ball_cmc60 import seeds
from slim.simulation.search.ball_cmc60.seeds import R120_SHA256, SEEDS, load_r120_spec, load_seed
from slim.simulation.trial_replay.recorder import record_trial


def _key(d: dict[str, float]) -> tuple[float, float, float]:
    return (float(d.get("up", 0.0)), float(d.get("along", 0.0)), float(d.get("depth", 0.0)))


def _row(cname: str, *, split="train_nominal", case="nominal", cmc_ok=True, clean_soft=True,
         retained=True, hood=0.0, stator=0.0, nail=0.0, metal=0.0, fix=0, self_hits=0,
         rot=4.0, slip=2.5, cmd_cmc=59.0, act_cmc=59.1):
    return dict(
        candidate=cname, split=split, case=case,
        within_60deg_cmc=cmc_ok, clean_whole_pickup_full_soft=clean_soft, sim_retained=retained,
        hood_peak_N=hood, stator_peak_N=stator, nail_peak_N=nail, metal_peak_N=metal,
        fixture_hits=fix, self_hits=self_hits, prelift_rot_deg=rot, max_slip_mm=slip,
        max_cmd_thumb_cmc_deg=cmd_cmc, max_actual_thumb_cmc_deg=act_cmc,
    )


def test_sealed_heldout_180_is_disjoint_from_train_and_prior_heldouts():
    tr = {_key(kw) for _, kw in TRAIN_AXIAL_2MM}
    old_158 = {_key(kw) for _, kw in REGRIP158_HELD_OUT}
    old_175 = {
        (1.3, 1.1, -0.9), (1.3, -1.1, 0.9), (-1.3, 1.3, 0.7),
        (-1.3, -1.3, -0.7), (0.9, 1.5, 0.9), (-0.9, -1.5, 1.1),
    }
    sealed = {_key(kw) for _, kw in SEALED_HELD_OUT_BALL180}
    assert len(sealed) == 6
    assert sealed.isdisjoint(tr)
    assert sealed.isdisjoint(old_158)
    assert sealed.isdisjoint(old_175)
    assert CMC_RESERVE_MAX_DEG == 60.0


def test_portable_validated_seeds_match_provenance_fingerprints():
    rig = rigs.load("slim")
    for name, entry in SEEDS.items():
        tr, fp = load_seed(name)
        assert fp == entry["expected_fingerprint_sha256"]
        with pytest.raises(ValueError, match="tuned for another geometry"):
            grasp.check(rig, tr)
    tr59, _ = load_seed("ball180_cmc59")
    assert tr59.pre[4][1] == 59.0 <= CMC_RESERVE_MAX_DEG
    assert tr59.grip[4][1] <= CMC_RESERVE_MAX_DEG
    spec = load_r120_spec(rig)
    tr, fp = load_seed()
    assert fp == R120_SHA256 and tr == spec.trial
    assert tr.geometry_id == rig.geometry_id()
    assert max(tr.pre[4][1], tr.grip[4][1]) <= CMC_RESERVE_MAX_DEG
    assert spec.th_lead == -0.18 and spec.tilt_x_deg == 18.0
    assert tr.size_mm == (20,) and tr.mass_g == 32 and tr.stand_mm == 95
    assert tr.grip[4][3] == 0.55


def test_r120_provenance_detects_sub_millidegree_drift(tmp_path, monkeypatch):
    import json
    raw = json.loads(seeds.R120_PATH.read_bytes())
    original = load_r120_spec(rigs.load())
    tweaked = replace(original.trial, center_mm=(original.trial.center_mm[0] + 1e-7, *original.trial.center_mm[1:]))
    assert candidate_fingerprint_with_lead(tweaked, original.th_lead) != candidate_fingerprint_with_lead(
        original.trial, original.th_lead
    )
    raw["trial"]["pre"][0][0] += 1e-7  # Would disappear in the old rounded dump.
    path = tmp_path / "changed.json"
    path.write_text(json.dumps(raw, indent=2) + "\n")
    monkeypatch.setattr(seeds, "R120_PATH", path)
    with pytest.raises(ValueError, match="fingerprint mismatch"):
        load_r120_spec(rigs.load())


def test_repeatable_winner_selection_and_no_holdout_leakage():
    # Candidate A: <=60 deg, clean soft, 0 forbidden/fixture/self
    # Candidate B: >60 deg actual CMC (must lose even with lower slip)
    # Candidate C: <=60 deg but hood snag (must lose to clean soft)
    nom_a = _row("cand_a", cmc_ok=True, clean_soft=True, slip=2.8)
    nom_b = _row("cand_b", cmc_ok=False, clean_soft=True, slip=1.0, act_cmc=60.4)
    nom_c = _row("cand_c", cmc_ok=True, clean_soft=False, hood=1.5, slip=1.2)

    r1 = [r["candidate"] for r in rank_nominal_rows([nom_c, nom_b, nom_a])]
    r2 = [r["candidate"] for r in rank_nominal_rows([nom_a, nom_c, nom_b])]
    assert r1 == r2 == ["cand_a", "cand_c", "cand_b"]

    nom_by = {r["candidate"]: r for r in (nom_a, nom_b, nom_c)}
    t_rows = [
        _row("cand_a", split="train_2mm", case="up_+2mm", cmc_ok=True, clean_soft=True),
        _row("cand_b", split="train_2mm", case="up_+2mm", cmc_ok=False, clean_soft=True, act_cmc=60.5),
        _row("cand_c", split="train_2mm", case="up_+2mm", cmc_ok=True, clean_soft=False, stator=0.8),
    ]
    w1, _, _ = select_frozen_winner(["cand_c", "cand_b", "cand_a"], nom_by, t_rows)
    w2, _, _ = select_frozen_winner(["cand_a", "cand_b", "cand_c"], nom_by, list(reversed(t_rows)))
    assert w1 == w2 == "cand_a"

    # Sealed / held-out split rows must NEVER be accepted during winner selection
    leaked = t_rows + [_row("cand_a", split="sealed_heldout_180", case="ho180_u+1.2_a+1.2_d-0.8")]
    with pytest.raises(ValueError, match="Holdout leakage forbidden"):
        select_frozen_winner(["cand_a"], nom_by, leaked)


def test_controls_gate_enforces_all_four_controls_and_half_step():
    good = [
        dict(case="held_open", sim_retained=False, end_lift_mm=-0.04, peak_torque_Nm=0.08, end_normal_N=0.0,
             clean_whole_pickup_full_soft=False, within_60deg_cmc=True, max_actual_thumb_cmc_deg=59.1),
        dict(case="unpowered", sim_retained=False, end_lift_mm=-0.04, peak_torque_Nm=0.0, end_normal_N=0.0,
             clean_whole_pickup_full_soft=False, within_60deg_cmc=True, max_actual_thumb_cmc_deg=59.7),
        dict(case="release", sim_retained=False, end_lift_mm=-95.0, peak_torque_Nm=0.10, end_normal_N=0.0,
             clean_whole_pickup_full_soft=False, within_60deg_cmc=True, max_actual_thumb_cmc_deg=59.1),
        dict(case="slick_mu0.08", sim_retained=False, end_lift_mm=-95.0, peak_torque_Nm=0.10, end_normal_N=0.0,
             clean_whole_pickup_full_soft=False, within_60deg_cmc=True, max_actual_thumb_cmc_deg=59.1),
        dict(case="half_step", sim_retained=True, end_lift_mm=57.0, peak_torque_Nm=0.10, end_normal_N=3.8,
             clean_whole_pickup_full_soft=True, within_60deg_cmc=True, max_actual_thumb_cmc_deg=59.1),
    ]
    g = evaluate_controls_gate(good)
    assert g["controls_ok"] is True
    assert g["retained_control_misses"] == []
    assert g["half_step_clean_soft"] is True and g["half_step_within_60deg"] is True

    bad = [dict(r) for r in good]
    bad[3]["sim_retained"] = True  # slick control retained -> must fail
    b = evaluate_controls_gate(bad)
    assert b["controls_ok"] is False
    assert b["retained_control_misses"] == ["slick_mu0.08"]


def test_real_cmc60_1000hz_extrema_and_controls_on_proxy():
    """Fast portable proxy check: verifies 1000 Hz actual CMC <= 60 deg & unpowered/held_open controls."""
    rig = rigs.load("slim")
    inert = inertia.resolve(rig, None)
    tr, _ = load_seed()
    grasp.check(rig, tr)

    # Powered nominal on proxy: verify exact 1000 Hz actual thumb_cmc <= 60 deg
    doc_nom, v_nom = record_trial(rig, inert, None, tr, fps=30, case_label="r120_horizontal", publishable=False)
    assert doc_nom["publishable"] is False
    assert doc_nom["verdict"]["historical_lift_only"]["score"]["retained"]
    assert len(v_nom["q"]) == 4550
    assert max(tr.pre[4][1], tr.grip[4][1]) <= CMC_RESERVE_MAX_DEG
    act_cmc_nom = float(np.rad2deg(max(v_nom["q"][:, 17].max(), v_nom["q_final"][17])))
    assert act_cmc_nom <= CMC_RESERVE_MAX_DEG

    # Unpowered control: zero torque, not retained
    doc_unp, _ = record_trial(rig, inert, None, tr, fps=30, unpowered=True, case_label="proxy_unp", publishable=False)
    assert doc_unp["verdict"]["historical_lift_only"]["score"]["peak_torque_Nm"] == 0.0
    assert doc_unp["verdict"]["historical_lift_only"]["score"]["retained"] is False

    # Held-open control: not retained
    doc_open, _ = record_trial(
        rig, inert, None, replace(tr, grip=tr.pre), fps=30, case_label="proxy_open", publishable=False
    )
    assert doc_open["verdict"]["historical_lift_only"]["score"]["retained"] is False


def test_no_hardcoded_master58_or_cache_paths():
    # Split literals so delivery/check.py's strict static LEAKS scan does not self-match on this test file,
    # while preserving the exact effective runtime needles.
    forbidden_needles = ("master58", "/" + "Users/", "/" + "home/", ".cache/" + "hand20", "D:/", "D:\\")
    # Negative control: exact effective needles must still catch real path/cache leaks.
    sample_leak = "path=/" + "Users/alice/.cache/" + "hand20/run"
    assert any(n in sample_leak for n in forbidden_needles)
    assert (".cache/" + "hand20") in forbidden_needles and ("/" + "Users/") in forbidden_needles and ("/" + "home/") in forbidden_needles
    pkg_dir = Path(__file__).resolve().parent
    for path in sorted(pkg_dir.glob("*.py")) + sorted(pkg_dir.glob("*.md")):
        if path.name == "test_ball_cmc60.py":
            continue
        text = path.read_text(encoding="utf-8")
        for forbidden in forbidden_needles:
            assert forbidden not in text, f"Forbidden string {forbidden!r} found in {path.name}"


def test_sealed_heldout_183_disjoint_and_finger_lead_ramp_and_leakage_guard():
    tr = {_key(kw) for _, kw in TRAIN_AXIAL_2MM}
    old_158 = {_key(kw) for _, kw in REGRIP158_HELD_OUT}
    old_180 = {_key(kw) for _, kw in SEALED_HELD_OUT_BALL180}
    s183 = {_key(kw) for _, kw in SEALED_HELD_OUT_BALL183}
    assert len(s183) == 6
    assert s183.isdisjoint(tr) and s183.isdisjoint(old_158) and s183.isdisjoint(old_180)
    assert SEALED_HELD_OUT_BALL183_SHA256 == "3632c49ae29b316255828a2ad3daa830dc188904d23ac1e45e8cce7af2b4493d"

    u = np.linspace(0.0, 1.0, 201)
    for lv in (-0.15, 0.0, 0.15):
        f = monotone_lead_ramp(u, lv)
        assert np.all(np.diff(f) >= -1e-12)
        assert np.isclose(f[0], 0.0, atol=1e-9) and np.isclose(f[-1], 1.0, atol=1e-9)
    # th_lead = -0.15 => fingers lead (-0.5 * th_lead = +0.075 > 0 => > 0.5) and thumb lags (< 0.5)
    t_mid = np.array([0.75 + 0.5 * (1.50 - 0.75)])
    c_fl = staged_controls(t_mid, np.zeros(20), np.ones(20), th_lead=-0.15)
    assert c_fl[0, 0] > 0.5 and c_fl[0, 17] < 0.5

    # Leakage guard must also reject sealed_heldout_183 split rows
    nom_by = {"cand_a": _row("cand_a")}
    with pytest.raises(ValueError, match="Holdout leakage forbidden"):
        select_frozen_winner(["cand_a"], nom_by, [_row("cand_a", split="sealed_heldout_183")])


def test_finger_lead_proxy_cmc60_and_protected_negative_controls():
    rig = rigs.load("slim")
    inert = inertia.resolve(rig, None)
    archived, fp = load_seed("ball183_cmc585")
    assert fp == candidate_fingerprint_with_lead(archived, -0.15)
    assert archived.pre[4][1] == 58.5 <= CMC_RESERVE_MAX_DEG
    spec = load_r120_spec(rig)
    tr = spec.trial
    assert tr.pre[4][1] <= CMC_RESERVE_MAX_DEG

    r_nom, rec_nom = _eval_with_lead(
        rig, inert, None, spec.name, tr, spec.th_lead, "train_nominal", "nominal",
        cad=None, solids=None, record_frames=True,
    )
    assert r_nom["within_60deg_cmc"] is True and r_nom["max_actual_thumb_cmc_deg"] <= CMC_RESERVE_MAX_DEG
    assert rec_nom is not None and rec_nom["th_lead"] == spec.th_lead and len(rec_nom["frames"]) > 0

    r_unp, _ = _eval_with_lead(
        rig, inert, None, spec.name, tr, spec.th_lead, "control", "unpowered",
        cad=None, solids=None, unpowered=True,
    )
    assert r_unp["peak_torque_Nm"] == 0.0 and r_unp["sim_retained"] is False

    r_open, _ = _eval_with_lead(
        rig, inert, None, spec.name, replace(tr, grip=tr.pre), spec.th_lead, "control", "held_open",
        cad=None, solids=None,
    )
    assert r_open["sim_retained"] is False
