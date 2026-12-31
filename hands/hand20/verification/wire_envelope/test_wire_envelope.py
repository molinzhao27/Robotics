"""Unit & fail-closed negative-control tests for verification.wire_envelope."""
from __future__ import annotations

import copy
import json
import numpy as np
import pytest
import trimesh

from slim.wiring import routes, shapes
from slim.wiring.simulate import SHAPES, SUMMARY, stamp
from verification.wire_envelope import (
    ProvenanceError,
    audit_wiring,
    evaluate_gates,
    measure_mesh_clearance,
    verify_provenance,
)
from verification.wire_envelope.audit import (
    MIN_CHEEK_CLEARANCE_MM,
    MIN_FOIL_DISC_GAP_MM,
    MIN_PHYSICAL_MOTOR_GAP_MM,
    MIN_TAP_MARGIN_MM,
    MIN_TERMINATION_PROTECTION_GAP_MM,
)


def _clean_synthetic_report() -> dict:
    """Minimal report passing all four separated condition axes."""
    return {
        "crossings": {
            "index_mcp": {
                "family": "finger_mcp",
                "cover_rear_zone": {
                    "jacket_min_x_mm": -10.60,
                    "gap_to_outer_x_mm": 0.25,
                    "gap_to_rear_keepout_11p25_mm": 0.65,
                },
                "retention": {"tap_margin_to_7p80_mm": 0.40},
                "bend": {"min_radius_mm": 8.50, "floor_mm": 6.9, "margin_mm": 1.60},
                "motor_and_termination": {
                    "physical_motor_analytic_gap_mm": 0.48,
                    "foil_disc_7p80_gap_mm": 0.00,
                    "termination_protection_0p5_gap_mm": 0.00,
                    "bone_cheek_gap_mm": 0.20,
                },
            }
        }
    }


def _assert_gates_match_metrics(rep: dict) -> None:
    """Dynamically verify fail-closed gate lists match exact crossing metrics (no hardcoded counts)."""
    crossings = rep["crossings"]
    want_rear = [n for n, c in crossings.items() if c["cover_rear_zone"]["gap_to_outer_x_mm"] <= -0.01]
    want_tap = [n for n, c in crossings.items() if c["retention"]["tap_margin_to_7p80_mm"] < MIN_TAP_MARGIN_MM]
    want_bend = [n for n, c in crossings.items() if c["bend"]["margin_mm"] <= 0.0]
    want_motor = []
    for n, c in crossings.items():
        mt = c["motor_and_termination"]
        if (
            mt["physical_motor_analytic_gap_mm"] < MIN_PHYSICAL_MOTOR_GAP_MM
            or mt["termination_protection_0p5_gap_mm"] < MIN_TERMINATION_PROTECTION_GAP_MM
            or mt["foil_disc_7p80_gap_mm"] < MIN_FOIL_DISC_GAP_MM
            or (mt["bone_cheek_gap_mm"] is not None and mt["bone_cheek_gap_mm"] < MIN_CHEEK_CLEARANCE_MM)
        ):
            want_motor.append(n)

    g = rep["gates"]
    assert len(g["rear_zone_outer_x"]["failures"]) == len(want_rear)
    assert g["rear_zone_outer_x"]["passed"] is (len(want_rear) == 0)
    assert len(g["retention_tap_radius"]["failures"]) == len(want_tap)
    assert g["retention_tap_radius"]["passed"] is (len(want_tap) == 0)
    assert len(g["bend_radius_floor"]["failures"]) == len(want_bend)
    assert g["bend_radius_floor"]["passed"] is (len(want_bend) == 0)
    assert g["motor_shell_and_termination"]["passed"] is (len(want_motor) == 0)
    assert g["passed"] is (not (want_rear or want_tap or want_bend or want_motor))


def test_clean_synthetic_passes_and_negative_controls_fail_closed():
    base = _clean_synthetic_report()
    assert evaluate_gates(base)["passed"] is True

    # 1. Rear-zone protrusion past OUTER_X (-10.85 mm)
    bad_rear = copy.deepcopy(base)
    bad_rear["crossings"]["index_mcp"]["cover_rear_zone"]["gap_to_outer_x_mm"] = -0.12
    g = evaluate_gates(bad_rear)
    assert not g["passed"] and not g["rear_zone_outer_x"]["passed"]

    # 2. Retention tap margin violation (< 0.15 mm)
    bad_tap = copy.deepcopy(base)
    bad_tap["crossings"]["index_mcp"]["retention"]["tap_margin_to_7p80_mm"] = 0.05
    g = evaluate_gates(bad_tap)
    assert not g["passed"] and not g["retention_tap_radius"]["passed"]

    # 3. Bend radius floor violation (<= 6.9 mm)
    bad_bend = copy.deepcopy(base)
    bad_bend["crossings"]["index_mcp"]["bend"]["min_radius_mm"] = 6.48
    bad_bend["crossings"]["index_mcp"]["bend"]["margin_mm"] = -0.42
    g = evaluate_gates(bad_bend)
    assert not g["passed"] and not g["bend_radius_floor"]["passed"]

    # 4. Physical motor shell clearance violation (< 0.25 mm)
    bad_motor = copy.deepcopy(base)
    bad_motor["crossings"]["index_mcp"]["motor_and_termination"]["physical_motor_analytic_gap_mm"] = 0.10
    g = evaluate_gates(bad_motor)
    assert not g["passed"] and not g["motor_shell_and_termination"]["passed"]

    # 5. Intrusion into conservative 0.50 mm termination-protection region (< -0.01 mm)
    bad_term = copy.deepcopy(base)
    bad_term["crossings"]["index_mcp"]["motor_and_termination"]["termination_protection_0p5_gap_mm"] = -0.05
    g = evaluate_gates(bad_term)
    assert not g["passed"] and not g["motor_shell_and_termination"]["passed"]


def test_provenance_fails_closed_on_stale_stamp_or_phantom_wall():
    raw = dict(np.load(SHAPES))
    summary = json.loads(SUMMARY.read_text(encoding="utf-8"))
    rec_stamp = str(raw["stamp"])
    rec_sources = summary["sources"]
    rec_solver = summary["solver"]

    # Self-consistent recorded metadata passes when explicitly matched.
    assert verify_provenance(
        raw, summary,
        expected_stamp=rec_stamp,
        expected_sources=rec_sources,
        expected_solver=rec_solver,
    )["verified"] is True

    # Tampered stamp fails closed.
    bad_stamp = copy.deepcopy(summary)
    bad_stamp["stamp"] = "0000000000000000"
    with pytest.raises(ProvenanceError, match="Stale wiring stamp"):
        verify_provenance(
            raw, bad_stamp,
            expected_stamp=rec_stamp,
            expected_sources=rec_sources,
            expected_solver=rec_solver,
        )

    # Phantom OUTER_X wall mode fails closed.
    bad_wall = copy.deepcopy(summary)
    bad_wall["solver"]["include_outer_x"] = True
    with pytest.raises(ProvenanceError, match="solver metadata|phantom"):
        verify_provenance(
            raw, bad_wall,
            expected_stamp=rec_stamp,
            expected_sources=rec_sources,
            expected_solver=rec_solver,
        )

    # Default live check must fail closed whenever stored shapes.npz lags current source stamp.
    if rec_stamp != stamp():
        with pytest.raises(ProvenanceError, match="Stale wiring stamp"):
            verify_provenance(raw, summary)
    else:
        assert verify_provenance(raw, summary)["verified"] is True


def test_fcl_mesh_clearance_positive_and_forced_clash_negative_control():
    pytest.importorskip("fcl")
    # Synthetic 4-wire moving ribbon (deterministic even when stored shapes.npz awaits PC re-solve).
    ts = np.linspace(0.0, 20.0, 25)
    ribbon = np.stack([
        np.column_stack([np.full_like(ts, -10.5), ts, np.full_like(ts, (w - 1.5) * 0.75)])
        for w in range(4)
    ])
    synth_world = {"loom_index_pip": ribbon}
    sample_pt = ribbon[0, 12]

    # Negative control: 2 mm cube centered directly on a moving wire node -> forced clash (gap <= -R)
    clash_box = trimesh.creation.box(extents=(2.0, 2.0, 2.0))
    clash_box.apply_translation(sample_pt)
    res_bad = measure_mesh_clearance(clash_box, pose="neutral", world_wires=synth_world)
    assert res_bad["worst_jacket_gap_mm"] <= -routes.OD / 2.0 + 0.01

    # Positive control: cube shifted +250 mm away in +Z -> large positive gap
    clear_box = trimesh.creation.box(extents=(2.0, 2.0, 2.0))
    clear_box.apply_translation(np.array([0.0, 0.0, 250.0]))
    res_ok = measure_mesh_clearance(clear_box, pose="neutral", world_wires=synth_world)
    assert res_ok["worst_jacket_gap_mm"] > 100.0

    # If live shapes.npz is fresh, also verify shapes.world("neutral") directly.
    raw = dict(np.load(SHAPES))
    if str(raw.get("stamp", "")) == stamp():
        live_world = shapes.world("neutral")
        live_clash = trimesh.creation.box(extents=(2.0, 2.0, 2.0))
        live_clash.apply_translation(live_world["loom_index_pip"][0, 20])
        assert measure_mesh_clearance(live_clash, pose="neutral")["worst_jacket_gap_mm"] <= -routes.OD / 2.0 + 0.01


def test_recorded_baseline_and_live_audit_distinguish_physical_motor_from_termination_cylinder():
    raw = dict(np.load(SHAPES))
    summary = json.loads(SUMMARY.read_text(encoding="utf-8"))
    rec_stamp = str(raw["stamp"])

    # Replay recorded baseline with its exact provenance (no silent bypass).
    rep = audit_wiring(
        include_brep=True,
        expected_stamp=rec_stamp,
        expected_sources=summary["sources"],
        expected_solver=summary["solver"],
    )
    assert rep["provenance"]["stamp"] == rec_stamp
    assert rep["rear_zone_budget_mm"]["total_width"] == pytest.approx(1.70, abs=1e-4)

    # Physical J1506 stator BRep (>= +0.49 mm) and conservative analytic motor cylinder (>= +0.29 mm)
    # both clear with zero contact; 0.000 mm seating is strictly on the -10.05 mm termination protection plane.
    assert rep["gates"]["retention_tap_radius"]["passed"] is True
    assert rep["gates"]["motor_shell_and_termination"]["passed"] is True
    assert min(c["motor_and_termination"]["physical_motor_analytic_gap_mm"] for c in rep["crossings"].values()) >= 0.29
    assert min(c["motor_and_termination"]["physical_motor_brep_gap_mm"] for c in rep["crossings"].values()) >= 0.49

    # Dynamic gate verification: every threshold violation is reported openly with zero hardcoded failure counts.
    _assert_gates_match_metrics(rep)

    # Live audit must fail closed if stored shapes.npz is stale vs current source stamp.
    if rec_stamp != stamp():
        with pytest.raises(ProvenanceError, match="Stale wiring stamp"):
            audit_wiring(include_brep=False)
    else:
        live_rep = audit_wiring(include_brep=False)
        assert live_rep["provenance"]["stamp"] == stamp()
        _assert_gates_match_metrics(live_rep)
