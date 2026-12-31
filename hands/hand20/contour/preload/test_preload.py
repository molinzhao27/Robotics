"""Stand-alone repeatable verification & negative-control tests for contour.preload.

Recomputes the full 3D winding & feasible pretension study directly from real in-repo
contour/cable/{src,inputs} into pytest tmp_path (zero out-of-tree ../out dependency,
zero skips). Includes perturbed negative tests verifying slack/overflow guards trip.
"""

from __future__ import annotations

import json
from pathlib import Path

import pytest

from contour.preload.analyze import evaluate_setpoint, run_study

PKG_DIR = Path(__file__).resolve().parent
CABLE_DIR = PKG_DIR.parent / "cable"


@pytest.fixture(scope="module")
def preload_report(tmp_path_factory) -> dict:
    """Recompute real 3D winding & pretension window from in-repo contour/cable."""
    out_dir = tmp_path_factory.mktemp("preload_run")
    res = run_study(
        cable_src=CABLE_DIR / "src",
        cable_inputs=CABLE_DIR / "inputs",
        extra_poses=None,
    )
    out_json = out_dir / "preload_window_report.json"
    out_json.write_text(json.dumps(res, indent=2))
    return json.loads(out_json.read_text())


def test_negative_controls_all_detect_failure(preload_report):
    nc = preload_report["negative_controls"]

    assert nc["ctrl_wrong_spread_sign"]["detects_wrong_sign"] is True
    assert nc["ctrl_frozen_zero_drum_fist"]["detects_catastrophic_error"] is True
    assert nc["ctrl_zero_preload_slack"]["slack_detected"] is True
    assert nc["ctrl_w035_12N_bedding_collapse"]["slack_detected"] is True
    assert nc["ctrl_w035_12N_bedding_collapse"]["T_eff_after_0p1pct_bed_N"] == 0.0


def test_honest_12N_limits_and_T1_coupon_span(preload_report):
    w = preload_report["feasible_windows_ss045"]

    # 12 N must NOT pass rated 0.21 N*m or un-retensioned 0.10% bedding under 3 N pinch
    assert w["rated_0.21Nm"]["12N_passes_0pct_bed"] is False
    assert w["pinch_3N_0.068Nm"]["12N_passes_0p10pct_bed"] is False
    # 12 N passes 3 N pinch only when residual bedding <= 0.05%
    assert w["pinch_3N_0.068Nm"]["12N_passes_0p05pct_bed"] is True

    # Single physical T1 coupon on ss045 spans 12..25 N on all 4 digits; un-prestretched overflows
    for d in ("index", "middle", "ring", "little"):
        c = preload_report["single_T1_coupon_span"]["ss045"][d]
        assert c["spans_12N_to_25N_on_3p2mm"] is True
        assert c["neg_ctrl_overflows_3p2mm"] is True


def test_perturbed_bedding_and_shortening_trigger_slack(preload_report):
    """Negative perturbation test: degrading bedding or geometric shortening must trip slack."""
    L_loop = preload_report["geometry_sweep_4digits"]["index"]["L_loop_mm"]
    # Baseline 12 N at 0.03% residual bedding stays taut for 3 N pinch (0.068 N*m)
    ok = evaluate_setpoint(12.0, 0.068, L_loop, 9190.0, 145.0, -0.02, 0.0, 12.0, 0.15, 0.0003)
    assert ok["slack"] is False
    assert ok["valid_taut_within_cap"] is True

    # Perturbed +0.07% extra residual bedding (0.10% total) collapses 12 N into slack
    bad_bed = evaluate_setpoint(12.0, 0.068, L_loop, 9190.0, 145.0, -0.02, 0.0, 12.0, 0.15, 0.0010)
    assert bad_bed["slack"] is True
    assert bad_bed["valid_taut_within_cap"] is False

    # Perturbed geometric loop shortening (-0.50 mm) also collapses 12 N into slack
    bad_geom = evaluate_setpoint(12.0, 0.068, L_loop, 9190.0, 145.0, -0.50, 0.0, 12.0, 0.15, 0.0)
    assert bad_geom["slack"] is True


def test_no_private_paths_in_source():
    forbidden = ("/home/", "/mnt/", "/Users/", "molinpc", "mac-mini")
    for path in sorted(PKG_DIR.rglob("*")):
        if path.is_file() and path.suffix in (".py", ".md", ".txt", ".json"):
            if path.name == "test_preload.py":
                continue
            txt = path.read_text(errors="ignore")
            for tok in forbidden:
                assert tok not in txt, f"Forbidden private path token {tok!r} in {path.name}"
