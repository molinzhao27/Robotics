"""Stand-alone verification & negative-control tests for contour.bearing_load."""

from __future__ import annotations

import json
import os
from pathlib import Path

import pytest

PKG_DIR = Path(__file__).resolve().parent
DEFAULT_OUT = Path(os.environ.get("CONTOUR_BEARING_OUT", str(PKG_DIR.parents[2] / "out")))


def test_negative_controls_and_equilibrium():
    p = DEFAULT_OUT / "bearing_load_report.json"
    if not p.exists():
        pytest.skip(f"Missing {p}")
    d = json.loads(p.read_text())

    # Negative controls
    nc = d["negative_controls"]
    assert nc["ctrl_180deg_uturn_err"] < 1e-12
    assert nc["ctrl_0deg_opposed_Frad_N"] < 1e-12
    assert nc["ctrl_0deg_opposed_Tmot_err"] < 1e-12
    assert nc["ctrl_zero_preload_slack_detected"] is True
    assert nc["ctrl_capstan_err"] < 1e-4

    # Moment shift equilibrium across all poses & task scenarios
    for pname, digits in d["preload_25N_by_pose"].items():
        for dig, vals in digits.items():
            fb = vals["drum"]
            assert fb["eq_moment_err_Nmm"] < 1e-10, f"{pname}/{dig} eq err"
            # Exact 3D vector addition stays near 2*T_pre (~49.8-50.0 N) at 25 N preload
            assert 49.5 < fb["F_rad_N"] <= 50.001

    for row in d["task_matrix"]:
        assert row["drum"]["eq_moment_err_Nmm"] < 1e-10

    # Routing-sign asymmetry: flexion loads far groove (higher M_tilt) than extension
    flx = next(r for r in d["task_matrix"] if r["scenario"] == "rated_0.21Nm_flex_pos_sign")
    ext = next(r for r in d["task_matrix"] if r["scenario"] == "rated_0.21Nm_ext_neg_sign")
    assert flx["drum"]["M_tilt_face_Nmm"] > ext["drum"]["M_tilt_face_Nmm"] + 25.0

    # Stall slack detection
    stl = next(r for r in d["task_matrix"] if r["scenario"] == "stall_0.90Nm_unlimited_flex")
    assert stl["tensions"]["slack_detected"] is True
    assert stl["drum"]["F_rad_N"] > 90.0


def test_preload_relief_and_packaging_bounds():
    p = DEFAULT_OUT / "bearing_load_report.json"
    if not p.exists():
        pytest.skip(f"Missing {p}")
    d = json.loads(p.read_text())

    # 12 N preload keeps 3 N pinch taut while cutting static load > 50%
    r12 = next(r for r in d["preload_sweep_index"] if r["T_pre_N"] == 12.0)
    r25 = next(r for r in d["preload_sweep_index"] if r["T_pre_N"] == 25.0)
    assert r12["pinch_3N_slack"] is False
    assert r12["static_Frad_N"] < 0.5 * r25["static_Frad_N"]

    # Middle DIP open face gap to ring_dip motor rear is ~3.10 mm
    gap_mid = d["load_relief_and_packaging"]["per_digit_axial_clearance"]["middle"]["axial_gap_to_neighbor_mm"]
    assert 2.8 <= gap_mid <= 3.4


def test_no_private_paths_in_source():
    forbidden = ("/home/", "/mnt/", "/Users/", "molinpc", "mac-mini")
    for path in sorted(PKG_DIR.rglob("*")):
        if path.is_file() and path.suffix in (".py", ".md", ".txt", ".json"):
            if path.name == "test_bearing_load.py":
                continue
            txt = path.read_text(errors="ignore")
            for tok in forbidden:
                assert tok not in txt, f"Forbidden private path token {tok!r} in {path.name}"
