"""Unit tests for the distinct Option C fingertip reference (`verification/fingertips/option_c.py`).

Verifies:
  1. Historical Panel A (`approved.py`, `data/middle.csv`, `data/hard.csv`) remains completely intact.
  2. Option C reference digests, Y=0 DIP origin to exact L3 apex, exposed DIP openings (no invented geometry),
     proximal dorsal collar, nail bed, and all-4-digit consistency with `c_params.json` study meshes.
  3. Zero host-path leaks in shipped JSON/CSV data files.
"""
from __future__ import annotations

import math
from pathlib import Path
import numpy as np
import pytest

from verification.fingertips import approved, option_c


def test_historical_panel_a_completely_intact() -> None:
    """Historical Panel A middle.csv/hard.csv/approved_curves.json must stay untouched."""
    target = approved.load_approved()
    assert target.digest_verified is True
    assert math.isclose(float(target.outer_y[-1]), 26.187, abs_tol=1e-4)
    for fname, expected in approved.APPROVED_DIGESTS.items():
        assert approved.file_sha256(approved.DATA_DIR / fname) == expected


def test_option_c_digests_and_all4_digits() -> None:
    refs = option_c.load_all_option_c_references(verify_digests=True)
    assert set(refs.keys()) == {"index", "middle", "ring", "little"}

    expected_l3 = {"index": 28.110, "middle": 29.687, "ring": 27.607, "little": 25.455}
    for d, ref in refs.items():
        assert ref.digest_verified is True
        assert ref.schema == "hand20.option_c_tip_reference.v1"
        assert math.isclose(float(ref.y[0]), 0.0, abs_tol=1e-6)
        assert math.isclose(ref.L3_mm, expected_l3[d], abs_tol=1e-3)
        assert math.isclose(float(ref.y[-1]), expected_l3[d], abs_tol=1e-3)
        # Strictly increasing stations from Y=0 to L3
        assert np.all(np.diff(ref.y) > 0.0)
        # Nail width fraction near ~78-81%
        nwf = float(ref.measured["nail_width_fraction_at_mid"])
        assert 0.77 <= nwf <= 0.82
        # All deltas vs c_params.json within marching-cubes + 0.1 mm rounding
        for k, delta in ref.measured["deltas_vs_c_params_mm"].items():
            assert abs(float(delta)) <= 0.06, f"{d}.{k} delta too large: {delta}"


def test_option_c_middle_semantics_and_exposed_openings() -> None:
    mid = option_c.load_option_c_reference("middle")
    assert math.isclose(mid.L3_mm, 29.687, abs_tol=1e-3)
    assert math.isclose(mid.apex_z_mm, 4.000, abs_tol=0.05)

    # Exposed DIP drum opening: Y in [0, 6.5] must have NO invented geometry (all NaN)
    zd_open, zp_open = mid.eval_sagittal(np.array([0.0, 3.0, 6.0]))
    hw_open = mid.eval_plan_half_width(np.array([0.0, 3.0, 6.0]))
    assert np.all(np.isnan(zd_open))
    assert np.all(np.isnan(zp_open))
    assert np.all(np.isnan(hw_open))
    assert mid.regions[0] == "exposed_dip_drum_opening"

    # Flank wrap starts ~6.7 mm while dorsal crown starts ~9.2 mm
    op = mid.exposed_openings
    assert 6.5 <= op["flank_wrap_start_y_mm"] <= 6.9
    assert 9.0 <= op["dorsal_centerline_crown_start_y_mm"] <= 9.5
    assert op["white_behind_nail_centre_mm"] >= 2.8
    assert op["white_behind_nail_side_mm"] >= 5.0

    # Nail bed present in [12.31, 29.02], absent at Y=10.5 (proximal dorsal collar)
    nz_collar, nw_collar = mid.eval_nail(10.5)
    assert np.isnan(nz_collar) and np.isnan(nw_collar)
    nz_bed, nw_bed = mid.eval_nail(20.0)
    assert np.isfinite(nz_bed) and nz_bed > 6.5
    assert np.isfinite(nw_bed) and 12.0 <= nw_bed <= 13.8

    # Distinct from historical Panel A (29.687 vs 26.187)
    hist = approved.load_approved()
    assert math.isclose(mid.L3_mm - float(hist.outer_y[-1]), 3.500, abs_tol=0.01)


def test_option_c_middle_csv_matches_json_and_portable() -> None:
    mid = option_c.load_option_c_reference("middle")
    rows = option_c.load_option_c_middle_csv()
    assert len(rows) == len(mid.y)
    assert math.isclose(float(rows[0]["y_mm"]), 0.0, abs_tol=1e-6)
    assert math.isclose(float(rows[-1]["y_mm"]), 29.687, abs_tol=1e-3)
    assert rows[0]["region"] == "exposed_dip_drum_opening"
    assert rows[0]["mid_z_dorsal_mm"] == ""

    # Verify zero host-path leaks in shipped data files
    for fname in ("option_c_reference.json", "option_c_middle.csv"):
        txt = (option_c.DATA_DIR / fname).read_text(encoding="utf-8")
        assert "/Users/" not in txt and "/home/" not in txt
