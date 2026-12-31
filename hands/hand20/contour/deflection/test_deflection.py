"""Reproducible verification suite for HAND20 Contour differential gear-deflection audit."""

from __future__ import annotations

import json
import os
from pathlib import Path

import numpy as np
import pytest

PKG_DIR = Path(__file__).resolve().parent
DEFAULT_OUT = Path(os.environ.get("CONTOUR_DEFLECTION_OUT", str(PKG_DIR.parents[2] / "out")))


def test_rigid_fit_and_projection_exact():
    from contour.deflection.extract import _fit_rigid_audit
    from contour.strength.fem import Patch

    rng = np.random.default_rng(42)
    X = rng.normal(size=(120, 3)) * 5.0 + np.array([1.0, -4.0, 0.5])
    w = np.ones(len(X)) / len(X)
    t_true = np.array([0.015, -0.022, 0.008])
    th_true = np.radians([0.012, -0.008, 0.025])
    # Exact linearized small-angle rigid displacement field about origin
    U = t_true + np.cross(th_true, X)

    class _DummyPatch:
        def __init__(self, x, weights):
            self.x = x
            self.w = weights
            self.area = float(weights.sum())

        def displacement(self, u):
            return u

        def rigid(self, u, about):
            r = self.x - about
            A = np.zeros((3 * len(self.x), 6))
            b = u.reshape(-1)
            W = np.repeat(self.w, 3)
            for i in range(len(self.x)):
                rx, ry, rz = r[i]
                A[3 * i : 3 * i + 3, :3] = np.eye(3)
                A[3 * i : 3 * i + 3, 3:] = [[0, rz, -ry], [-rz, 0, rx], [ry, -rx, 0]]
            sol = np.linalg.lstsq(A * np.sqrt(W)[:, None], b * np.sqrt(W), rcond=None)[0]
            return sol[:3], sol[3:]

    fit = _fit_rigid_audit(_DummyPatch(X, w), U, np.zeros(3))
    assert np.allclose(fit["t_mm"], t_true, atol=1e-6)
    assert np.allclose(fit["theta_rad"], th_true, atol=1e-6)
    assert fit["nonrigid_rms_mm"] < 1e-6


def test_fea_transforms_equilibrium_and_antisymmetry():
    p = DEFAULT_OUT / "fea_transforms.json"
    if not p.exists():
        pytest.skip(f"Missing {p}")
    data = json.loads(p.read_text())
    assert len(data["runs"]) >= 6

    runs_by_key = {f"h{rv['h_mm']:.2f}_{rv['fixture']}_{rv['material'].split()[0]}": rv for rv in data["runs"]}
    for run_key, r in runs_by_key.items():
        for cname, c in r["cases"].items():
            assert c["force_balance_error"] < 1e-5, f"{run_key}/{cname} eq residual"
            assert c["projection_audit_err_mm"] < 1e-5, f"{run_key}/{cname} projection err"

        # Signed side-load antisymmetry check (purely linear reversal of side load)
        sp = np.array(r["cases"]["tip_side_pos5N"]["relative_at_apex"]["dt_xyz_mm"])
        sn = np.array(r["cases"]["tip_side_neg5N"]["relative_at_apex"]["dt_xyz_mm"])
        assert np.allclose(sp, -sn, atol=1e-7), f"{run_key} side load antisymmetry"

    # Linear elastic material scaling check (7075-T651 vs 17-4PH H900 at h=0.18)
    st = np.linalg.norm(runs_by_key["h0.18_bonded_legs_17-4PH"]["cases"]["gear_pos035Nm"]["relative_at_apex"]["dt_xyz_mm"])
    al = np.linalg.norm(runs_by_key["h0.18_bonded_legs_7075-T651"]["cases"]["gear_pos035Nm"]["relative_at_apex"]["dt_xyz_mm"])
    ratio = al / st
    assert 2.5 < ratio < 3.0, f"Unexpected Al/Steel deflection ratio: {ratio:.3f}"


def test_gear_controls_and_negative_jam():
    p = DEFAULT_OUT / "gear_deflection_audit.json"
    if not p.exists():
        pytest.skip(f"Missing {p}")
    data = json.loads(p.read_text())

    # Unloaded B-rep nominal regression against Mac check (0.00984 mm)
    brep_d = data["brep_nominal_q45"]["brep_min_dist_mm"]
    assert abs(brep_d - 0.00984) < 0.0005, f"B-rep nominal min dist mismatch: {brep_d}"
    assert data["brep_nominal_q45"]["brep_overlap_mm3"] == 0.0

    ctrl = data["controls_q45"]
    assert ctrl["nominal_unloaded"]["status"] == "CLEAR"
    assert abs(ctrl["nominal_unloaded"]["normal_heel_backlash_mm"] - 0.030) < 0.002

    # Negative controls must detect true bilateral jam vs single-flank windup
    assert ctrl["neg_bilateral_jam_both_0.035"]["status"] == "BILATERAL_JAM"
    assert ctrl["neg_bilateral_jam_both_0.035"]["total_play_deg"] == 0.0
    assert ctrl["neg_bilateral_jam_closing_0.60"]["status"] == "BILATERAL_JAM"
    assert ctrl["neg_bilateral_jam_closing_0.60"]["total_play_deg"] == 0.0
    assert ctrl["neg_single_flank_hypoid_0.025"]["status"] == "SINGLE_FLANK_ENGAGEMENT"
    assert ctrl["neg_single_flank_hypoid_0.025"]["total_play_deg"] > 0.0


def test_no_private_paths_in_source():
    forbidden = ("/home/", "/mnt/", "/Users/", "molinpc", "mac-mini")
    for path in sorted(PKG_DIR.rglob("*")):
        if path.is_file() and path.suffix in (".py", ".md", ".txt", ".json"):
            if path.name == "test_deflection.py":
                continue
            txt = path.read_text(errors="ignore")
            for tok in forbidden:
                assert tok not in txt, f"Forbidden private path token {tok!r} in {path.name}"
