"""Portable unit & negative-control tests for contour.kinetics.

Run from a HAND20 root (or with CONTOUR_CONFIG_DIR set):
    python -m pytest -q contour/kinetics/test_kinetics.py
"""
import os
from pathlib import Path
import numpy as np
import pytest

from contour.kinetics.analyze import max_tip_force
from contour.kinetics.model import ContourModel, JOINTS


def _config_dir() -> Path:
    if "CONTOUR_CONFIG_DIR" in os.environ:
        return Path(os.environ["CONTOUR_CONFIG_DIR"])
    here = Path(__file__).resolve()
    for parent in here.parents:
        cand = parent / "contour" / "layout" / "config"
        if (cand / "profile.json").is_file():
            return cand
        cand2 = parent / "contour" / "cable" / "inputs"
        if (cand2 / "profile.json").is_file():
            return cand2
    pytest.skip("Contour config directory not found; set CONTOUR_CONFIG_DIR")


@pytest.fixture(scope="module")
def model():
    return ContourModel(_config_dir())


def test_finite_difference_jacobians_and_controls(model):
    ver = model.verify_finite_differences()
    assert ver["all_passed"], ver
    assert ver["max_tip_jacobian_fd_err_m_per_rad"] < 1e-7
    assert ver["max_coupling_fd_err"] < 1e-9
    assert ver["mirrored_spread_sign_ok"]


def test_20_j1506_axes_unit_vectors(model):
    for pname in ("neutral", "rest", "graceful", "fist", "pinch_index"):
        rows = model.motor_world_axes(pname)
        assert len(rows) == 20
        for r in rows:
            assert np.linalg.norm(r["motor_axis"]) == pytest.approx(1.0, abs=1e-5)
            assert np.linalg.norm(r["joint_axis"]) == pytest.approx(1.0, abs=1e-5)


def test_dip_lever_arm_and_friction_monotonicity(model):
    # At neutral, DIP joint torque gets multiplied by r_drum / r_2 = 9.5 / 7.2 = 1.3194x at the motor
    f_palmar = np.array([0.0, 0.0, -1.0])
    tau_m = model.required_motor_torques("index", f_palmar, "neutral")
    tau_q = model.tip_jacobian_m("index", "neutral").T @ f_palmar
    i_dip = JOINTS.index("index_dip")
    assert tau_m[i_dip] == pytest.approx(tau_q[i_dip] * (9.5 / 7.2), rel=1e-9)

    # Higher capstan friction must strictly increase preload drag and reduce DIP-limited tip force
    r0 = max_tip_force(model, "index", f_palmar, "rest", 0.277, 0.35, mu_tendon=0.0)
    r1 = max_tip_force(model, "index", f_palmar, "rest", 0.277, 0.35, mu_tendon=0.10)
    r2 = max_tip_force(model, "index", f_palmar, "rest", 0.277, 0.35, mu_tendon=0.20)
    assert r0["dip_preload_drag_Nm"] == 0.0 < r1["dip_preload_drag_Nm"] < r2["dip_preload_drag_Nm"]
    assert r0["max_force_N"] >= r1["max_force_N"] >= r2["max_force_N"] >= 0.0
    # At DIP-limited cap (0.10 N*m), friction strictly reduces max tip force
    d0 = max_tip_force(model, "index", f_palmar, "rest", 0.10, 0.35, mu_tendon=0.0)["max_force_N"]
    d2 = max_tip_force(model, "index", f_palmar, "rest", 0.10, 0.35, mu_tendon=0.20)["max_force_N"]
    assert d0 > d2 >= 0.0
