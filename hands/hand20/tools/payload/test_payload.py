"""Unit tests for `tools.payload.calculator` (`payload245` coupled Jacobian model)."""
from __future__ import annotations

import os
from pathlib import Path
import unittest

from .calculator import (
    G_STD,
    compute_payload245_report,
    solve_coupled_two_pad_limit,
    static_friction_mass_g,
)


class Payload245Tests(unittest.TestCase):
    def test_coupled_tangential_tighter_than_normal_only(self) -> None:
        # Synthetic joint: J_n = +0.050 m, J_t = +0.040 m (same sign), tau_grav = +0.010 N*m, cap = 0.21 N*m
        row = [dict(joint="j0", tau_grav_Nm=0.01, J_n_m=0.05, J_t_m=0.04)]
        sol = solve_coupled_two_pad_limit(row, tau_lim_Nm=0.21, mu=0.50)
        # Normal-only: (0.21 - 0.01) / 0.05 = 4.00 N
        self.assertAlmostEqual(sol["f_normal_only_upper_N"], 4.0, places=2)
        # Coupled (mu=0.50): (0.21 - 0.01) / (0.05 + 0.50 * 0.04) = 0.20 / 0.07 = 2.86 N
        self.assertAlmostEqual(sol["f_coupled_max_N"], 2.86, places=2)
        self.assertLess(sol["f_coupled_max_N"], sol["f_normal_only_upper_N"])

    def test_static_mass_units(self) -> None:
        m_low = static_friction_mass_g(4.0, 0.25, safety_factor=1.0)
        self.assertAlmostEqual(m_low, (2.0 / G_STD) * 1000.0, places=1)
        m_sf = static_friction_mass_g(4.0, 0.25, safety_factor=1.5)
        self.assertAlmostEqual(m_sf, m_low / 1.5, delta=0.2)

    def test_live_pinch_index_pad_labels_and_spec_guards(self) -> None:
        env_root = os.environ.get("HAND20_ROOT")
        if env_root:
            hand20_root = Path(env_root).resolve()
        else:
            hand20_root = Path(__file__).resolve().parents[2]
        if not (hand20_root / "config/actuator-evidence.json").exists():
            self.skipTest("Set HAND20_ROOT to run live FK test")
        manifest_env = os.environ.get("HAND20_MANIFEST")
        manifest_p = Path(manifest_env) if manifest_env else None
        rep = compute_payload245_report(hand20_root, manifest_p)

        # Verify non-conflation of torque ratings
        act = rep["actuator"]
        self.assertFalse(act["modeled_sim_cap_is_measured_continuous"])
        self.assertTrue(act["peak_and_max_speed_independent"])
        self.assertFalse(act["max_peak_holding_allowed"])
        self.assertIn("mosrac.com/products/dexterous-hand-modules/j15", act["official_product_url"])

        # Verify actual contact surface labels in pinch_index
        pi = rep["poses"]["pinch_index_nominal_unloaded"]
        self.assertEqual(pi["pad_contact_surfaces"]["index"], "plate_index_dip_cup")
        self.assertEqual(pi["pad_contact_surfaces"]["thumb"], "thumb_ip_pad")
        self.assertGreater(pi["palmar_alignment_dot"]["index"], 0.5)
        self.assertGreater(pi["palmar_alignment_dot"]["thumb"], 0.5)

        # Worst-case coupled force must be strictly <= normal-only upper bound
        env = pi["orientation_sensitivity_envelope"]["modeled_sim_cap_0p21Nm"]["mu_0.50"]
        self.assertLessEqual(env["worst_f_coupled_N"], env["normal_only_upper_f_N"])
        self.assertGreater(env["worst_f_coupled_N"], 1.0)


if __name__ == "__main__":
    unittest.main()
