"""Analytic, legacy 4.05 mm negative-control, production wire_path, and residual-alert tests."""
from __future__ import annotations

import math
from pathlib import Path
import unittest

import numpy as np

from slim.wiring import shapes
from verification.moving_bend.moving_bend_audit import (
    OD_MM,
    PROVISIONAL_4X_CL_MM,
    STEP_SIZES_MM,
    TAIL_END_MM,
    WIRE_R_MM,
    audit_solver_residuals,
    circumradius_3pt,
    evaluate_bundle,
    extract_cad_biarcs,
    physical_unknowns_summary,
    rod_min_radius,
)

SUMMARY_JSON = Path(shapes.__file__).resolve().parent / "summary.json"


def _exact_arc_3d(radius: float, total_angle_deg: float, n_pts: int = 44) -> np.ndarray:
    """Exact 3D circular arc of radius R in a tilted plane."""
    th = np.linspace(0.0, math.radians(total_angle_deg), n_pts)
    pts = np.stack([radius * np.cos(th), radius * np.sin(th), np.zeros_like(th)], axis=1)
    a = 0.43
    Rmat = np.array([
        [math.cos(a), 0.0, math.sin(a)],
        [0.0, 1.0, 0.0],
        [-math.sin(a), 0.0, math.cos(a)],
    ])
    return pts @ Rmat.T


def _with_straight_tails(arc: np.ndarray, tail_len: float = TAIL_END_MM) -> np.ndarray:
    t0 = (arc[1] - arc[0]) / np.linalg.norm(arc[1] - arc[0])
    t1 = (arc[-1] - arc[-2]) / np.linalg.norm(arc[-1] - arc[-2])
    return np.vstack([arc[0] - tail_len * t0, arc, arc[-1] + tail_len * t1])


class TestMovingBendAudit(unittest.TestCase):
    def test_analytic_exact_circle_recovery(self):
        arc = _exact_arc_3d(radius=6.0, total_angle_deg=120.0, n_pts=44)
        r3 = circumradius_3pt(arc)
        self.assertAlmostEqual(float(r3.min()), 6.0, places=4)
        self.assertAlmostEqual(float(r3.max()), 6.0, places=4)
        r_rod = rod_min_radius(arc[None])
        expected_rod = 6.0 * math.cos(math.radians(120.0 / 43.0) / 2.0)
        self.assertAlmostEqual(r_rod, expected_rod, places=4)

        tailed = _with_straight_tails(arc)
        cad = extract_cad_biarcs(tailed, moving=True, step=2.6, tail_len=TAIL_END_MM)
        self.assertTrue(cad["both_tails_straight"])
        self.assertAlmostEqual(cad["cad_all_min_R_mm"], 6.0, delta=0.05)

    def test_negative_control_sharp_bend_detected(self):
        tight = _exact_arc_3d(radius=1.50, total_angle_deg=90.0, n_pts=24)
        t0 = (tight[1] - tight[0]) / np.linalg.norm(tight[1] - tight[0])
        t1 = (tight[-1] - tight[-2]) / np.linalg.norm(tight[-1] - tight[-2])
        pre = np.array([tight[0] - k * t0 for k in (4.0, 2.0)])
        post = np.array([tight[-1] + k * t1 for k in (2.0, 4.0)])
        pts = np.vstack([pre, tight, post])
        self.assertLess(float(circumradius_3pt(pts).min()), 1.60)
        cad = extract_cad_biarcs(pts, moving=True, step=2.6, tail_len=0.0)
        self.assertLess(cad["cad_all_min_R_mm"], PROVISIONAL_4X_CL_MM)
        self.assertLess(cad["cad_all_min_R_mm"], 1.80)

    def test_negative_control_legacy_straight_tail_spline_overshoot(self):
        arc = _exact_arc_3d(radius=6.0, total_angle_deg=110.0, n_pts=44)
        tailed = _with_straight_tails(arc)
        legacy = extract_cad_biarcs(tailed, moving=False, step=2.6, tail_len=TAIL_END_MM)
        self.assertLess(legacy["cad_tail_min_R_mm"], 5.20)
        self.assertTrue(legacy["worst_edge"]["in_tail_zone"])
        self.assertGreater(legacy["cad_free_min_R_mm"], 5.50)

        prod = extract_cad_biarcs(tailed, moving=True, step=2.6, tail_len=TAIL_END_MM)
        self.assertTrue(prod["both_tails_straight"])
        self.assertAlmostEqual(prod["cad_all_min_R_mm"], 6.0, delta=0.05)

    def test_legacy_base141_thumb_cmc_4p05_negative_control(self):
        """Retained explicit negative control: legacy _arcs (moving=False) reproduces ~4.05 mm tail bow."""
        x = shapes.crossing("thumb_cmc", 65.0)
        ev_legacy = evaluate_bundle(x, moving=False, step=2.6, include_spline=True)
        self.assertAlmostEqual(ev_legacy["rod_min_R_mm"], 5.36, delta=0.05)
        self.assertAlmostEqual(ev_legacy["cad_all_min_R_mm"], 4.05, delta=0.05)
        self.assertTrue(ev_legacy["worst_edge"]["in_tail_zone"])
        self.assertGreater(ev_legacy["cad_free_min_R_mm"], 5.30)
        self.assertLess(ev_legacy["worst_wire_spline_analytic"]["spline_tail_min_R_mm"], 4.20)

    def test_production_thumb_cmc_angle_step_tails_and_cautious_radii(self):
        """Verify real production wire_path(pts, moving=True) on thumb_cmc @ 65 deg & 61 deg midpoint."""
        for angle in (65.0, 61.0):
            x = shapes.crossing("thumb_cmc", angle)
            radii = []
            for st in STEP_SIZES_MM:
                ev = evaluate_bundle(x, moving=True, step=st)
                self.assertTrue(ev["all_tails_straight"], f"non-straight tail at {angle} deg, step={st}")
                self.assertLess(ev["max_g1_jump_deg"], 0.05)
                self.assertAlmostEqual(ev["inner_R_cad_all_mm"], ev["cad_all_min_R_mm"] - WIRE_R_MM, places=3)
                self.assertAlmostEqual(ev["inner_R_over_OD_cad_all"], round(ev["inner_R_cad_all_mm"] / OD_MM, 2), places=2)
                radii.append(ev["cad_all_min_R_mm"])
            self.assertLess(max(radii) - min(radii), 0.20)
            self.assertGreater(min(radii), 5.15)
            self.assertGreater(min(radii) - WIRE_R_MM, 4.80)

    def test_solver_residual_alerts_and_physical_unknowns(self):
        res = audit_solver_residuals(SUMMARY_JSON)
        self.assertGreaterEqual(res["n_crossings_above_target"], 7)
        self.assertEqual(res["worst_crossing"], "thumb_cmc")
        self.assertGreater(res["max_residual"], 0.15)
        self.assertTrue(res["per_crossing"]["thumb_cmc"]["alert_gt_1e4"])
        self.assertTrue(res["per_crossing"]["thumb_opposition"]["alert_gt_1e4"])
        self.assertTrue(res["per_crossing"]["little_mcp"]["alert_gt_1e4"])
        unknowns = physical_unknowns_summary()
        self.assertGreaterEqual(len(unknowns), 5)


if __name__ == "__main__":
    unittest.main()
