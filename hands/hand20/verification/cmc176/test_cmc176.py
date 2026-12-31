"""Fast unit, negative-control, and optional-artifact checks for verification.cmc176."""
from __future__ import annotations

from dataclasses import replace
import json
import os
from pathlib import Path
import unittest

import numpy as np

from slim.wiring import rod, routes, shapes
from verification.cmc176 import (
    DENSE_GRID_2P5,
    NAME,
    audit_tap_brep,
    detect_hysteresis,
    physical_vs_term_motor_gaps,
    real_obs,
    solver_identity,
)


class TestCmc176(unittest.TestCase):
    def test_solver_identity_dense_grid_and_obstacle_modes(self):
        ident = solver_identity()
        self.assertEqual(ident["status"], "investigation_only_not_production")
        self.assertFalse(ident["include_outer_x"])
        self.assertFalse(ident["include_brace_box"])
        self.assertEqual(DENSE_GRID_2P5[0], -15.0)
        self.assertEqual(DENSE_GRID_2P5[-1], 65.0)
        self.assertTrue(np.allclose(np.diff(DENSE_GRID_2P5), 2.5))

        rw, ox = real_obs(0.0)
        self.assertEqual(len(ox), 2)
        self.assertEqual(sum(isinstance(w, rod.Wall) for w in rw), 0)

    def test_tap_brep_adhesive_margin_and_physical_motor_vs_term_distinction(self):
        base = routes.LAYOUT[NAME]
        trial_f1 = replace(base, exit=-8.0, back=3.85, side=-1.25, enter=-20.0, slack=1.95)
        t_live = audit_tap_brep(base)
        t_f1 = audit_tap_brep(trial_f1)
        for info in (t_live, t_f1):
            self.assertEqual(info["out_clip_795_pct"], 0.0)
            self.assertEqual(info["in_clip_795_pct"], 0.0)
            self.assertGreater(info["out_foil_margin_mm"], 0.15)
            self.assertGreater(info["in_foil_margin_mm"], 0.15)
            self.assertGreater(info["coloc_gap_cmc_motor_mm"], 0.30)
            self.assertGreater(info["coloc_gap_mcp_motor_mm"], 0.30)

        x65 = shapes.crossing(NAME, 65.0)
        gaps = physical_vs_term_motor_gaps(x65, 65.0)
        self.assertGreaterEqual(min(gaps["physical_motor_parent_mm"], gaps["physical_motor_child_mm"]), 0.35)
        self.assertLess(min(gaps["inflated_term_can_parent_mm"], gaps["inflated_term_can_child_mm"]), 0.05)

    def test_hysteresis_detector_positive_and_negative_controls(self):
        x65 = shapes.crossing(NAME, 65.0)
        clean = detect_hysteresis({65.0: x65}, {65.0: x65.copy()})
        self.assertFalse(clean["bifurcated"])
        self.assertEqual(clean["max_hysteresis_mm"], 0.0)

        # Negative control: 0.50 mm hidden second-shape branch jump is caught
        jumped = x65.copy()
        jumped[:, 22, 0] -= 0.50
        caught = detect_hysteresis({65.0: x65}, {65.0: jumped})
        self.assertTrue(caught["bifurcated"])
        self.assertGreaterEqual(caught["max_hysteresis_mm"], 0.49)

    def test_outputs_portable_and_finalist_beats_opus_on_bend_and_hysteresis(self):
        out_dir = os.environ.get("CMC176_OUT_DIR")
        if not out_dir:
            self.skipTest("Set CMC176_OUT_DIR to validate generated out/ artifacts")
        p = Path(out_dir)
        data = json.loads((p / "cmc176_audit.json").read_text(encoding="utf-8"))
        op = data["candidates"]["opus_ref_s2.14"]
        f1 = data["candidates"]["finalist_s195"]

        self.assertEqual(f1["tap_brep"]["out_clip_795_pct"], 0.0)
        self.assertEqual(f1["tap_brep"]["in_clip_795_pct"], 0.0)
        self.assertGreaterEqual(f1["tap_brep"]["out_foil_margin_mm"], 0.20)
        self.assertGreaterEqual(f1["tap_brep"]["in_foil_margin_mm"], 0.50)

        self.assertGreater(f1["solver_44_87"]["R_useful_m7_to_57_mm"], op["solver_44_87"]["R_useful_m7_to_57_mm"])
        self.assertGreater(f1["solver_44_87"]["R_65_fwd_mm"], op["solver_44_87"]["R_65_fwd_mm"])
        self.assertGreater(f1["solver_44_87"]["refine_87"]["q65_fwd"]["min_R_87_mm"], op["solver_44_87"]["refine_87"]["q65_fwd"]["min_R_87_mm"])
        self.assertLessEqual(f1["solver_44_87"]["max_hyst_35_to_65_mm"], 0.01)

        self.assertGreater(f1["cover175_3d_gaps_mm"]["seam_open"], 0.10)
        self.assertGreater(f1["cover175_3d_gaps_mm"]["pearl_open"], 1.00)

        for fn in ("cmc176_audit.json", "CMC176_REPORT.md", "cmc176_thumb_cmc.patch"):
            txt = (p / fn).read_text(encoding="utf-8")
            for forbidden in ("/" + "mnt/rw/", "/" + "home/", "molin" + "pc"):
                self.assertNotIn(forbidden, txt, f"Host path {forbidden!r} in {fn}")


if __name__ == "__main__":
    unittest.main()
