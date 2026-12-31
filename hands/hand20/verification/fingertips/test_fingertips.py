"""Unit tests and negative controls for HAND20 Slim fingertip numerical fidelity audit.

Run from hands/hand20 with single-threaded OCCT:
    python -m unittest -v verification.fingertips.test_fingertips
"""
from __future__ import annotations

from pathlib import Path
import shutil
from tempfile import TemporaryDirectory
import unittest

import numpy as np

from .approved import APPROVED_DIGESTS, DATA_DIR, load_approved
from .geometry import (
    DigitGeometry,
    build_shell_glove_mesh,
    build_synthetic_approved_meshes,
    limit_occt,
    load_from_slim_cad,
)
from .historical_blunt_fixture import (
    HISTORICAL_BLUNT_PROVENANCE,
    make_historical_blunt_middle_geometry,
)
from .metrics import DigitMetrics, audit_assembly, audit_digit
from .option_c import audit_live_bare_against_option_c, load_option_c_reference
from .report import render_html


def _passes_improved_hard_tip_profile(dm: DigitMetrics) -> bool:
    """Positive profile predicate for the sculpted Slim middle hard tip."""
    ht = dm.metrics.get("hard_tip", {})
    hva = dm.metrics.get("hard_vs_approved_hard_csv", {})
    if not ht or not hva:
        return False
    return (
        abs(ht["reach_error_mm"]) <= 0.05
        and ht["apex_z_mm"] > 2.0
        and (ht["dorsal_bias_pct"] or 0.0) >= 70.0
        and (ht["r_lip_mm"] or 99.0) < 2.0
        and hva["palmar"]["max_abs_mm"] < 1.0
        and hva["palmar"]["rms_mm"] < 0.35
        and hva["dorsal"]["max_abs_mm"] < 1.0
        and hva["dorsal"]["rms_mm"] < 0.35
    )


class TestFingertipFidelityAudit(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        limit_occt()
        cls.target = load_approved(verify_digest=True)

    def test_approved_digest_and_immutability(self) -> None:
        t = self.target
        self.assertTrue(t.digest_verified)
        self.assertEqual(t.digests, APPROVED_DIGESTS)
        self.assertAlmostEqual(t.constants["L3_mm"], 26.187, places=3)
        self.assertEqual(t.constants["outer_apex_mm"], [26.187, 4.0])
        self.assertAlmostEqual(t.constants["outer_apex_radius_mm"], 1.484, places=3)
        self.assertEqual(t.constants["nail_y_range_mm"], [9.8, 25.5])
        self.assertAlmostEqual(t.constants["nail_proud_mm"], 0.14, places=3)

        # Tampering with a copy must fail digest verification
        with TemporaryDirectory() as tmp:
            dst = Path(tmp) / "tampered"
            shutil.copytree(DATA_DIR, dst)
            p = dst / "middle.csv"
            p.write_text(p.read_text() + "\n")
            with self.assertRaises(ValueError):
                load_approved(dst, verify_digest=True)

    def test_zero_error_synthetic_approved_reference(self) -> None:
        """Reference control: 3D geometry built directly from frozen approved curves must pass with tiny error."""
        glove_mesh, hard_solid = build_synthetic_approved_meshes(self.target)
        dg = DigitGeometry(
            digit="middle",
            joint="middle_dip",
            L3_mm=26.187,
            world_from_local=np.eye(4),
            hard_tip=hard_solid,
            glove_mesh=glove_mesh,
            provenance={"source": "synthetic_approved_reference"},
        )
        dm = audit_digit(dg, self.target, is_middle_authority=True)
        ova = dm.metrics["outer_vs_approved_middle_csv"]
        og = dm.metrics["outer_glove"]

        self.assertLess(ova["dorsal_vs_nail_plus_outer"]["rms_mm"], 0.05)
        self.assertLess(ova["palmar_vs_black_outer"]["rms_mm"], 0.05)
        self.assertLess(ova["dorsal_vs_nail_plus_outer"]["max_abs_mm"], 0.15)
        self.assertLess(ova["palmar_vs_black_outer"]["max_abs_mm"], 0.15)
        self.assertLess(ova["plan_half_width"]["max_abs_mm"], 0.25)
        self.assertLess(abs(og["reach_error_mm"]), 0.05)
        self.assertLess(abs(og["apex_z_mm"] - 4.0), 0.10)
        # Outer profile fidelity checks must all PASS
        by_name = {c["name"]: c["passed"] for c in dm.checks}
        self.assertTrue(by_name["glove_reach"])
        self.assertTrue(by_name["middle_outer_dorsal_fidelity"])
        self.assertTrue(by_name["middle_outer_palmar_fidelity"])
        self.assertTrue(by_name["middle_outer_plan_fidelity"])
        self.assertTrue(by_name["cover_no_poke_through_3d"])
        # Approved hard.csv vs middle.csv has ~1.19 mm vertical Z gap near Y=17.25 mm,
        # which is ~0.88 mm in true 3D perpendicular distance along the sloped palmar peel-up.
        self.assertGreater(dm.metrics["cover_clearance_3d"]["min_signed_3d_mm"], 0.80)
        self.assertFalse(dm.metrics["cover_clearance_3d"]["poke_through"])

        # Verify clean 728pt HTML rendering with equal scale and no private paths
        audit = audit_assembly({"middle": dg}, self.target, label="Synthetic Approved Reference")
        html = render_html(audit, self.target)
        self.assertIn("max-width: 728px", html)
        self.assertIn("Equal 1:1 scale", html)
        self.assertNotIn("/Users/", html)
        self.assertNotIn("/home/", html)

    def test_shifted_solid_negative_control(self) -> None:
        """Negative control: shifting the approved surface by (-0.8 Y, -1.0 Z) must be caught accurately."""
        glove_mesh, _ = build_synthetic_approved_meshes(self.target)
        T_shift = np.eye(4)
        T_shift[1, 3] = -0.80
        T_shift[2, 3] = -1.00
        shifted = glove_mesh.transformed(T_shift)
        dg = DigitGeometry(
            digit="middle",
            joint="middle_dip",
            L3_mm=26.187,
            world_from_local=np.eye(4),
            glove_mesh=shifted,
            provenance={"source": "shifted_negative_control"},
        )
        dm = audit_digit(dg, self.target, is_middle_authority=True)
        self.assertEqual(dm.status, "FAIL")
        self.assertAlmostEqual(dm.metrics["outer_glove"]["reach_error_mm"], -0.80, delta=0.05)
        # In the flat proximal pulp, -1.0 mm Z shift is directly visible as max_signed_mm <= -0.95
        pal_stat = dm.metrics["outer_vs_approved_middle_csv"]["palmar_vs_black_outer"]
        self.assertLess(pal_stat["max_signed_mm"], -0.95)
        self.assertLess(pal_stat["mean_signed_mm"], -0.50)

    def test_pose_transform_invariance(self) -> None:
        """Recovering local DIP/IP geometry from non-neutral posed solids must match neutral to < 1e-3 mm."""
        g_neutral = load_from_slim_cad(pose="neutral", digits=("middle", "thumb"))
        custom_pose = {
            "middle_spread": 4.5,
            "middle_mcp": 42.0,
            "middle_pip": 55.0,
            "middle_dip": 32.0,
            "thumb_opposition": 38.0,
            "thumb_cmc": 28.0,
            "thumb_mcp": 24.0,
            "thumb_ip": 35.0,
        }
        g_posed = load_from_slim_cad(pose=custom_pose, digits=("middle", "thumb"))

        for d in ("middle", "thumb"):
            m0 = audit_digit(g_neutral[d], self.target)
            m1 = audit_digit(g_posed[d], self.target)
            ht0, ht1 = m0.metrics["hard_tip"], m1.metrics["hard_tip"]
            self.assertAlmostEqual(ht0["reach_mm"], ht1["reach_mm"], delta=1e-3)
            self.assertAlmostEqual(ht0["apex_z_mm"], ht1["apex_z_mm"], delta=1e-3)
            self.assertAlmostEqual(
                ht0["dorsal_bias_pct"], ht1["dorsal_bias_pct"], delta=0.05
            )
            if d == "middle":
                d0 = m0.metrics["hard_vs_approved_hard_csv"]["palmar"]["max_abs_mm"]
                d1 = m1.metrics["hard_vs_approved_hard_csv"]["palmar"]["max_abs_mm"]
                self.assertAlmostEqual(d0, d1, delta=1e-3)

    def test_prior_blunt_baseline_negative_control(self) -> None:
        """Negative control: pinned authentic pre-sculpt steel24 (f68664c) blunt tip + blunt shell.py glove must FAIL."""
        live = load_from_slim_cad(pose="neutral", digits=("middle",))["middle"]
        gloves = build_shell_glove_mesh(pose="zero", tier="slim", step=1.0, refine=0, digits=("middle",))
        blunt_dg = make_historical_blunt_middle_geometry(live, gloves["middle"])

        self.assertEqual(
            blunt_dg.provenance["git_commit"],
            HISTORICAL_BLUNT_PROVENANCE["git_commit"],
        )

        dm = audit_digit(blunt_dg, self.target, is_middle_authority=True)
        self.assertEqual(dm.status, "FAIL")

        # Separate physical intersections must all be present
        self.assertGreater(len(dm.traces.hard_exterior_yz), 0)
        self.assertGreater(len(dm.traces.hard_interior_yz), 0)
        self.assertGreater(len(dm.traces.tongue_yz), 0)
        self.assertEqual(len(dm.traces.screw_yz), 2)

        # Pinned blunt hard tip is centered (z_apex ~ 0) vs approved +3.2 mm -> big palmar & apex error
        ht = dm.metrics["hard_tip"]
        self.assertLess(abs(ht["apex_z_mm"]), 0.3)
        hva = dm.metrics["hard_vs_approved_hard_csv"]
        self.assertGreater(hva["palmar"]["max_abs_mm"], 2.0)

        # Blunt outer glove has large palmar & dorsal deviations vs approved middle.csv
        ova = dm.metrics["outer_vs_approved_middle_csv"]
        self.assertGreater(ova["palmar_vs_black_outer"]["max_abs_mm"], 2.0)
        self.assertGreater(ova["dorsal_vs_nail_plus_outer"]["max_abs_mm"], 1.5)

        # True 3D wall thickness and 3D cover clearance are measured
        self.assertIsNotNone(dm.metrics["hard_wall_3d"]["overall_pocket_min_3d"])
        self.assertIsNotNone(dm.metrics["cover_clearance_3d"]["min_signed_3d_mm"])

        # Ensure the positive live-CAD profile check does NOT falsely pass on this blunt control
        self.assertFalse(_passes_improved_hard_tip_profile(dm))

    def test_current_live_cad_improved_tip_regression(self) -> None:
        """Positive regression: live bare Option C CAD (all 4 fingers) vs independent Option C reference.

        Historical Panel A (`approved.py`, middle hard reach 24.187 mm) stays archived for legacy controls;
        live bare CAD is verified against the independent `option_c` outer reference (`L3_C - 2.00 mm`)
        with preserved metal shoulder/tongue/screw positions. Cover measurements remain explicitly pending.
        """
        live_all = load_from_slim_cad(pose="neutral", digits=("index", "middle", "ring", "little"))
        # Preserved pre-Option-C metal screw Y centroids at X = +-3.0 mm (obare195 decoupled metal contract)
        expected_screw_y = {"index": 15.516, "middle": 16.305, "ring": 15.140, "little": 14.511}
        expected_reach = {"index": 26.110, "middle": 27.687, "ring": 25.607, "little": 23.455}

        for digit in ("index", "middle", "ring", "little"):
            dm = audit_digit(live_all[digit], self.target, is_middle_authority=(digit == "middle"))
            ref_c = load_option_c_reference(digit, verify_digests=True)
            res = audit_live_bare_against_option_c(dm, ref_c, tip_allowance_mm=2.00)

            # Explicit live markers; never claim cover measurements on bare CAD
            self.assertEqual(res["reference_authority"], "option_c_live")
            self.assertEqual(res["cover_status"], "pending_option_c_covers")

            # Separate physical intersections must all be extracted on live CAD
            self.assertGreater(len(dm.traces.hard_exterior_yz), 0)
            self.assertGreater(len(dm.traces.hard_interior_yz), 0)
            self.assertGreater(len(dm.traces.tongue_yz), 0)
            self.assertEqual(len(dm.traces.screw_yz), 2)

            # Independent Option C reach (L3_C - 2.00 mm) and dorsal-biased sculpted apex
            self.assertAlmostEqual(res["actual_hard_reach_mm"], expected_reach[digit], delta=0.05)
            self.assertAlmostEqual(res["reach_delta_mm"], 0.0, delta=0.05)
            self.assertGreater(res["apex_z_mm"], 2.0)
            self.assertGreaterEqual(res["dorsal_bias_pct"], 70.0)
            self.assertLess(res["r_lip_mm"], 2.0)

            # Live bare hard tip sits strictly inside the independent Option C outer envelope
            sil = res["silhouette_allowance_vs_option_c_mm"]
            self.assertGreaterEqual(sil["samples"], 50)
            self.assertGreaterEqual(sil["dorsal_min_mm"], 0.90)
            self.assertGreaterEqual(sil["palmar_min_mm"], 1.80)

            # Metal shoulder (Y=12.30) and M1.6 screw positions preserved verbatim
            sm = res["shoulder_and_metal"]
            self.assertAlmostEqual(sm["hard_ext_y_range_mm"][0], 12.30, delta=0.05)
            self.assertAlmostEqual(sm["hard_pocket_y_range_mm"][0], 12.30, delta=0.05)
            self.assertEqual(len(sm["screw_xy_mm"]), 2)
            for sx, sy in sm["screw_xy_mm"]:
                self.assertAlmostEqual(abs(sx), 3.0, delta=0.05)
                self.assertAlmostEqual(sy, expected_screw_y[digit], delta=0.05)

            # Unchanged tongue slide clearance and palmar wall under tongue
            w3 = res["hard_wall_3d"]
            self.assertGreaterEqual(w3["tongue_slide_3d_mm"], 0.15)
            self.assertGreaterEqual(w3["palmar_under_tongue_3d_mm"], 0.85)

        # Negative control: pinned historical blunt tip MUST fail the Option C reach & apex check
        gloves = build_shell_glove_mesh(pose="zero", tier="slim", step=1.0, refine=0, digits=("middle",))
        blunt_dg = make_historical_blunt_middle_geometry(live_all["middle"], gloves["middle"])
        blunt_dm = audit_digit(blunt_dg, self.target, is_middle_authority=True)
        blunt_c = audit_live_bare_against_option_c(blunt_dm, load_option_c_reference("middle"))
        self.assertGreater(abs(blunt_c["reach_delta_mm"]), 3.0)
        self.assertLess(abs(blunt_c["apex_z_mm"]), 0.3)

    def test_giant_hole_and_partial_dorsal_hood_cannot_pass(self) -> None:
        """Negative controls: a giant 4.5 mm dorsal hole or a partial dorsal-only thumb hood must FAIL coverage."""
        from .geometry import TriangleMesh

        glove_mesh, _ = build_synthetic_approved_meshes(self.target)
        v, f = glove_mesh.vertices, glove_mesh.faces
        fc = v[f].mean(axis=1)

        # 1. Cut a 4.5 mm dorsal hole across Y in [16.0, 20.5], Z > 0
        hole_drop = (fc[:, 1] >= 16.0) & (fc[:, 1] <= 20.5) & (fc[:, 2] > 0.0)
        holed_mesh = TriangleMesh(v, f[~hole_drop], glove_mesh.nail_mask, "holed_negative_control")
        dg_hole = DigitGeometry(
            digit="middle", joint="middle_dip", L3_mm=26.187,
            world_from_local=np.eye(4), glove_mesh=holed_mesh,
            provenance={"source": "holed_negative_control"},
        )
        dm_hole = audit_digit(dg_hole, self.target, is_middle_authority=True)
        self.assertEqual(dm_hole.status, "FAIL")
        self.assertFalse(dm_hole.metrics["cover_domains"]["coverage_complete"])
        self.assertGreater(dm_hole.metrics["cover_domains"]["dorsal_max_internal_gap_mm"], 3.0)

        # 2. Partial dorsal-only thumb hood (no palmar pad) cannot pass as a complete fingertip
        dorsal_only = fc[:, 2] > 2.5
        hood_mesh = TriangleMesh(v, f[dorsal_only], glove_mesh.nail_mask, "partial_dorsal_hood")
        dg_thumb = DigitGeometry(
            digit="thumb", joint="thumb_ip", L3_mm=28.396,
            world_from_local=np.eye(4), glove_mesh=hood_mesh,
            provenance={"source": "partial_dorsal_hood_control"},
        )
        dm_thumb = audit_digit(dg_thumb, self.target, is_middle_authority=False)
        self.assertEqual(dm_thumb.status, "FAIL")
        self.assertFalse(dm_thumb.metrics["cover_domains"]["coverage_complete"])
        self.assertTrue(any("partial_dorsal_hood_only" in s for s in dm_thumb.metrics["cover_domains"]["coverage_issues"]))

    def test_narrow_nail_aesthetic_finding_and_absent_nail_fail(self) -> None:
        """Negative controls: <78% midpoint nail width flags aesthetic finding; absent nail fails strict check."""
        from .geometry import TriangleMesh

        glove_mesh, _ = build_synthetic_approved_meshes(self.target)
        # 1. Absent nail (nail_mask=None)
        no_nail = TriangleMesh(glove_mesh.vertices, glove_mesh.faces, None, "no_nail")
        dm_nn = audit_digit(
            DigitGeometry("middle", "middle_dip", 26.187, np.eye(4), glove_mesh=no_nail),
            self.target, is_middle_authority=True,
        )
        self.assertEqual(dm_nn.status, "FAIL")
        by_name = {c["name"]: c["passed"] for c in dm_nn.checks}
        self.assertFalse(by_name["nail_present"])

        # 2. Narrow nail (~55% width) flags aesthetic finding below 78%
        v = glove_mesh.vertices
        narrow_mask = (v[:, 1] >= 10.0) & (v[:, 1] <= 25.4) & (v[:, 2] > 2.0) & (np.abs(v[:, 0]) <= 4.5)
        narrow_mesh = TriangleMesh(v, glove_mesh.faces, narrow_mask, "narrow_nail")
        dm_nar = audit_digit(
            DigitGeometry("middle", "middle_dip", 26.187, np.eye(4), glove_mesh=narrow_mesh),
            self.target, is_middle_authority=True,
        )
        self.assertEqual(dm_nar.metrics["nail"].get("aesthetic_width_finding"), "below_78pct_target")
        self.assertLess(dm_nar.metrics["nail"]["width_frac_pct"], 78.0)


if __name__ == "__main__":
    unittest.main()
