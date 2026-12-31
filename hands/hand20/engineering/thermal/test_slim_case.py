"""Thermal evidence, negative controls and numerical checks. No measurements."""
import copy
import csv
import math
import unittest
from unittest import mock
from xml.etree import ElementTree

import model as m
import slim_case as s
import slim_exposed as se
import slim_inputs as inputs

DATA = s.load_anchors()
AN, EVIDENCE = DATA


class Inputs(unittest.TestCase):
    def test_guard_program_contacts_and_frozen_statics(self):
        self.assertEqual(AN["sources"][inputs.GUARD],
                         "0a9e0f6aac6856543f4c18e55f61b19af8159496b2817dd258590d6cd22af7a9")
        self.assertEqual(AN["sources"][inputs.TABLE],
                         "336cc44d7fbe7a389a02c7dca5e9532fbef9282ce88adf1fea571709bb6c78d8")
        self.assertEqual(AN["sources"][inputs.CONTACTS],
                         "74e453d0499a321e2645542fbc68ec689218caa57317d8991ecb775a278d0f6f")
        self.assertEqual(EVIDENCE["evidence_sha256"]["geometry"],
                         "8f1a1859c20b5b6a6be14f323f637636a0151caf421d27bbd6d06f3177a46e2c")
        self.assertEqual(EVIDENCE["evidence_sha256"]["summary"],
                         "13801bb14d00a2c50a52abcd8de6ee7c0e00d7975a2d09c68d03d6cc6021506d")
        self.assertEqual(EVIDENCE["evidence_sha256"]["joints"],
                         "5ae72278d76626ddb37f4f706a94c890c946db8b3bc7e5c3d3742f58fc3b1bf8")
        self.assertTrue(EVIDENCE["statics_live_checked"])
        self.assertFalse(EVIDENCE["released"])

    def test_stale_guard_program_contacts_and_ring_route_rejected(self):
        root = se.HAND / "slim/reach/results"
        geo = se.read(root / "geometry.json")
        args = (EVIDENCE["evidence_sha256"], se.read(root / "waypoints.json"), se.read(root / "verify.json"))
        inputs.check_motion(AN, geo, *args)
        for field in ("wire_stamp", "guard_sha256", "contacts_sha256", "waypoints_sha256", "skeleton_sha256"):
            with self.subTest(field=field), self.assertRaises(ValueError):
                inputs.check_motion(AN, {**geo, field: "wrong"}, *args)
        geo["motion_audits"]["working"]["ring_routes"].popitem()
        with self.assertRaises(ValueError):
            inputs.check_motion(AN, geo, *args)

    def test_stale_load_and_incomplete_joint_table_rejected(self):
        root = se.HAND / "slim/loads/results"
        summary = se.read(root / "summary.json")
        with (root / "joints.csv").open(newline="") as f:
            rows = list(csv.DictReader(f))
        expected = {"manifest_sha256": AN["exports"]["bare"]["manifest_sha256"],
                    "reach_binding_sha256": EVIDENCE["evidence_sha256"]["geometry"]}
        args = (expected, EVIDENCE["gravity_Nm"], EVIDENCE["surface"], summary["pinch_surface"], AN["dense_g"]["bare"])
        inputs.check_statics(summary, rows, *args)
        for field, value in (("released", True), ("live_cad_checked", False), ("manifest_sha256", "wrong"),
                             ("reach_binding_sha256", "wrong"), ("rejected_reach_pinches", {"pinch_ring": {}})):
            with self.subTest(field=field), self.assertRaises(ValueError):
                inputs.check_statics({**summary, field: value}, rows, *args)
        for bad in (rows[1:], rows + rows[:1], [{**rows[0], "gravity_Nm": "0"}, *rows[1:]]):
            with self.assertRaises(ValueError):
                inputs.check_statics(summary, bad, *args)
        altered = copy.deepcopy(summary)
        altered["pinch_surface"]["pinch_ring"]["moment_arms_mm"]["ring"]["ring_mcp"] = 0
        with self.assertRaises(ValueError):
            inputs.check_statics(altered, rows, *args)

    def test_changed_extract_and_unsupported_loads_rejected(self):
        changed = s.ANCHORS.read_bytes().replace(b"pinch_ring", b"pinch_index")
        with self.assertRaises(ValueError):
            s.load_anchors(mock.Mock(read_bytes=lambda: changed))
        for name in ("fist", "sphere", "pickup", "pinch_unknown"):
            with self.assertRaises(ValueError):
                s.torques(DATA, name)
        for force in (math.inf, -1., math.nan):
            with self.assertRaises(ValueError):
                s.torques(DATA, "pinch_ring", force)
        with self.assertRaises(ValueError):
            s.Hand(s.nominal(), "other", DATA)

    def test_demands_and_approach_holds(self):
        self.assertEqual(set(s.torques(DATA, "idle").values()), {0.0})
        self.assertAlmostEqual(max(s.torques(DATA, "neutral").values()), 0.080264)
        self.assertAlmostEqual(s.torques(DATA, "pinch_index")["index_mcp"], 0.039941 + 2 * 0.065160)
        self.assertEqual(EVIDENCE["surface"]["pinch_ring"]["rated_N"], 5.4793)
        for pose in s.PINCHES:
            base, grip = s.torques(DATA, pose, 0), s.torques(DATA, pose)
            self.assertEqual(set(grip), set(AN["drive_parent_link"]))
            self.assertEqual({j for j in grip if grip[j] > base[j]}, set(EVIDENCE["surface"][pose]["arms_mm"]))
            self.assertGreater(EVIDENCE["surface"][pose]["exact_gap_mm"], 0)
            self.assertLess(max(grip.values()), EVIDENCE["sim_cap_Nm"])
        pickup = EVIDENCE["pickup"]
        self.assertFalse(pickup["used_as_load"])
        self.assertEqual([b["unpowered_approach_gap_mm"] for b in pickup["blocks_g"].values()], [-0.485, -0.501])
        self.assertEqual(pickup["cylinder_32g"]["structural_contacts"], 3)


class Arithmetic(unittest.TestCase):
    def test_millimetres_to_newton_metres(self):
        # The load study's force ceiling must put the busiest joint exactly at rated torque.
        for case in s.PINCHES:
            force = EVIDENCE["surface"][case]["rated_N"]
            self.assertAlmostEqual(max(s.torques(DATA, case, force).values()), 0.35, delta=1e-4)

    def test_incomplete_or_nonfinite_drive_state_rejected(self):
        net = s.Hand(s.nominal(), "working", DATA)
        start = [net.p["ambient_C"]] * len(net.names)
        tau = s.torques(DATA, "idle")
        for invalid in ({}, {**tau, "thumb_mcp": math.nan}):
            with self.assertRaises(ValueError):
                s.powers(net, DATA, invalid, start)

    def test_ten_connector_hand_calculation(self):
        p = {**s.nominal(), "wire_ohm_per_m": 0, "tap_ohm": 0, "pole_ohm": 0.02}
        amps = {j: 0.2 for d in s.DIGITS for j in s.joint_names(d)}
        heat, bundles, tether = s.wiring(p, DATA, amps)
        self.assertAlmostEqual(sum(heat.values()), 5 * 0.8**2 * 4 * 0.02, places=9)
        self.assertEqual((len(bundles), tether), (5, 0))

    def test_solver_residual(self):
        net = s.Hand(s.nominal(), "plate", DATA)
        M, b = net.matrix([40.0] * len(net.names))
        original, rhs = copy.deepcopy(M), list(b)
        x = s.solve(M, b)
        for i, row in enumerate(original):
            self.assertAlmostEqual(sum(v * x[j] for j, v in row.items()), rhs[i], places=8)

    def test_no_power_no_rise(self):
        p = s.nominal()
        for cover in s.COVERS:
            net = s.Hand(p, cover, DATA)
            for T in s.run(net, DATA, [p["ambient_C"]] * len(net.names), None, 60):
                self.assertLess(max(abs(t - p["ambient_C"]) for t in T), 1e-8)

    def test_steady_heat_in_equals_heat_out(self):
        for cover in s.COVERS:
            net = s.Hand(s.nominal(), cover, DATA)
            T = s.steady(net, DATA, s.torques(DATA, "idle"))
            sunk = 0.0
            for i, area, D, eps in net.sinks:
                Ta = net.p["ambient_C"]
                h = net.p["h_mult"] * m.h_conv(T[i] - Ta, D, (T[i] + Ta) / 2) + m.h_rad(T[i], Ta, eps)
                sunk += h * area * (T[i] - Ta)
            self.assertAlmostEqual(sunk, sum(s.powers(net, DATA, s.torques(DATA, "idle"), T)), delta=1e-3)

    def test_without_cooling_all_energy_is_stored(self):
        # Negative control: remove every path to the room and the energy must stay in the hand.
        p = s.nominal()
        net = s.Hand(p, "seam", DATA)
        net.sinks = []
        zero = {j: 0.0 for d in s.DIGITS for j in s.joint_names(d)}
        start = [p["ambient_C"]] * len(net.names)
        *_, T = s.run(net, DATA, start, zero, 100)
        stored = sum(C * (t - p["ambient_C"]) for C, t in zip(net.C, T))
        self.assertAlmostEqual(stored, 100 * sum(s.powers(net, DATA, zero, start)), delta=1e-6)

    def test_matched_timeline_and_step_refinement(self):
        holds = {"idle": s.torques(DATA, "idle"), "free": s.torques(DATA, "pinch_index", 0),
                 "index": s.torques(DATA, "pinch_index")}
        for cover in s.COVERS:
            normal = s.session(s.nominal(), cover, DATA, holds)
            fine = s.session(s.nominal(), cover, DATA, {"index": holds["index"]},
                             dt_min=0.1, dt_max=2, growth=0.01)
            for step in ("hold", "after", "peak"):
                for a, b in zip(normal["index"][step], fine["index"][step]):
                    self.assertAlmostEqual(a, b, delta=0.1)
            self.assertLess(normal["idle"]["hold"][0], normal["free"]["hold"][0])
            self.assertLess(normal["free"]["hold"][0], normal["index"]["hold"][0])
            self.assertGreater(normal["index"]["after"][2], normal["index"]["hold"][2])

    def test_report_and_sensitivity(self):
        results = s.evaluate(DATA)
        self.assertEqual(s.report(DATA, results), (s.HERE / "slim_results.md").read_text(encoding="utf8"))
        self.assertEqual(s.chart(results), (s.HERE / "slim_chart.svg").read_text(encoding="utf8"))
        self.assertEqual(set(results), set(s.COVERS))
        self.assertEqual(ElementTree.fromstring(s.chart(results)).tag, "{http://www.w3.org/2000/svg}svg")
        for name in ("seam", "pearl"):
            gap = list(results[name]["gap_mm"].values())
            self.assertGreater(gap[-1][0], gap[0][0])
            self.assertLess(gap[-1][2], gap[0][2])
            self.assertEqual(gap[1], results[name]["settled"]["0.4"])
        for row in results.values():
            self.assertEqual(set(row["nominal"]), {"warm", "idle", "no_contact", *s.DIGITS[:-1]})
            idle = [row["settled"][str(w)][0] for w in s.U["P_idle_W"][:3]]
            self.assertLess(idle[0], idle[1])
            self.assertLess(idle[1], idle[2])
            self.assertLess(row["less_loss"][0], row["nominal"]["index"]["peak"][0])
            self.assertGreater(row["more_loss"][0], row["nominal"]["index"]["peak"][0])
            self.assertEqual(s.shown(row["adverse"][0]), ">75")

    def test_nonfinite_and_above_range_reporting(self):
        self.assertEqual(s.compact([s.CAP_K + 1, 40, 20, 35]), [">75", None, None, None])
        with self.assertRaises(ValueError):
            s.shown(math.inf)
        with self.assertRaises(ValueError):
            s.compact([math.nan, 40, 20, 35])


if __name__ == "__main__":
    unittest.main()
