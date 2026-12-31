"""Run from hands/hand20 with python -m unittest verification.clearance.test_clearance."""
from __future__ import annotations

from dataclasses import replace
import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

import cadquery as cq
import numpy as np

from handcad import assembly, skeleton as sk
from handcad.core import Part, place
from .__main__ import main
from .geometry import evaluate, inspect_solid, limit_occt, measure
from .model import (BASELINE, Item, channel, collect, coupled_warnings, design_for, hardware_checks,
                    samples, snapshots, spread_warnings, validate_axes)
from .pairs import Limits, classify, plan


def setUpModule():
    limit_occt()


def box(x=0., width=2.):
    return cq.Workplane().box(width, 2, 2).translate((x, 0, 0)).val()


def item(name, shape, link="palm", group="palm", mask=1, material="Aluminium", **meta):
    p = Part(name, link, shape, material, "machine", "#343434", group, meta)
    return Item(p, mask, *inspect_solid(shape), channel(p))


def run(items, poses, variants=("mechanism",), design=BASELINE, **options):
    checks, coverage = plan(items, variants, poses, validate_axes(design), Limits(),
                            design=design, **options)
    results = evaluate([i.part.shape for i in items], (c.task() for c in checks), 1)
    return [(c, data, classify(c, items, data, Limits()))
            for c, (data, _) in zip(checks, results, strict=True)], coverage


class TestSolids(unittest.TestCase):
    def test_absolute_target_roundoff_keeps_occt_measurements_and_cache_identity(self):
        poses = samples(["neutral"], [], [], 2)
        with TemporaryDirectory() as folder:
            db = Path(folder) / "gaps.sqlite"
            for target, group in ((.4, "palm"), (.8, "mechanical")):
                for deficit, expected in ((0., "clear"), (1.7e-14, "clear"),
                                          (5e-10, "clear"), (2e-9, "hard"), (1e-6, "hard")):
                    parts = [item("base", box()), item("stop", box(2 + target - deficit),
                                                      link="index_mcp", group=group)]
                    checks, _ = plan(parts, ("mechanical",), poses, validate_axes(), Limits())
                    check, = checks
                    self.assertEqual(check.target, target)
                    shapes = [p.part.shape for p in parts]
                    (data, hit), = evaluate(shapes, [check.task()], 1, db)
                    self.assertFalse(hit)
                    raw = data.copy()
                    self.assertAlmostEqual(data["gap_mm"], target - deficit, delta=1e-15)
                    self.assertEqual(classify(check, parts, data, Limits())[0], expected)
                    self.assertEqual(data, raw)
                    # A different target must reclassify the same raw evidence.
                    (cached, hit), = evaluate(shapes, [check.task()], 1, db)
                    self.assertTrue(hit)
                    self.assertEqual(cached, raw)
                    self.assertEqual(classify(replace(check, target=target + .01),
                                              parts, cached, Limits()), ("hard", "running_clearance"))

    def test_fixed_rib_gap_and_unassigned_contact_stay_visible(self):
        design = design_for("slim")
        poses = samples(["neutral"], [], [], 2, design=design)
        for gap, outcome in ((.021984066683376678, ("info", "fixed_gap")),
                             (0., ("review", "unassigned_contact")),
                             (-.001, ("hard", "interference"))):
            parts = [item("palm_frame", box()),
                     item("palm_thumb_opposition_seat_2_screw", box(2 + gap))]
            rows, _ = run(parts, poses, design=design)
            self.assertEqual(rows[0][2], outcome)

    def test_bore_and_annular_penetration(self):
        sleeve = cq.Workplane().circle(5).circle(3).extrude(6).val()
        pin = cq.Solid.makeCylinder(2.8, 4., (0, 0, 1))
        gap = measure(sleeve, pin)
        self.assertAlmostEqual(gap["gap_mm"], .2, places=6)
        self.assertEqual(gap["common_mm3"], 0)
        larger = cq.Solid.makeCylinder(3.5, 4., (0, 0, 1))
        overlap = measure(sleeve, larger)
        self.assertAlmostEqual(overlap["common_mm3"], 13 * math.pi, places=5)
        self.assertAlmostEqual(overlap["centroid_mm"][2], 3., places=6)

    def test_touch_and_compound_containment(self):
        touch = measure(box(), box(2))
        self.assertEqual((touch["common_mm3"], touch["gap_mm"]), (0., 0.))
        outer = cq.Workplane().box(10, 10, 10).val()
        members = cq.Compound.makeCompound([box(-2), box(2), box(15)])
        self.assertAlmostEqual(measure(outer, members)["common_mm3"], 16.)
        with self.assertRaisesRegex(ValueError, "closed solids"):
            inspect_solid(outer.Faces()[0])

    def test_cache_is_geometry_and_transform_specific(self):
        shapes = [box(), box(1)]
        job = (0, 1, None, True)
        moved = np.eye(4)
        moved[0, 3] = 3.
        with TemporaryDirectory() as folder:
            db = Path(folder) / "measure.sqlite"
            first = list(evaluate(shapes, [job], 1, db))
            second = list(evaluate(shapes, [job, (0, 1, moved, True)], 2, db))
            changed = list(evaluate([box(), box(.5)], [job], 1, db))
            self.assertFalse(first[0][1])
            self.assertEqual(second[0], (first[0][0], True))
            self.assertFalse(second[1][1])
            self.assertAlmostEqual(second[1][0]["gap_mm"], 2.)
            self.assertFalse(changed[0][1])
            self.assertAlmostEqual(changed[0][0]["common_mm3"], 6.)


class TestSelectionAndMotion(unittest.TestCase):
    def test_report_accounts_for_exclusions_and_nearest_moving_pair(self):
        parts = [item("a", box()), item("b", box(2.25), link="index_dip"),
                 item("c", box(100), link="index_dip")]
        selection = {"mechanism": []}
        with TemporaryDirectory() as folder, patch(
                f"{main.__module__}.collect", return_value=(parts, selection)):
            path = Path(folder)
            cmd = ["--pose", "neutral", "--out", folder]
            self.assertEqual(main(cmd), 1)
            report = json.loads((path / "report.json").read_text())
            stats = report["coverage"]["neutral"]["mechanism"]
            self.assertEqual((stats["pairs"], stats["exact"], stats["broad_rejected"]), (3, 1, 2))
            motion = stats["moving_rigid"]
            self.assertEqual(motion["pairs"], 2)
            self.assertAlmostEqual(motion["rejected_bound_mm"], 98., places=5)
            self.assertAlmostEqual(motion["nearest_exact"]["gap_mm"], .25)
            self.assertEqual(motion["minimum_gap_interval_mm"], [.25, .25])
            row = json.loads((path / "findings.jsonl").read_text())
            self.assertEqual((row["a"], row["b"], row["code"]), ("a", "b", "running_clearance"))
            self.assertEqual(main(cmd + ["--focus", "absent"]), 2)
            report = json.loads((path / "report.json").read_text())
            self.assertEqual(report["status"], "incomplete")
            self.assertFalse((path / "findings.jsonl").read_text())

    def test_fitted_motion_keeps_custom_endpoints_distinct(self):
        custom = {"probe_a": {"index_mcp": 10.}, "probe_b": {"index_mcp": 60., "thumb_ip": 15.}}
        poses = samples([], ["probe_a:probe_b"], [], 6, custom=custom)
        self.assertEqual(poses[4].name, "probe_a:probe_b@4/5")
        self.assertAlmostEqual(poses[4].angles["index_mcp"], 50.)
        self.assertAlmostEqual(poses[4].angles["thumb_ip"], 12.)
        for bad in ({"neutral": {"index_mcp": 1}}, {"bad": {"thumb_ip": 100.}}, {}):
            with self.assertRaises(ValueError):
                samples([], [], [], 3, custom=bad)

    def test_all_joints_limits_and_converging_spreads(self):
        poses = samples(["all"], [], ["all"], 3, ["all"], 2.)
        self.assertTrue(set(sk.POSES) <= {p.name for p in poses})
        for j in sk.joints():
            angles = [p.angles[j.name] for p in poses]
            self.assertEqual((min(angles), max(angles)), j.limits)
        flags = spread_warnings(poses)
        self.assertTrue(any(f["convergence_deg"] == 4. for f in flags))
        with self.assertRaises(ValueError):
            samples([], [], [], 2, ["index"], 30.)

    def test_only_midpoint_hits_nonadjacent_link(self):
        poses = samples([], ["neutral:rest"], [], 3)
        joint = "index_mcp"
        p = sk.frames()[joint][:3, 3] + np.array([0., 18., 0.])
        driver = cq.Workplane().box(1, 1, 1).translate(tuple(p)).val()
        obstacle = place(driver, poses[1].delta[joint])
        parts = [item("wall", obstacle), item("moving", driver, joint)]
        results, coverage = run(parts, poses)
        self.assertEqual([level for _, _, (level, _) in results], ["clear", "hard", "clear"])
        self.assertEqual(results[1][0].relation, "nonadjacent")
        self.assertAlmostEqual(results[1][1]["common_mm3"], 1.)
        self.assertEqual(len(coverage), 3)

    def test_same_link_overlap_survives_cache_and_filters(self):
        parts = [item("a", box(), "index_dip"), item("b", box(1), "index_dip"),
                 item("distant", box(200))]
        poses = samples(["neutral", "rest", "fist"], [], [], 3)
        rows, coverage = run(parts, poses, focus=["a"], against=["link:index_dip"])
        self.assertEqual(len(rows), 1)
        check, data, outcome = rows[0]
        self.assertEqual((check.poses, check.relation), ([0, 1, 2], "same_link"))
        self.assertEqual(outcome, ("hard", "interference"))
        self.assertAlmostEqual(data["common_mm3"], 4.)
        self.assertEqual(coverage["rest"]["mechanism"]["exact"], 1)
        for options in (dict(focus=["a"], against=["a"]), dict(focus=["typo"]),
                        dict(against=["b"])):
            with self.assertRaises(ValueError):
                run(parts, poses, **options)

    def test_variant_isolation_and_deformable_classes(self):
        variants = assembly.VARIANTS
        parts = [item("fixed", box(), mask=15), item("wall", box(200.), mask=15),
                 item("seam", box(), group="balanced", mask=2, material="TPU 90A"),
                 item("pearl", box(), group="organic", mask=4, material="Silicone"),
                 item("plate", box(), group="mechanical", mask=8),
                 item("loom_test", box(), group="electronics", mask=15, deformable=True)]
        rows, coverage = run(parts, samples(["neutral"], [], [], 2), variants)
        self.assertEqual(coverage["neutral"]["mechanism"]["pairs"], 3)
        for v in variants[1:]:
            self.assertEqual(coverage["neutral"][v]["pairs"], 6)
        for c, _, outcome in rows:
            self.assertTrue(parts[c.i].variants & parts[c.j].variants)
            if c.i == 0 and c.j in {2, 3, 4, 5}:
                self.assertEqual(outcome[0], "hard" if c.j == 4 else "review")
        self.assertEqual(parts[-1].channel, "routing")

    def test_missing_cover_keeps_other_results_and_forces_incomplete(self):
        a, b = item("a", box()), item("b", box(12))
        component = assembly.Component
        sources = [component(it.part, False) for it in (a, b)]
        with TemporaryDirectory() as folder, patch.object(assembly, "MECHANISM", ("electronics",)), patch.object(
                assembly, "components", side_effect=[sources, ValueError("cover failed"), sources,
                                                     sources]):
            self.assertEqual(main(["--variant", "all", "--pose", "neutral", "--out", folder]), 2)
            report = json.loads((Path(folder) / "report.json").read_text())
            self.assertEqual(report["status"], "incomplete")
            self.assertIn("cover failed", report["unsupported"]["neutral"]["balanced"])
            coverage = report["coverage"]["neutral"]
            self.assertEqual(coverage["balanced"]["status"], "unsupported")
            self.assertEqual(coverage["mechanism"]["exact"], 1)

    def test_insulators_replace_direct_board_contact(self):
        parts = [item("palm_frame", box()), item("palm_board_1_insulator", box(1.25, .5)),
                 item("wrist_interposer", box(2.5), group="electronics")]
        rows, _ = run(parts, samples(["neutral"], [], [], 2))
        self.assertEqual(len(rows), 2)
        self.assertEqual({r[0].interface for r in rows}, {"board_boss", "board_insulator"})
        self.assertTrue(all(r[2] == ("info", "nominal_mate") for r in rows))

    def test_pose_specific_skin_never_gets_a_second_transform(self):
        poses = samples(["neutral", "rest", "fist"], [], [], 2)
        base = item("machine", box(), mask=3)
        skin = item("skin", box(10), link="thumb_ip", group="organic", mask=2,
                    material="silicone")
        skin.snapshots = {}
        items = [base, item("outer", box(300), mask=3), skin]
        # Inject only the builder response. The spooled B-reps, transforms,
        # variant filtering and common volumes use the production path.
        shifted = replace(skin.part, shape=box(.5))
        with TemporaryDirectory() as folder, patch.object(
                assembly, "build", side_effect=[[shifted], ValueError("no deformation")]) as build:
            shapes = snapshots(items, poses, Path(folder))
            self.assertEqual(build.call_count, 2)
            checks, coverage = plan(items, ("mechanism", "organic"), poses,
                                    validate_axes(), Limits())
            self.assertEqual(coverage["fist"]["organic"]["status"], "unsupported")
            self.assertGreater(coverage["fist"]["mechanism"]["exact"], 0)
            candidates = [c for c in checks if c.j == 2 and c.poses == [1]]
            self.assertEqual(len(candidates), 1)
            check = candidates[0]
            data, _ = next(evaluate(shapes, [check.task()], 1))
            self.assertAlmostEqual(data["common_mm3"], 6.)
            self.assertEqual(classify(check, items, data, Limits()), ("review", "interference"))

    def test_moving_and_static_looms_use_matching_pose_modes(self):
        poses = samples(["neutral", "rest", "fist"], [], [], 2)
        base = item("palm_frame", box(), mask=1)
        board = item("wrist_interposer", box(40), group="electronics", mask=1, material="FR-4")
        loom = item("loom_index_mcp", box(10), link="index_mcp", group="electronics", mask=1,
                    material="four loose insulated wires", role="loom", deformable=True)
        loom.snapshots = {}
        items = [base, board, loom]
        posed_loom = replace(loom.part, shape=box(.5))
        drifted_board = replace(board.part, shape=box(41))
        with TemporaryDirectory() as folder, patch.object(
                assembly, "build", side_effect=[[board.part, posed_loom],
                                                [drifted_board, posed_loom]]) as build:
            shapes = snapshots(items, poses, Path(folder), variants=("mechanism",))
            self.assertEqual(build.call_count, 2)
            checks, coverage = plan(items, ("mechanism",), poses, validate_axes(), Limits())
            self.assertEqual(coverage["fist"]["mechanism"]["status"], "unsupported")
            self.assertIn("rigid part left its link", poses[2].unsupported["mechanism"])
            candidates = [c for c in checks if c.i == 0 and c.j == 2 and c.poses == [1]]
            self.assertEqual(len(candidates), 1)
            check = candidates[0]
            self.assertEqual(check.relation, "posed_world")
            data, _ = next(evaluate(shapes, [check.task()], 1))
            self.assertAlmostEqual(data["common_mm3"], 6.)
            self.assertEqual(classify(check, items, data, Limits()), ("review", "interference"))
        # A static loom (snapshots is None) never triggers posed_world rebuilds.
        static_loom = item("loom_static", box(10), link="index_mcp", group="electronics",
                           mask=1, material="wire", role="loom", deformable=True)
        with TemporaryDirectory() as folder, patch.object(assembly, "build") as build:
            snapshots([base, static_loom], poses[:2], Path(folder), variants=("mechanism",))
            build.assert_not_called()
            checks, _ = plan([base, static_loom], ("mechanism",), poses[:2], validate_axes(),
                             Limits())
            self.assertTrue(all(c.relation != "posed_world" for c in checks))


class TestThumbRegression(unittest.TestCase):
    def test_cmc_yoke_clears_actual_opposition_seat_at_old_clash_angles(self):
        parts, _ = collect(["mechanism"], ["thumb"])
        by_name = {it.part.name: it for it in parts}
        pair = [by_name[n] for n in ("thumb_cmc_yoke", "thumb_opposition_yoke")]
        angles = (41, 57, 65)
        poses = samples([], [], [], 2, custom={f"cmc_{a}": {"thumb_cmc": a} for a in angles})
        rows, _ = run(pair, poses)
        self.assertEqual(len(rows), len(angles))
        for check, data, outcome in rows:
            with self.subTest(angle=angles[check.poses[0]]):
                self.assertEqual(check.relation, "adjacent")
                self.assertEqual(outcome[0], "clear", data)
                self.assertEqual(data["common_mm3"], 0.)
                self.assertGreaterEqual(data["gap_mm"], Limits.rigid_mm)

    def test_baseline_coupled_hard_collision_combinations_and_guards(self):
        parts, _ = collect(["mechanism"], ["drives", "fingers", "thumb"])
        by_name = {it.part.name: it for it in parts}
        poses = samples([], [], [], 2, custom={
            "little_hit": {"little_mcp": 95., "little_pip": 110., "little_dip": 80.},
            "little_guard": {"little_mcp": 95., "little_pip": 85., "little_dip": 80.},
            "thumb_hit": {"thumb_opposition": 30., "thumb_cmc": -15.},
            "thumb_guard": {"thumb_opposition": 30., "thumb_cmc": 0.},
        })
        flagged = coupled_warnings(poses, BASELINE)
        self.assertEqual({w["pose"] for w in flagged}, {"little_hit", "thumb_hit"})
        # Little finger full bend drives tip into its own spread stator; MCP+PIP=180 clears.
        little_pair = [by_name["drive_little_spread_stator"], by_name["little_dip_tip"]]
        little_rows, _ = run(little_pair, poses[:2])
        self.assertEqual(little_rows[0][2], ("hard", "interference"))
        self.assertGreater(little_rows[0][1]["common_mm3"], 500.)
        self.assertEqual(little_rows[1][2][0], "clear")
        # Thumb opposition > 15 with CMC = -15 hits finger drives; CMC = 0 clears.
        thumb_pair = [by_name["drive_index_mcp_stator"], by_name["thumb_ip_arm"]]
        thumb_rows, _ = run(thumb_pair, poses[2:])
        self.assertEqual(thumb_rows[0][2], ("hard", "interference"))
        self.assertGreater(thumb_rows[0][1]["common_mm3"], 150.)
        self.assertEqual(thumb_rows[1][2][0], "clear")


class TestPurchasedDrives(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.items, cls.selection = collect(["mechanism"], ["drives", "transmission"])
        cls.by_name = {it.part.name: it for it in cls.items}

    def test_actual_twenty_stations(self):
        self.assertEqual(len(self.items), 180)
        self.assertEqual(hardware_checks(self.items, self.selection), [])
        self.assertEqual({it.channel for it in self.items}, {"rigid"})
        pair = [self.by_name[n] for n in ("index_mcp_rotor_adapter", "index_mcp_rotor_screw_1")]
        data = measure(*(p.part.shape for p in pair))
        self.assertAlmostEqual(data["gap_mm"], .15, places=6)
        self.assertEqual(data["common_mm3"], 0.)
        screw = pair[1]
        frame = sk.drive_frame("index_mcp")
        shifted = screw.part.shape.translate(tuple(.2 * frame[:3, 0]))
        changed = replace(screw, part=replace(screw.part, shape=shifted))
        errors = hardware_checks([changed if it is screw else it for it in self.items], self.selection)
        self.assertTrue(any(e["field"] == "screw_axial_mm" and e["part"] == screw.part.name
                            for e in errors))

    def test_mirrored_fastener_hits_actual_motor_on_its_own_link(self):
        rotor = self.by_name["drive_index_mcp_rotor"]
        screw = self.by_name["index_mcp_rotor_screw_3"]
        self.assertEqual(rotor.part.link, screw.part.link)
        original = rotor.part.shape.Volume()
        poses = samples(["neutral", "rest"], [], [], 3)
        seated = run([rotor, screw], poses)[0][0]
        self.assertEqual(seated[2], ("info", "nominal_mate"))
        frame = sk.drive_frame("index_mcp")
        local = place(screw.part.shape, np.linalg.inv(frame))
        mirrored = place(local.mirror("XY"), frame)
        bad = Item(replace(screw.part, shape=mirrored), 1, *inspect_solid(mirrored), "rigid")
        changed = [bad if it is screw else it for it in self.items]
        errors = hardware_checks(changed, self.selection)
        self.assertTrue(any(e["field"] == "hole_yz_mm" and e["part"] == screw.part.name
                            for e in errors))
        check, data, outcome = run([rotor, bad], poses)[0][0]
        self.assertEqual((check.interface, check.relation), ("rotor_thread", "same_link"))
        self.assertEqual(outcome, ("hard", "interference"))
        self.assertAlmostEqual(data["common_mm3"], 3.76129747, places=5)
        adapter = self.by_name["index_mcp_rotor_adapter"]
        for body, volume in ((rotor, 3.76129747), (adapter, 3.01592895)):
            # Mirror the hole pattern instead of the screw. All screw centres
            # are now correct, so only the pairwise solid test can catch it.
            flipped = place(place(body.part.shape, np.linalg.inv(frame)).mirror("XY"), frame)
            reverse = Item(replace(body.part, shape=flipped), 1, *inspect_solid(flipped), "rigid")
            _, evidence, outcome = run([reverse, screw], poses)[0][0]
            self.assertEqual(outcome, ("hard", "interference"))
            self.assertAlmostEqual(evidence["common_mm3"], volume, places=5)
        self.assertAlmostEqual(rotor.part.shape.Volume(), original, places=8)

    def test_crossing_periodic_surfaces_do_not_look_like_mates(self):
        pair = [self.by_name[n] for n in ("drive_index_dip_stator", "drive_middle_dip_stator")]
        poses = samples([], [], [], 2, ["index"], 3.)
        check, data, outcome = run(pair, poses)[0][1]
        self.assertEqual(check.poses, [1])
        self.assertEqual(outcome, ("hard", "interference"))
        self.assertGreater(data.get("common_lower_mm3") or data["common_mm3"], 0.)


class TestSlim(unittest.TestCase):
    def test_distal_link_and_tip_allow_only_the_designed_slide(self):
        design = design_for("slim")
        poses = samples(["neutral"], [], [], 2, design=design)

        def finger(name, x):
            p = design.sk.Part(name, "index_dip", box(x), "PETG", "print",
                               "#343434", "finger", {"joint": "index_dip"})
            return Item(p, 1, *inspect_solid(p.shape), channel(p))

        tongue = finger("index_dip_link", 0.)
        for x, expected in ((2.1, ("info", "tongue_fit")), (2.2, ("info", "tongue_fit")),
                            (2.3, ("hard", "missing_mate")), (1.9, ("hard", "interference"))):
            with self.subTest(x=x):
                parts = [tongue, finger("index_dip_tip", x)]
                rows, _ = run(parts, poses, design=design)
                self.assertEqual(rows[0][0].interface, "tip_pocket")
                self.assertEqual(rows[0][2], expected)

    def test_slim_palm_interfaces_and_thumb_cmc_coupled_warning(self):
        design = design_for("slim")
        poses = samples(["neutral"], [], [], 2, design=design)

        def palm_part(name, x, group="palm"):
            p = design.sk.Part(name, "palm", box(x), "PETG", "print", "#343434", group, {})
            return Item(p, 1, *inspect_solid(p.shape), channel(p))

        # Slim board insulator naming: palm_board_insulator_1 sits between palm_frame and wrist_interposer.
        parts = [palm_part("palm_frame", 0.), palm_part("palm_board_insulator_1", 2.),
                 palm_part("wrist_interposer", 4., group="electronics"),
                 palm_part("palm_guard", 10.), palm_part("palm_guard_1_screw", 12.),
                 palm_part("palm_index_spread_seat", 20.), palm_part("palm_index_spread_seat_1_screw", 22.)]
        rows, _ = run(parts, poses, design=design)
        by_pair = {frozenset((parts[c.i].part.name, parts[c.j].part.name)): (c.interface, out)
                   for c, _, out in rows}
        self.assertEqual(by_pair[frozenset(("palm_frame", "palm_board_insulator_1"))],
                         ("board_boss", ("info", "nominal_mate")))
        self.assertEqual(by_pair[frozenset(("palm_board_insulator_1", "wrist_interposer"))],
                         ("board_insulator", ("info", "nominal_mate")))
        self.assertEqual(by_pair[frozenset(("palm_guard", "palm_guard_1_screw"))],
                         ("guard_clamp", ("info", "nominal_mate")))
        self.assertEqual(by_pair[frozenset(("palm_index_spread_seat", "palm_index_spread_seat_1_screw"))],
                         ("base_clamp", ("info", "nominal_mate")))

        # Slim thumb CMC floor rule: CMC < 5 deg while opposition in [20, 70] warns without clipping.
        probe = samples([], [], [], 2, design=design, custom={
            "bad_cmc": {"thumb_opposition": 55., "thumb_cmc": 4.5},
            "ok_cmc": {"thumb_opposition": 55., "thumb_cmc": 5.5},
        })
        cw = coupled_warnings(probe, design)
        self.assertEqual(len(cw), 1)
        self.assertEqual(cw[0]["pose"], "bad_cmc")
        self.assertEqual(cw[0]["min_cmc_deg"], 5.)
        self.assertEqual(probe[0].angles["thumb_cmc"], 4.5)

    def test_slim_coupled_warnings_keep_original_test_angles(self):
        design = design_for("slim")
        poses = samples([], [], [], 2, design=design, custom={
            "probe": {"index_spread": 2., "middle_spread": -2.,
                      "little_mcp": 95., "little_pip": 110.}})
        self.assertTrue(spread_warnings(poses, design))
        if "pip_derate" in design.sk.CONFIG["finger_limits"]:
            self.assertLess(coupled_warnings(poses, design)[0]["pip_limit_deg"], 110.)
        self.assertEqual(poses[0].angles["little_pip"], 110.)
        self.assertEqual(poses[0].angles["middle_spread"], -2.)

    def test_slim_frames_and_bent_world_positions(self):
        design = design_for("slim")
        paths = validate_axes(design)
        items, selected = collect(["mechanism"], ["drives"], design)
        self.assertEqual(hardware_checks(items, selected, design), [])
        self.assertEqual(len(items), 60)
        self.assertTrue(all(isinstance(x.part, design.sk.Part) for x in items))
        pose = samples([], [], [], 2, design=design,
                       custom={"flex": {"index_spread": -5, "index_mcp": 20}})[0]
        it = next(it for it in items if it.part.name == "drive_index_pip_stator")
        neutral = np.array([*it.part.shape.Center().toTuple(), 1.])
        expected = (pose.delta[it.part.link] @ neutral)[:3]
        actual = it.part.posed(pose.angles).shape.Center().toTuple()
        np.testing.assert_allclose(actual, expected, atol=1e-6, rtol=0)
        self.assertGreater(np.linalg.norm(expected - (sk.delta(pose.angles)[it.part.link] @ neutral)[:3]),
                           .1)
        jobs, _ = plan(items, ("mechanism",), [pose], paths, Limits(), design=design)
        self.assertGreater(len(jobs), 0)
        # This legal single-axis setting collides with the neighbouring digit.
        stress = samples([], [], [], 2, design=design, custom={"stress": {"ring_spread": 8.}})
        pair = [p for p in items if p.part.name in {"drive_little_dip_stator", "drive_ring_pip_stator"}]
        rows, _ = run(pair, stress, design=design)
        self.assertEqual(rows[0][2], ("hard", "interference"))
        self.assertGreater(rows[0][1]["common_mm3"], 400.)
        with self.assertRaises(ValueError):
            collect(["mechanism"], ["transmission"], design)

    def test_slim_screw_length_and_clocking(self):
        from slim.architecture import stack
        design = design_for("slim")
        profile = design.sk
        items = []
        for j in profile.joints():
            if j.digit == "thumb":
                continue
            frame = profile.drive_frame(j.name)
            for kind, local, link in (("rotor", stack.rotor_screws(), j.child),
                                      ("ear", stack.ear_screws(), j.parent)):
                if kind == "ear" and link == "palm":
                    continue
                for i, shape in enumerate(local, 1):
                    p = profile.Part(f"{j.name}_{kind}_screw_{i}", link, place(shape, frame),
                                     "steel", "buy", "#333333", "finger", {"joint": j.name})
                    items.append(Item(p, 1, *inspect_solid(p.shape), channel(p)))
        selection = {"mechanism": ["fingers"]}
        self.assertEqual(hardware_checks(items, selection, design), [])
        screw = items[0]
        # A baseline-length shank would enter the reducer despite a through-hole.
        y, z = stack.ROTOR_YZ[0]
        long_shank = stack.axial(5.65, 10.65, .8, y, z)
        long_head = stack.axial(10.65, 11.15, 1.2, y, z)
        changed = place(long_shank.fuse(long_head), profile.drive_frame("index_spread"))
        items[0] = replace(screw, part=replace(screw.part, shape=changed))
        issues = hardware_checks(items, selection, design)
        self.assertTrue(any(e["part"] == screw.part.name and e["field"] == "screw_axial_mm"
                            for e in issues))
        self.assertTrue(any(e["part"] == screw.part.name and e["field"] == "insertion_mm"
                            for e in issues))


if __name__ == "__main__":
    unittest.main()
