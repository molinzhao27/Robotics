"""Fit tests on the actual HAND20 parts. Units are mm, degrees and mm³."""
from collections import Counter
from math import pi
import unittest

import cadquery as cq
import numpy as np

from handcad import drives, fingers, mounts, transmission
from handcad.core import place
from handcad.skeleton import FINGERS, POSES, drive_frame, frames, joints, lengths, motion_warnings


def local(part, joint):
    return place(part.shape, np.linalg.inv(drive_frame(joint)))


def overlap(a, b):
    return sum(s.Volume() for s in a.intersect(b).Solids())


class FingerTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        parts = fingers.build()
        cls.parts = {p.name: p for p in parts}
        cls.instance_count = len(parts)
        cls.drives = {p.name: p for p in drives.build()}
        cls.axes = [j for j in joints() if j.digit in FINGERS]
        cls.seats = {p.meta["seat"]: p for p in cls.parts.values() if "seat" in p.meta}
        cls.arms = {p.link: p for p in cls.parts.values() if p.name.endswith(("_arm", "_yoke"))}

    def test_solid_inventory_and_ownership(self):
        self.assertEqual(self.instance_count, len(self.parts))
        self.assertEqual(Counter(p.process for p in self.parts.values()),
                         {"buy": 68, "print": 7, "machine": 19})
        self.assertEqual(set(self.arms), {j.child for j in self.axes})
        self.assertEqual(set(self.seats), {j.name for j in self.axes if j.parent != "palm"})
        for p in self.parts.values():
            self.assertEqual(p.group, "finger")
            self.assertTrue(p.shape.isValid(), p.name)
            self.assertEqual(len(p.shape.Solids()), 1, p.name)
            self.assertGreater(p.shape.Volume(), 0.)
            self.assertIn(p.link, self.arms)
        for j in self.axes:
            if j.parent != "palm":
                self.assertEqual(self.seats[j.name].link, j.parent)
                for i in range(1, 5):
                    self.assertEqual(self.parts[f"{j.name}_ear_screw_{i}"].link, j.parent)
        with self.assertRaises(ValueError):
            mounts.bridge("thumb_cmc", "thumb_mcp", "thumb")

    def test_ear_stack_land_and_tool_access(self):
        # The Ø3 driver envelope is wider than the proposed T4 blade. Check
        # its entire approach before dressing the harness or adding neighbours.
        seat = mounts.seat()
        can = cq.Solid.makeCylinder(8., 18.9, (-9.55, 0, 0), (1, 0, 0))
        self.assertAlmostEqual(seat.distance(can), .2)
        for i, (y, z) in enumerate(mounts.EAR_YZ, 1):
            p = self.parts[f"index_mcp_ear_screw_{i}"]
            self.assertEqual(p.meta["sku"], "SNZCXS-M1.6-4")
            s = local(p, "index_mcp")
            box = s.BoundingBox()
            np.testing.assert_allclose([box.xmin, box.xmax, box.ylen, box.zlen],
                                       [-2.25, 2.25, 2.4, 2.4], atol=1e-6)
            self.assertAlmostEqual(s.distance(can), .4, places=6)
            stator = self.drives["drive_index_mcp_stator"].shape
            self.assertLess(overlap(p.shape, stator), 1e-6)
            self.assertAlmostEqual(p.shape.distance(stator), 0., places=6)
            head = next(f for f in s.Faces() if f.geomType() == "PLANE"
                        and abs(f.Center().x + 1.75) < 1e-6)
            self.assertAlmostEqual(head.intersect(seat).Area(), pi * (1.2**2 - .95**2))
            lane = cq.Solid.makeCylinder(1.5, 40., (-1.75, y, z), (-1, 0, 0))
            self.assertAlmostEqual(lane.distance(can), .1, places=6)
            for joint, carrier in self.seats.items():
                self.assertLess(overlap(lane, local(carrier, joint)), 1e-6, joint)

    def test_motor_insertion_and_root_access(self):
        # Straight insertion from +X. The rear cylinder goes through the
        # plate. The ear square stops at +0.75. Wires attach afterwards.
        bore = cq.Solid.makeCylinder(8., 50., (-9.55, 0, 0), (1, 0, 0))
        ears = cq.Solid.makeBox(40., 16., 16., (.75, -8., -8.))
        for name, part in self.seats.items():
            carrier = local(part, name)
            self.assertAlmostEqual(carrier.distance(bore), .2, places=5, msg=name)
            self.assertLess(overlap(carrier, ears), 1e-6, name)
            motor = self.drives[f"drive_{name}_stator"].shape
            self.assertAlmostEqual(motor.distance(part.shape), 0., places=6, msg=name)
            self.assertLess(overlap(motor, part.shape), 1e-6, name)
        adapter = transmission.adapter()
        for name, part in self.arms.items():
            root = local(part, name)
            self.assertAlmostEqual(root.distance(adapter), 0., places=6)
            self.assertLess(overlap(root, adapter), 1e-6, name)
            self.assertTrue(root.isInside((11.85, 0, 5.1)), name)
            for y, z in transmission.HOLES:
                self.assertFalse(root.isInside((11.85, y + .94, z)), name)
                self.assertTrue(root.isInside((11.85, y + .96, z)), name)
                self.assertLess(overlap(root, cq.Solid.makeCylinder(
                    1.5, 40., (12.65, y, z), (1, 0, 0))), 1e-6, name)

    def test_bolted_prints_are_continuous(self):
        # Every separate print has a cheek or tongue with two real screws.
        # Check both bearing faces, both screw paths and all 50 contacts.
        def mate(a, b):
            self.assertEqual(a.link, b.link)
            self.assertLess(a.shape.distance(b.shape), 1e-6, (a.name, b.name))
            self.assertLess(overlap(a.shape, b.shape), 1e-6, (a.name, b.name))

        for p in self.parts.values():
            if p.process != "print":
                continue
            tip = p.name.endswith("_tip")
            prefix = p.link + ("_tip" if tip else "_arm")
            pairs = [(self.arms[p.link], prefix)]
            if not tip:
                target = p.link.replace("_mcp", "_pip")
                pairs.append((self.seats[target], target + "_seat"))
            for metal, prefix in pairs:
                mate(p, metal)
                for i in (1, 2):
                    screw = self.parts[f"{prefix}_screw_{i}"]
                    mate(p, screw)
                    mate(metal, screw)

    def test_print_bores_and_roofs(self):
        # Preserve circular clearance, the pitched roof and material above it.
        for part in self.parts.values():
            if part.process != "print":
                continue
            body = local(part, part.link)
            inner = -7.25 if part.name.endswith("_tip") else -5.25
            bores = [(inner, 6.35, 15.)]
            if "span_mm" in part.meta:
                bores.append((.75, 4.35, part.meta["span_mm"] - 13.2))
            for x0, x1, y in bores:
                for z in (-2.25, 2.25):
                    gauge = cq.Solid.makeCylinder(1.149, x1 - x0, (x0, y, z), (1, 0, 0))
                    self.assertLess(overlap(body, gauge), 1e-6, part.name)
                    x = (x0 + x1) / 2
                    self.assertFalse(body.isInside((x, y, z + 1.65)))
                    self.assertTrue(body.isInside((x, y, z + 1.66)))

    def test_short_crescent_section(self):
        body = local(self.arms["little_pip"], "little_pip")
        section = cq.Face.makePlane(80, 80, (3.5, 0, 0), (1, 0, 0)).intersect(body)
        self.assertEqual(len(section.Faces()), 1)
        self.assertAlmostEqual(section.Area(), 19.8453, places=3)
        # 1.777 at the centre, thickening toward both shoulders.
        self.assertTrue(body.isInside((3.5, 12.301, 0)))
        self.assertTrue(body.isInside((3.5, 14.076, 0)))
        self.assertFalse(body.isInside((3.5, 14.078, 0)))

    def test_independent_bends_and_converging_spread(self):
        for j in self.axes:
            q = {j.name: j.limits[1]}
            for other in FINGERS:
                tip = self.parts[other + "_dip_tip"]
                travel = (tip.posed(q).shape.Center() - tip.shape.Center()).Length
                if other == j.digit:
                    self.assertGreater(travel, 1.)
                else:
                    self.assertLess(travel, 1e-6)
            if j.name in self.seats:
                # Returning cheek clears the fixed barrel even at full bend.
                stator = self.drives[f"drive_{j.name}_stator"].shape
                moving = self.arms[j.name].posed(q).shape
                self.assertAlmostEqual(stator.distance(moving), .60, places=5, msg=j.name)
        # Legal individual spreads can collide with a neighbouring drive.
        q = {"index_spread": 1.4, "middle_spread": -1.4}
        self.assertTrue(motion_warnings(q))
        screw = next(p for p in transmission.build() if p.name == "index_dip_rotor_screw_1")
        stator = self.drives["drive_middle_dip_stator"]
        self.assertGreater(overlap(screw.posed(q).shape, stator.posed(q).shape), 1.9)

    def test_distal_envelope_and_motion(self):
        # Test the material at the retainer and pad in each actual pose,
        # including the little finger where the transition is shortest.
        for digit in FINGERS:
            joint = f"{digit}_dip"
            length = lengths(digit)[2]
            tip = self.parts[joint + "_tip"]
            self.assertAlmostEqual(local(tip, joint).BoundingBox().ymax, length - 2., places=5)
            forbidden = cq.Solid.makeBox(12., 15., 30., (8.95, length - 11., -15.))
            self.assertLess(overlap(local(self.arms[joint], joint), forbidden), 1e-6)
            for pose in POSES:
                frame = frames(pose)[joint]
                post = (frame @ (0, length - 6., 6.1, 1.))[:3]
                self.assertTrue(tip.posed(pose).shape.isInside(tuple(post)), (joint, pose))
                motor = self.drives[f"drive_{joint}_stator"].posed(pose)
                arm = self.arms[joint].posed(pose)
                self.assertAlmostEqual(motor.shape.distance(arm.shape), .60, places=5)


if __name__ == "__main__":
    unittest.main()
