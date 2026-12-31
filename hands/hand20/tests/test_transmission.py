"""Nominal geometry checks. No inference of usable thread, strength or motor rating."""
from itertools import combinations
from math import pi
import unittest

import cadquery as cq
import numpy as np

from handcad import drives, mounts, transmission as tr
from handcad.core import place
from handcad.skeleton import JOINTS, drive_frame, frames


# Drawing in drive YZ, clockwise viewed from +X, no screw at (0,+5.1).
PATTERN = ((4.41672956, 2.55), (4.41672956, -2.55), (0., -5.1),
           (-4.41672956, -2.55), (-4.41672956, 2.55))


class TransmissionTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.parts = tr.build()
        cls.ring = tr.adapter()
        cls.screw = tr.screw()

    def test_instances(self):
        self.assertEqual(len(self.parts), 120)
        self.assertEqual(len({p.name for p in self.parts}), 120)
        for part in self.parts:
            self.assertEqual(part.group, 'transmission')
            self.assertEqual(part.link, part.meta['joint'])
            self.assertEqual(len(part.shape.Solids()), 1)
            self.assertTrue(part.shape.isValid(), part.name)
        for joint in JOINTS:
            subset = [p for p in self.parts if p.link == joint]
            self.assertEqual(sorted(p.process for p in subset), ['buy'] * 5 + ['machine'])
            self.assertEqual(sum(p.meta['sku'] == 'SNZCXS-M1.6-5' for p in subset), 5)

    def test_output_clocking_and_motion(self):
        # Compare actual off-axis part positions to child frames, including thumb roll.
        zero = frames()
        for pose in ('neutral', 'spread', 'rest', 'pinch', 'fist'):
            posed = frames(pose)
            for joint in JOINTS:
                drive = posed[joint] @ np.linalg.inv(zero[joint]) @ drive_frame(joint)
                for part in self.parts:
                    if part.link != joint:
                        continue
                    if part.process == 'machine':
                        point = self.ring.Center().toTuple()
                    else:
                        y, z = PATTERN[int(part.name.rsplit('_', 1)[1]) - 1]
                        point = self.screw.Center().x, y, z
                    expected = (drive @ (*point, 1))[:3]
                    actual = part.posed(pose).shape.Center().toTuple()
                    np.testing.assert_allclose(actual, expected, atol=1e-6, rtol=0.)

    def test_through_holes_and_seats(self):
        box = self.ring.BoundingBox()
        np.testing.assert_allclose((box.xmin, box.xmax, box.ylen, box.zlen),
                                   (9.55, 11.05, 13.2, 13.2), atol=1e-6)
        self.assertTrue(self.ring.isInside((10, 0, 5.1)))
        self.assertFalse(self.ring.isInside((10, 0, 2.29)))
        self.assertTrue(self.ring.isInside((10, 0, 2.31)))
        flats = [f for f in self.ring.Faces() if f.geomType() == 'PLANE']
        np.testing.assert_allclose([f.Area() for f in flats],
                                   [pi * (6.52**2 - 2.38**2 - 5 * 0.99**2)] * 2)
        screws = [self.screw.translate((0, y, z)) for y, z in PATTERN]
        for screw in screws:
            self.assertAlmostEqual(self.ring.distance(screw), 0.15)
        for a, b in combinations(screws, 2):
            self.assertGreater(a.distance(b), 2.69)

    def test_rotor_arm_and_driver(self):
        # Use the actual mating solids rather than another copy of the hole pattern.
        joint = 'thumb_mcp'
        frame = drive_frame(joint)
        drive = {p.meta['role']: p.shape for p in drives.build() if p.meta['joint'] == joint}
        arm_local = mounts.arm(end=9, width=8)
        arm = place(arm_local, frame)
        for part in self.parts:
            if part.link != joint:
                continue
            for mate in (arm, drive['rotor']):
                self.assertAlmostEqual(part.shape.intersect(mate).Volume(), 0.)
                self.assertAlmostEqual(part.shape.distance(mate), 0.)
            self.assertGreater(part.shape.distance(drive['stator']), 0.4)
        for i, (y, z) in enumerate(PATTERN):
            # Start at the head seat, including clearance to feed the screw.
            lane = cq.Solid.makeCylinder(1.5, 40, (12.65, y, z), (1, 0, 0))
            self.assertAlmostEqual(lane.intersect(arm_local).Volume(), 0.)
            screw = self.screw.translate((0, y, z))
            # The whole nominal bearing annulus must sit on metal.
            face = next(f for f in screw.Faces()
                        if f.geomType() == 'PLANE' and abs(f.Center().x - 12.65) < 1e-6)
            self.assertAlmostEqual(face.intersect(arm_local).Area(), pi * (1.2**2 - .95**2))
            for j, (a, b) in enumerate(PATTERN):
                if i != j:
                    self.assertGreater(lane.distance(self.screw.translate((0, a, b))), 2.39)

    def test_head_and_depth(self):
        box = self.screw.BoundingBox()
        np.testing.assert_allclose((box.xmin, box.xmax, box.ylen, box.zlen),
                                   (7.65, 13.15, 2.4, 2.4), atol=1e-6)
        self.assertTrue(self.screw.isInside((12.66, 1.1, 0)))
        self.assertFalse(self.screw.isInside((12.64, 1.1, 0)))
        self.assertTrue(self.screw.isInside((12.84, 0, 0)))
        self.assertFalse(self.screw.isInside((12.86, 0, 0)))
        # At .60 radius the six lobes admit the tool but web remains between them.
        for i in range(12):
            y, z = 0.60 * np.array([np.cos(i*pi/6), np.sin(i*pi/6)])
            self.assertEqual(self.screw.isInside((13.0, y, z)), bool(i % 2))


if __name__ == '__main__':
    unittest.main()
