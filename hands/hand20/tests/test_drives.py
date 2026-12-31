"""Nominal J1506 geometry, purchase counts and kinematics (mm, g)."""
from itertools import product
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import cadquery as cq
import numpy as np

from handcad import drives
from handcad.core import place
from handcad.skeleton import JOINTS, drive_frame, joints


class DriveTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        parts = drives.build()
        cls.parts = {p.name: p for p in parts}
        cls.count = len(parts)
        inverse = np.linalg.inv(drive_frame("thumb_mcp"))
        cls.local = {p.meta["role"]: place(p.shape, inverse)
                     for p in parts if p.meta["joint"] == "thumb_mcp"}

    def test_one_purchase_per_axis(self):
        self.assertEqual(len(self.parts), self.count)
        self.assertEqual(self.count, 60)
        self.assertEqual(sum(p.process == "buy" for p in self.parts.values()), 20)
        for joint in joints():
            code = f"drive_{joint.name}_"
            fixed, moving, pads = (self.parts[code + role]
                                   for role in ("stator", "rotor", "contacts"))
            self.assertEqual(fixed.process, "buy")
            self.assertEqual(fixed.meta["sku"], "Mosrac J1506")
            self.assertEqual((fixed.link, moving.link, pads.link),
                             (joint.parent, joint.child, joint.parent))
            for p in moving, pads:
                self.assertEqual(p.process, "reference")
                self.assertEqual(p.meta["included_in"], fixed.name)
            self.assertAlmostEqual(sum(p.meta["mass_g"] for p in (fixed, moving, pads)), 26.)
            for p in fixed, moving, pads:
                self.assertEqual(p.group, "drive")
                self.assertEqual(p.meta["joint"], joint.name)
                self.assertTrue(p.shape.isValid(), p.name)
                self.assertGreater(p.meta["mass_g"], 0)

    def test_output_and_ear_threads(self):
        fixed, output = self.local["stator"], self.local["rotor"]
        for shape, dims in ((fixed, (-9.55, 9.45, 16., 16.)),
                            (output, (7.15, 9.55, 13.4, 13.4))):
            box = shape.BoundingBox()
            np.testing.assert_allclose((box.xmin, box.xmax, box.ylen, box.zlen),
                                       dims, atol=1e-6, rtol=0.)
            self.assertEqual(len(shape.Solids()), 1)
        self.assertAlmostEqual(fixed.distance(output), .05, places=6)
        for y, z in product((-6.7882251, 6.7882251), repeat=2):
            self.assertFalse(fixed.isInside((1.5, y + .79, z)))
            for x in (.76, 2.24):
                self.assertTrue(fixed.isInside((x, y + .81, z)))
            for x in (.74, 2.26):
                self.assertFalse(fixed.isInside((x, y + .81, z)))
        pattern = [*product((-4.41672956, 4.41672956), (-2.55, 2.55)), (0., -5.1)]
        for y, z in pattern:
            self.assertTrue(output.isInside((7.34, y, z)))
            for x in (7.36, 9.54):
                self.assertFalse(output.isInside((x, y + .79, z)))
                self.assertTrue(output.isInside((x, y + .81, z)))
        self.assertTrue(output.isInside((9.54, 0, 5.1)))  # Sixth station blank
        self.assertTrue(output.isInside((8., 0., 0.)))  # Closed centre

    def test_contact_rows(self):
        pads = self.local["contacts"]
        coords = [tuple(round(a, 5) for a in s.Center().toTuple()) for s in pads.Solids()]
        self.assertCountEqual(coords, product((-9.5,), (-3., -1., 1., 3.), (-5.3, 5.3)))
        self.assertAlmostEqual(pads.BoundingBox().xmin, -9.55, places=6)
        self.assertLess(pads.intersect(self.local["stator"]).Volume(), 1e-7)

    def test_rotor_moves_with_joint_and_stator_stays(self):
        # The asymmetric output pattern displaces the centre of mass off axis.
        # A nonzero turn must rotate it, even on the reversed opposition axis.
        for name in JOINTS:
            f = drive_frame(name)
            command = {name: 10.}
            for role in ("stator", "rotor", "contacts"):
                part = self.parts[f"drive_{name}_{role}"]
                centre = self.local[role].Center().toTuple()
                np.testing.assert_allclose(part.shape.Center().toTuple(),
                                           (f @ (*centre, 1))[:3], atol=1e-6, rtol=0.)
                displacement = part.posed(command).shape.Center() - part.shape.Center()
                if role == "rotor":
                    self.assertGreater(displacement.Length, .01)
                else:
                    self.assertLess(displacement.Length, 1e-7)

    def test_step_round_trip(self):
        assembly = cq.Assembly(name="j1506")
        for name, shape in self.local.items():
            assembly.add(shape, name=name)
        with TemporaryDirectory() as directory:
            path = str(Path(directory) / "motor.step")
            assembly.export(path)
            imported = cq.Assembly.importStep(path)
        shapes = {node.split("/")[-1]: shape.moved(loc)
                  for shape, node, loc, _ in imported}
        self.assertEqual(shapes.keys(), self.local.keys())
        for name, shape in shapes.items():
            self.assertTrue(shape.isValid())
            self.assertEqual(len(shape.Solids()), len(self.local[name].Solids()))
            self.assertAlmostEqual(shape.Volume(), self.local[name].Volume(), places=5)


if __name__ == "__main__":
    unittest.main()
