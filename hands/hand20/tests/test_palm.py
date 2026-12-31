"""Regression gauges for the HAND20 fixed frame. Dimensions are world mm."""
import math
from pathlib import Path
import re
import unittest

import cadquery as cq
import numpy as np

from handcad import drives, electronics, fingers, mounts, palm, thumb
from handcad.core import place
from handcad.skeleton import CONFIG, POSES, delta, drive_frame, joints


def _group(shapes):
    return cq.Compound.makeCompound(list(shapes))


def _cylinder(radius, z0, z1):
    return cq.Solid.makeCylinder(radius, z1-z0, (0, 0, z0))


def _board_study():
    """Read the interposer's actual drills and top courtyards in the palm frame."""
    pcb = Path(__file__).resolve().parents[1] / "electronics" / "interposer.kicad_pcb"
    study = pcb.read_text()
    thickness = float(re.search(r"\(thickness ([^)]+)", study)[1])
    holes, courtyards = {}, []
    for footprint in study.split("(footprint ")[1:]:
        u, v, angle = map(float, re.search(r"\(at ([^)]+)", footprint)[1].split())
        x, y = u-100, 100-v
        ref = re.search(r'\(fp_text reference "([^"]+)"', footprint)[1]
        if ref.startswith("H"):
            drill = re.search(r'np_thru_hole circle \(at 0 0\).*?\(drill ([^)]+)', footprint)
            land = re.search(r'\(fp_circle \(center 0 0\) \(end ([^ ]+) 0\) '
                             r'\(layer "F.CrtYd"', footprint)
            holes[x, y] = float(drill[1]), float(land[1])
        else:
            box = re.search(r'\(fp_rect \(start ([^)]+)\) \(end ([^)]+)\) '
                            r'\(layer "F.CrtYd"', footprint)
            a, b, c, d = map(float, (box[1] + " " + box[2]).split())
            # KiCad board Y points down. Lift each plug straight out with the guard off.
            prism = cq.Solid.makeBox(c-a, d-b, 24, (a, -d, 0))
            courtyards.append(prism.rotate((0, 0, 0), (0, 0, 1), -angle)
                              .translate((x, y, palm.BOARD_Z+thickness)))
    return thickness, holes, courtyards


class PalmTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.parts = palm.build()
        cls.by_name = {part.name: part for part in cls.parts}
        cls.frame = cls.by_name["palm_frame"].shape
        cls.guard = cls.by_name["palm_guard"].shape
        cls.electrical = {p.name: p for p in electronics.build() if p.link == "palm"}

    def clear(self, a, b):
        self.assertLess(abs(a.intersect(b).Volume()), 1e-5)

    def seated(self, a, b):
        self.clear(a, b)
        self.assertLess(a.distance(b), 1e-6)

    def test_single_solids_and_ownership(self):
        self.assertEqual(len(self.parts), len(self.by_name))
        self.assertEqual(len(self.parts), 80)
        self.assertFalse(self.by_name.keys() & self.electrical.keys())
        self.assertEqual({p.name for p in self.parts if p.process == "print"},
                         {"palm_frame", "palm_guard"})
        for part in self.parts:
            with self.subTest(part=part.name):
                self.assertEqual((part.group, part.link), ("palm", "palm"))
                self.assertTrue(part.shape.isValid())
                self.assertEqual(len(part.shape.Solids()), 1)
                self.assertGreater(part.shape.Volume(), 0)

    def test_receivers_wall_and_setting_tool(self):
        walls, lanes = [], []
        for fixing in palm._fixings():
            insert = self.by_name[f"palm_{fixing.name}_insert"]
            r = insert.meta["pilot_diameter_mm"]/2
            depth = insert.meta["length_mm"]
            outside = r + (1.6 if fixing.arm else 1.3)
            wall = _cylinder(outside, -depth, 0).cut(_cylinder(r, -depth, 0))
            walls.append(fixing.locate(wall))
            # Keep the shank clear of the work. The cuff needs a stepped
            # heat tip with a short nose that fits the recessed pilot.
            lane = _cylinder(2.9 if fixing.arm else 2.35, .4, 20)
            lanes.append(fixing.locate(lane.fuse(_cylinder(r-.1, 0, .5))))
            if fixing.length:
                screw = self.by_name[f"palm_{fixing.name}_screw"]
                reach = screw.meta["length_mm"] - screw.meta["grip_mm"]
                self.assertGreaterEqual(reach, 3.25)
                self.assertLessEqual(reach, 4.2)
        self.assertEqual(len(walls), 28)
        self.assertLess(abs(_group(walls).cut(self.frame).Volume()), 1e-5)
        self.clear(self.frame, _group(lanes))

    def test_interposer_drill_stack_and_connector_service(self):
        thickness, holes, plugs = _board_study()
        self.assertEqual(set(holes), set(palm.BOARD_XY))
        self.assertEqual(len(plugs), 10)
        board = self.electrical["wrist_interposer"].shape
        self.assertAlmostEqual(board.BoundingBox().zlen, thickness)
        self.assertAlmostEqual(board.BoundingBox().zmin, palm.BOARD_Z)
        hardware = []
        for i, xy in enumerate(palm.BOARD_XY, 1):
            with self.subTest(station=xy):
                drill, radius = holes[xy]
                washer = self.by_name[f"palm_board_{i}_insulator"].shape
                screw = self.by_name[f"palm_board_{i}_screw"].shape
                hw = self.by_name[f"palm_board_{i}_insert"].shape
                for part in (washer, screw, hw):
                    b = part.BoundingBox()
                    np.testing.assert_allclose(b.center.toTuple()[:2], xy, atol=1e-6)
                    self.assertLessEqual(b.xlen, 2*radius + 1e-6)
                self.assertAlmostEqual(drill, 2.4)
                self.assertAlmostEqual(washer.Volume(),
                                       math.pi*(radius**2-(drill/2)**2)*palm.INSULATOR)
                self.seated(washer, self.frame)
                self.seated(washer, board)
                self.seated(screw, board)
                self.clear(screw, washer)
                self.assertAlmostEqual(screw.BoundingBox().zmax, palm.BOARD_Z+thickness+1.3)
                hardware.extend((screw, washer, hw))
        self.clear(_group(plugs), _group([self.frame, *hardware]))
        self.seated(self.guard, self.frame)
        self.assertGreaterEqual(self.guard.BoundingBox().zmin - (palm.BOARD_Z+thickness+3),
                                1.79)
        # Extraction sweep of the fully populated rectangle after unplugging
        # and lifting the guard, with the four corner pillars still in place.
        self.clear(self.frame, cq.Solid.makeBox(46, 30, 26, (-23, 9, palm.BOARD_Z)))

    def test_cuff_tie_arm_and_guard(self):
        tongue = palm.cuff_tongue()
        self.assertEqual(len(tongue.Solids()), 1)
        self.seated(self.frame, tongue)
        self.seated(self.frame, self.electrical["wrist_loom_band"].shape)
        self.clear(self.frame, cq.Solid.makeBox(16, 3, 12, (-8, -25, -6)))
        self.assertEqual(set(palm.ARM_XZ), {(x, z) for x in (-18, 18) for z in (-8, 8)})
        for role, land, stations in (("cuff", tongue, palm.CUFF_XY),
                                     ("lid", self.guard, palm.LID_XY)):
            for i, xy in enumerate(stations, 1):
                screw = self.by_name[f"palm_{role}_{i}_screw"].shape
                self.seated(land, screw)
                np.testing.assert_allclose(screw.BoundingBox().center.toTuple()[:2], xy)
        for i, (x, y) in enumerate(palm.SHIELD_XY, 1):
            insert = self.by_name[f"palm_shield_{i}_insert"].shape
            self.assertAlmostEqual(insert.BoundingBox().zmax, palm.SHIELD_Z)
            self.clear(self.guard, _cylinder(2., palm.SHIELD_Z, 28.).translate((x, y, 0)))

    def test_knuckle_cover_service_envelope(self):
        # Interface gauges remain independent of the skin selected for export.
        ceiling = cq.Solid.makeBox(59, 40, 2, (-29.5, 4., 19.3))
        for i in range(1, 5):
            screw = self.by_name[f"palm_lid_{i}_screw"].shape
            self.assertAlmostEqual(ceiling.distance(screw), .8)
        lanes = []
        for joint in palm.BASES:
            if joint.endswith("_spread"):
                opening = cq.Solid.makeCylinder(8., 16., (13.25, 0, 0), (1, 0, 0))
                lanes.append(place(opening, drive_frame(joint)))
        self.assertEqual(len(lanes), 4)
        self.clear(_group(lanes), _group(p.shape for p in self.parts))

    def test_seats_backing_ears_and_tail(self):
        bases = [j.name for j in joints() if j.parent == "palm"]
        self.assertEqual(tuple(bases), palm.BASES)
        self.assertEqual(len(bases), 5)
        motors = {p.name: p.shape for p in drives.build() if p.link == "palm"}
        access = []
        for joint in bases:
            with self.subTest(joint=joint):
                carrier = self.by_name[f"palm_{joint}_seat"].shape
                motor = motors[f"drive_{joint}_stator"]
                self.seated(carrier, motor)
                self.seated(carrier, self.frame)
                # A seated tab must bear over a face. A tangent edge or a
                # detached support cannot pass this shallow compression gauge.
                shift = tuple(-.02*palm.seat_frame(joint)[:3, 0])
                bearing = carrier.translate(shift).intersect(self.frame).Volume() / .02
                self.assertGreater(bearing, 50)
                self.clear(self.frame, motor)
                for i, (y, z) in enumerate(mounts.EAR_YZ, 1):
                    screw = self.by_name[f"{joint}_ear_screw_{i}"]
                    self.assertEqual(screw.meta["sku"], "SNZCXS-M1.6-4")
                    self.seated(screw.shape, carrier)
                    self.clear(screw.shape, motor)
                    lane = cq.Solid.makeCylinder(1.45, 24, (-26, y, z), (1, 0, 0))
                    access.append(place(lane, drive_frame(joint)))
                for i in (1, 2):
                    self.seated(self.by_name[f"palm_{joint}_{i}_screw"].shape, carrier)
                flat = CONFIG["interface"]["flat_tail"]
                for depth in (None, flat["shoe_depth"]+flat["thickness"],
                              flat["nominal_loop_projection"]):
                    rear = palm.tail_keepout(joint, depth)
                    self.assertAlmostEqual(rear.Volume(), math.pi*8**2*(depth or 3.15))
                    if depth is None:
                        access.append(rear)
        self.clear(self.frame, _group(access))

    def test_actual_output_yokes_in_named_poses(self):
        links = {p.link: p.shape for p in [*fingers.build(), *thumb.build()]
                 if p.link in palm.BASES and p.name.endswith("_yoke")}
        self.assertEqual(set(links), set(palm.BASES))
        for pose in POSES:
            moved = delta(pose)
            for joint, shape in links.items():
                with self.subTest(pose=pose, joint=joint):
                    yoke = place(shape, moved[joint])
                    carrier = self.by_name[f"palm_{joint}_seat"].shape
                    self.assertGreater(yoke.distance(carrier), .4)
