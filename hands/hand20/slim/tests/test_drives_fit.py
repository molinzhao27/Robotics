"""Real solids of one motor against the Slim stack, then all twenty in poses."""
import unittest

import numpy as np

from handcad.core import place
from slim import drives, profile
from slim.architecture import stack


def common(a, b):
    return a.intersect(b).Volume()


def turned(shape, degrees):
    return shape.rotate((0, 0, 0), (1, 0, 0), degrees)


class CompactStack(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.s = drives.local_shapes()
        cls.root, cls.seat = stack.root(12.), stack.seat()
        cls.rotor_screws, cls.ear_screws = stack.rotor_screws(), stack.ear_screws()

    def test_interface_solids_touch_without_overlap(self):
        for name, tools in (('root', [self.root]), ('seat', [self.seat]),
                            ('tail', [stack.tail_keepout()]),
                            ('rotor screw', self.rotor_screws),
                            ('ear screw', self.ear_screws)):
            for tool in tools:
                for role, shape in self.s.items():
                    self.assertLess(common(tool, shape), 1e-5, f'{name} in {role}')
        self.assertLess(self.root.distance(self.s['rotor']), 1e-6)
        self.assertLess(self.seat.distance(self.s['stator']), 1e-6)

    def test_turning_root_clears_the_fixed_bezel(self):
        # Coaxial, so one angle covers the full turn of disc and relieved neck.
        self.assertGreaterEqual(self.root.distance(self.s['stator']), .35)
        for screw in self.rotor_screws:
            self.assertGreaterEqual(screw.distance(self.s['stator']), .35)

    def test_rotor_screw_pattern_and_depth(self):
        rotor, limit = self.s['rotor'], drives.over_depth()
        self.assertEqual(len(self.rotor_screws), 5)
        for screw in self.rotor_screws:
            self.assertLess(common(screw, limit), 1e-9)
            engaged = drives.FRONT - screw.BoundingBox().xmin
            self.assertGreaterEqual(engaged, 1.5)
            self.assertLessEqual(engaged, drives.THREAD_MAX - .25)
        # Negative controls. Wrong clocking hits metal, wrong length is caught.
        self.assertGreater(sum(common(turned(s, 60), rotor) for s in self.rotor_screws), 1.)
        self.assertGreater(common(self.rotor_screws[0].translate((-.5, 0, 0)), limit), .1)

    def test_ear_screws_fill_the_ear_and_clear_the_barrel(self):
        lo, hi = drives.CATALOGUE['stator_ear_x']
        self.assertEqual(len(self.ear_screws), 4)
        barrel = drives.CATALOGUE['motor_diameter'] / 2
        for screw in self.ear_screws:
            b = screw.BoundingBox()
            self.assertGreaterEqual(b.xmax, hi)
            self.assertLess(b.xmin, lo)
            y, z = (b.ymin + b.ymax) / 2, (b.zmin + b.zmax) / 2
            self.assertGreaterEqual(np.hypot(y, z) - b.ylen / 2 - barrel, .35)
            self.assertGreater(common(turned(screw, 10), self.s['stator']), .1)

    def test_child_keepout_covers_ears_seat_and_heads(self):
        for shape in (self.s['stator'], self.seat, *self.ear_screws):
            for v in shape.Vertices():
                self.assertLess(np.hypot(v.Y, v.Z), 12. - .4)
        # Forward of the ears the arm may come in to R8.5.
        front = self.s['stator'].intersect(stack.axial(2.65, 20., 30.)).BoundingBox()
        self.assertLessEqual(max(front.ymax, front.zmax), 8. + 1e-6)

    def test_pads_land_inside_the_tail(self):
        tail = profile.CONFIG['interface']['tail']
        depth = drives.REAR - stack.TAIL_BACK
        self.assertAlmostEqual(depth, sum(tail.values()))
        self.assertAlmostEqual(stack.REAR, drives.REAR)
        room = stack.tail_keepout().BoundingBox()
        for y, z in drives.PAD_CENTRES:
            self.assertLessEqual(np.hypot(y, z) + drives.PAD_DIAMETER / 2, room.zmax)
        ys = sorted({y for y, _ in drives.PAD_CENTRES})
        # Four flat wires leave a row side by side without crossing.
        self.assertGreaterEqual(min(np.diff(ys)), tail['wire_od_max'] + .5)


class TwentyInPose(unittest.TestCase):
    def test_adjacent_pitch_holds_the_stack(self):
        lo, hi = profile.drive_stack()
        self.assertGreaterEqual(hi - lo, drives.FRONT - drives.REAR)
        x = [profile.frames()[f'{f}_mcp'][0, 3] for f in profile.FINGERS]
        for pitch in np.diff(x):
            self.assertGreater(pitch, hi - lo)

    def test_named_poses_have_no_drive_overlap(self):
        links = {j.name: j.parent for j in profile.joints()}
        stator = drives.local_shapes()['stator']
        for pose in profile.POSES:
            profile.pose(pose, check_limits=True)
            D = profile.delta(pose)
            # Boxes give a safe lower bound. Only doubtful pairs need solids.
            for (a, b), gap in profile.drive_gaps(pose).items():
                if gap > 0:
                    continue
                A, B = (place(stator, D[links[n]] @ profile.drive_frame(n)) for n in (a, b))
                self.assertGreater(A.distance(B), .4, f'{pose} {a} {b}')

    def test_row_curls_together_at_zero_spread(self):
        """Purchased motors only. Spread at a tight curl is a contract question."""
        links = {j.name: j.parent for j in profile.joints()}
        stator = drives.local_shapes()['stator']
        for t in np.linspace(0., 1., 11):
            q = {j.name: t * j.limits[1] for j in profile.joints()
                 if j.digit != 'thumb' and not j.name.endswith('spread')}
            D = profile.delta(q)
            for (a, b), gap in profile.drive_gaps(q).items():
                if gap > 0 or 'thumb' in a + b:
                    continue
                A, B = (place(stator, D[links[n]] @ profile.drive_frame(n)) for n in (a, b))
                self.assertGreater(A.distance(B), 1., (float(t), a, b))


if __name__ == '__main__':
    unittest.main()
