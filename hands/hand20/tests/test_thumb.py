"""Real solid and interface checks for the right thumb in millimetres."""
import unittest
from itertools import combinations

import cadquery as cq
import numpy as np
from OCP.BRepCheck import BRepCheck_Analyzer

from engineering.thumb.root_fea import _elements
from engineering.thumb.sections import section
from handcad import drives, electronics, mounts, thumb
from handcad.core import place
from handcad.skeleton import CONFIG, POSES, delta, drive_frame, frames, joints, lengths, tips


def _common(a, b):
    """Ignore boundary-only intersections but account for every closed region."""
    result = a.intersect(b)
    if not result.isValid():
        raise ValueError('Invalid common solid')
    return sum(s.Volume() for s in result.Solids())


def _axial(x1, x2, radius, y=0., z=0.):
    return cq.Solid.makeCylinder(radius, x2 - x1, (x1, y, z), (1, 0, 0))


class ThumbTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        parts = thumb.build()
        cls.parts = {p.name: p for p in parts}
        cls.count = len(parts)
        cls.chain = [j for j in joints() if j.digit == 'thumb']
        cls.stators = {p.meta['joint']: p for p in drives.build()
                       if p.name.startswith('drive_thumb_') and p.name.endswith('_stator')}
        cls.index = next(p for p in mounts.terminal('index_dip', 'finger')
                         if p.name == 'index_dip_tip')

    def local(self, name, joint):
        return place(self.parts[name].shape, np.linalg.inv(drive_frame(joint)))

    def test_instances_and_ownership(self):
        self.assertEqual(self.count, len(self.parts))
        self.assertEqual([j.name for j in self.chain],
                         ['thumb_opposition', 'thumb_cmc', 'thumb_mcp', 'thumb_ip'])
        self.assertEqual({p.link for p in self.parts.values()}, {j.child for j in self.chain})
        self.assertEqual({p.meta['seat'] for p in self.parts.values() if 'seat' in p.meta},
                         {j.name for j in self.chain[1:]})
        for p in self.parts.values():
            self.assertEqual(p.group, 'thumb')
            self.assertTrue(p.shape.isValid(), p.name)
            exact = BRepCheck_Analyzer(p.shape.wrapped, True, False, True)
            self.assertTrue(exact.IsValid(), p.name)
            self.assertEqual(len(p.shape.Solids()), 1, p.name)
            self.assertTrue(all(sh.Closed() for sh in p.shape.Shells()), p.name)
            self.assertGreater(p.shape.Volume(), 0, p.name)
        for j in self.chain:
            screws = [p for p in self.parts.values() if p.name.startswith(j.name + '_ear_screw_')]
            self.assertEqual(len(screws), 0 if j.parent == 'palm' else 4)
            self.assertTrue(all(p.link == j.parent for p in screws))
            self.assertEqual(self.stators[j.name].link, j.parent)

    def test_clocked_seats_roots_and_service(self):
        # A full arm land or complete seat missing from a yoke signals a clock,
        # axial offset or hole-pattern error, even if the assembly looks aligned.
        for j in self.chain:
            arm = j.name + ('_arm' if j.name == 'thumb_ip' else '_yoke')
            body = self.local(arm, j.name)
            self.assertAlmostEqual(mounts.arm().cut(body).Volume(), 0., places=5)
            self.assertAlmostEqual(_common(body, mounts.arm_holes()), 0., places=5)
            tools = [_axial(12.65, 52.65, 1.5, y, z) for y, z in mounts.ROTOR_YZ]
            self.assertAlmostEqual(_common(body, cq.Compound.makeCompound(tools)), 0., places=5)
            if j.parent == 'palm':
                continue
            seat = self.local(j.parent + '_yoke', j.name)
            self.assertAlmostEqual(mounts.seat().cut(seat).Volume(), 0., places=5)
            self.assertAlmostEqual(_common(seat, _axial(-9.55, 35., 8.2)), 0., places=5)
            # The four ears never have to enter the circular through bore.
            # Their entire 16 by 16 envelope must pass from the output side.
            ears = cq.Solid.makeBox(34.25, 16., 16., (.75, -8., -8.))
            self.assertAlmostEqual(_common(seat, ears), 0., places=5)
            tools = [_axial(-41.75, -1.75, 1.55, y, z) for y, z in mounts.EAR_YZ]
            gauge = cq.Compound.makeCompound(tools)
            self.assertAlmostEqual(_common(seat, gauge), 0., places=5)
            motor = place(self.stators[j.name].shape, np.linalg.inv(drive_frame(j.name)))
            self.assertGreater(gauge.distance(motor), .049)

    def test_swept_cmc_clearance(self):
        # These cylindrical probes are invariant under CMC rotation. Include
        # the dangerous 41–65 degree sector explicitly against the real seat.
        body = self.local('thumb_cmc_yoke', 'thumb_cmc')
        for left, right, radius in [(-14.2, 6.25, 12.2), (-2.15, 2.65, 12.45),
                                    (-9.95, 9.85, 8.4), (-3.35, -1.35, 11.4)]:
            self.assertAlmostEqual(_common(body, _axial(left, right, radius)), 0., places=6)
        seat = self.local('thumb_opposition_yoke', 'thumb_cmc')
        for deg in (-15, 0, 41, 55, 57, 65):
            bent = body.rotate((0, 0, 0), (1, 0, 0), -deg)
            self.assertAlmostEqual(_common(seat, bent), 0., places=6)
            self.assertGreaterEqual(seat.distance(bent), .4)

    def test_opposition_root(self):
        # Reference cantilever, 2 N lateral at 100 mm. This also distinguishes
        # the weak and strong moments if a drive or cut axis is transposed.
        t, w = 1.60, 9.40
        reference = cq.Solid.makeBox(t, 2., w, (-t/2, -1., -w/2))
        check = section(reference, [0., 100., 0.], 0.)
        self.assertAlmostEqual(check['x_load_MPa'], 6*200 / (t*t*w), places=5)
        self.assertAlmostEqual(check['z_load_MPa'], 6*200 / (w*w*t), places=5)
        joint = 'thumb_opposition'
        body = self.local(joint + '_yoke', joint)
        tip = (np.linalg.inv(drive_frame(joint)) @ [*tips()['thumb'], 1.])[:3]
        # Two separate webs carry bending beyond the U opening. Guard both
        # net section and thickness. Area alone missed a weak early blend.
        for y in (10.75, 11., 11.25):
            cut = section(body, tip, y)
            self.assertEqual(cut['webs'], 2)
            self.assertGreater(cut['area_mm2'], 12.)
            self.assertGreater(cut['izz_mm4'], 4.)
            self.assertLessEqual(cut['any_direction_MPa'], cut['any_direction_bound_MPa'])

    def test_elastic_element_constant_strain(self):
        # An affine displacement must give exact strains even on skewed tets.
        xyz = np.array([[1., 2., 3.], [3., 2., 3.], [2., 5., 3.], [2., 4., 7.]])
        volume, b, d = _elements(xyz, np.array([[0, 1, 2, 3]]), .33)
        self.assertAlmostEqual(volume[0], 4.)
        a = np.array([[.1, .2, .3], [.4, .5, .6], [.7, .8, .9]])
        u = (xyz @ a.T + [5., 2., 1.]).ravel()
        np.testing.assert_allclose(b[0] @ u, [.1, .5, .9, .6, 1.4, 1.])
        rigid = (xyz @ (a-a.T) + [3., 4., 5.]).ravel()
        np.testing.assert_allclose(b[0] @ rigid, 0., atol=1e-12)
        # 0.1% uniaxial strain with both lateral directions free to contract.
        stress = d @ [.001, -.00033, -.00033, 0., 0., 0.]
        np.testing.assert_allclose(stress, [70., 0., 0., 0., 0., 0.], atol=1e-10)

    def test_guide_and_rear_contacts(self):
        yoke = self.parts['thumb_opposition_yoke'].shape
        loom = next(p for p in electronics.build() if p.name == 'loom_thumb_cmc')
        self.assertEqual(loom.link, 'thumb_opposition')
        self.assertGreaterEqual(loom.shape.distance(yoke), .4)
        # Distance alone would also pass with the loom routed outside the
        # saddle. The section at each mouth must contain the flat bundle.
        local = place(loom.shape, np.linalg.inv(drive_frame('thumb_cmc')))
        channel = (cq.Workplane('XZ', origin=(-10.575, -8.50, .25))
                   .rect(2.45, 5.30).extrude(1.50)
                   .edges('|Y and >X').fillet(.40).val())
        guide = self.local('thumb_opposition_yoke', 'thumb_cmc')
        self.assertAlmostEqual(_common(guide, channel), 0., places=6)
        for y in (-10., -8.55):
            mouth = cq.Solid.makeBox(2.45, .05, 5.30, (-11.80, y, -2.40))
            self.assertGreater(_common(local, mouth) / .05, 3.)
        for j in self.chain[1:]:
            support = self.local(j.parent + '_yoke', j.name)
            rear = CONFIG['interface']['rear_keepout_x']
            self.assertAlmostEqual(_common(support, _axial(*rear, 8.)), 0., places=6)

    def test_fingertip_fit_and_grip(self):
        end = lengths('thumb')[2] - CONFIG['interface']['tip_allowance']
        tip = self.local('thumb_ip_tip', 'thumb_ip')
        grip = self.local('thumb_ip_grip', 'thumb_ip')
        self.assertAlmostEqual(tip.BoundingBox().ymax, end, places=4)
        self.assertLessEqual(grip.BoundingBox().ymax, end + 1e-4)
        self.assertTrue(grip.isInside((9.2, 18.9, 1.5)))
        self.assertTrue(grip.isInside((0, 20, -6)))
        # The approach changes height along the nose as the thumb crosses
        # the hand. A corner-only grip fails these central checks.
        for z in (-4.8, 0., 2.1):
            self.assertTrue(grip.isInside((0, end - .35, z)))
            self.assertFalse(tip.isInside((0, end - .35, z)))
        self.assertTrue(tip.isInside((0, end - 4, 6)))
        self.assertAlmostEqual(tip.distance(grip), 0., places=5)
        distal = [p for p in self.parts.values() if p.link == 'thumb_ip']
        for p, q in combinations(distal, 2):
            self.assertAlmostEqual(_common(p.shape, q.shape), 0., places=5,
                                   msg=f'{p.name} / {q.name}')
        for x, y in self.parts['thumb_ip_tip'].meta['grip_holes_xy_mm']:
            self.assertFalse(tip.isInside((x, y, 0)))
            self.assertTrue(grip.isInside((x, y, 0)))

    def test_transverse_clamps(self):
        tip = self.local('thumb_ip_tip', 'thumb_ip')
        arm = self.local('thumb_ip_arm', 'thumb_ip')
        grip = self.local('thumb_ip_grip', 'thumb_ip')
        for z in (-2.25, 2.25):
            bore = _axial(-7.25, 6.35, 1.15, 15., z)
            tap = _axial(6.35, 8.85, 1.0, 15., z)
            head_path = _axial(-47.25, -7.25, 1.90, 15., z)
            self.assertAlmostEqual(_common(bore, tip), 0., places=5)
            self.assertAlmostEqual(_common(tap, arm), 0., places=5)
            self.assertAlmostEqual(_common(head_path, grip), 0., places=5)

    def test_four_independent_outputs(self):
        neutral = frames()
        for j in self.chain:
            test = {j.name: 5.}
            after = frames(test)
            # The moving arm rotates about the seated motor. Its stator and
            # every point of its parent remain fixed under this input alone.
            np.testing.assert_allclose(after[j.parent], neutral[j.parent], atol=1e-9)
            np.testing.assert_allclose(drive_frame(j.name, test), drive_frame(j.name), atol=1e-9)
            part = self.parts[j.name + ('_arm' if j.name == 'thumb_ip' else '_yoke')]
            self.assertGreater((part.posed(test).shape.Center() - part.shape.Center()).Length, .2)
            self.assertGreater(np.linalg.norm(tips(test)['thumb'] - tips()['thumb']), 1.)

    def test_named_poses_and_pinch(self):
        for name in POSES:
            motion = delta(name)
            posed = {p.name: place(p.shape, motion[p.link]) for p in self.parts.values()
                     if p.process != 'buy'}
            for j in self.chain:
                yoke = posed[j.name + ('_arm' if j.name == 'thumb_ip' else '_yoke')]
                motor = place(self.stators[j.name].shape, motion[j.parent])
                self.assertAlmostEqual(_common(yoke, motor), 0., places=5, msg=name)
                self.assertGreaterEqual(yoke.distance(motor), .4)
            index = place(self.index.shape, motion[self.index.link])
            for component in ('thumb_ip_grip', 'thumb_ip_tip'):
                self.assertAlmostEqual(_common(posed[component], index), 0., places=5, msg=name)
            if name == 'pinch':
                # The first approach is on the oblique elastomer cheek.
                gap = posed['thumb_ip_grip'].distance(index)
                self.assertLess(gap, posed['thumb_ip_tip'].distance(index))
                self.assertLess(gap, 5.0)
