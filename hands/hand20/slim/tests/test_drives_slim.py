"""Slim drive records: counts, Slim frames, motion and purchased datums (mm, g)."""
from itertools import product
import unittest
from unittest.mock import patch

import numpy as np

from handcad import skeleton as baseline
from slim import drives, profile


def _turned(name):
    """A legal angle well away from zero."""
    lo, hi = next(j.limits for j in profile.joints() if j.name == name)
    return hi if abs(hi) >= abs(lo) else lo


class DriveRecords(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.list = drives.build()
        cls.parts = {p.name: p for p in cls.list}
        cls.local = drives.local_shapes()

    def test_counts_links_and_mass(self):
        self.assertEqual((len(self.list), len(self.parts)), (60, 60))
        self.assertEqual(len(profile.JOINTS), 20)
        self.assertEqual(sum(p.process == 'buy' for p in self.list), 20)
        self.assertAlmostEqual(sum(p.meta['mass_g'] for p in self.list), 520.)
        for j in profile.joints():
            unit = {r: self.parts[f'drive_{j.name}_{r}'] for r in drives.MASS}
            self.assertEqual({r: p.link for r, p in unit.items()},
                             {'stator': j.parent, 'rotor': j.child, 'contacts': j.parent})
            self.assertNotEqual(j.parent, j.child)
            self.assertAlmostEqual(sum(p.meta['mass_g'] for p in unit.values()), 26.)
            self.assertEqual(unit['stator'].meta['sku'], 'Mosrac J1506')
            for r in ('rotor', 'contacts'):
                self.assertEqual(unit[r].process, 'reference')
                self.assertEqual(unit[r].meta['included_in'], unit['stator'].name)
        # Mounting hardware belongs to other modules.
        self.assertFalse([n for n in self.parts if any(
            w in n for w in ('screw', 'adapter', 'washer', 'seat', 'root'))])

    def test_every_drive_sits_on_its_slim_frame(self):
        moved = 0
        for j in profile.joints():
            F, old = profile.drive_frame(j.name), baseline.drive_frame(j.name)
            moved += not np.allclose(F, old, atol=1e-6)
            for role, shape in self.local.items():
                part = self.parts[f'drive_{j.name}_{role}']
                self.assertIs(type(part), profile.Part)
                want = F @ (*shape.Center().toTuple(), 1.)
                np.testing.assert_allclose(part.shape.Center().toTuple(), want[:3], atol=1e-6)
        # The finger row moved, so a baseline binding cannot pass this test.
        self.assertGreaterEqual(moved, 12)

    def test_rotor_follows_child_and_stator_stays(self):
        for j in profile.joints():
            q = {j.name: _turned(j.name)}
            D = profile.delta(q)
            for role in drives.MASS:
                part = self.parts[f'drive_{j.name}_{role}']
                before = np.array(part.shape.Center().toTuple())
                after = np.array(part.posed(q).shape.Center().toTuple())
                np.testing.assert_allclose(after, (D[part.link] @ (*before, 1.))[:3], atol=1e-6)
                # The five-hole pattern puts the rotor mass centre off the axis.
                shift = np.linalg.norm(after - before)
                (self.assertGreater if role == 'rotor' else self.assertLess)(
                    shift, 1e-3 if role == 'rotor' else 1e-7, part.name)

    def test_named_poses_carry_all_drives(self):
        for name in profile.POSES:
            D = profile.delta(name)
            for j in profile.joints():
                part = self.parts[f'drive_{j.name}_stator']
                want = D[j.parent] @ (*part.shape.Center().toTuple(), 1.)
                np.testing.assert_allclose(part.posed(name).shape.Center().toTuple(),
                                           want[:3], atol=1e-6, err_msg=f'{name} {part.name}')

    def test_profile_may_move_but_not_resize_the_motor(self):
        interface = profile.CONFIG['interface']
        for key, value in (('motor_length', 18.), ('motor_diameter', 15), ('output_pcd', 10.)):
            with self.subTest(key), patch.dict(interface, {key: value}):
                with self.assertRaisesRegex(ValueError, key):
                    drives.build()

    def test_new_contract_frames_are_read_at_build(self):
        real = profile.drive_frame

        def shifted(name, p='neutral'):
            T = real(name, p).copy()
            T[0, 3] += 5.
            return T
        with patch.object(drives, 'drive_frame', shifted):
            other = {p.name: p for p in drives.build()}
        for name, part in self.parts.items():
            d = other[name].shape.Center() - part.shape.Center()
            np.testing.assert_allclose(d.toTuple(), (5., 0., 0.), atol=1e-6)


class PurchasedDatums(unittest.TestCase):
    """Drawing J01506-00000 V1.0 numbers, typed here on purpose."""

    def setUp(self):
        self.s = drives.local_shapes()

    def test_hard_lengths(self):
        for role, dims, volume in (('stator', (-9.55, 9.45, 16., 16.), 3488.578),
                                   ('rotor', (7.15, 9.55, 13.4, 13.4), 306.551)):
            s, b = self.s[role], self.s[role].BoundingBox()
            np.testing.assert_allclose((b.xmin, b.xmax, b.ylen, b.zlen), dims, atol=1e-6)
            self.assertTrue(s.isValid())
            self.assertEqual(len(s.Solids()), 1)
            self.assertAlmostEqual(s.Volume(), volume, delta=.01)
        self.assertAlmostEqual(drives.FRONT - drives.REAR, 19.10)
        self.assertAlmostEqual(self.s['stator'].distance(self.s['rotor']), .05, places=5)

    def test_hole_patterns_and_blank_station(self):
        ears = list(product((-6.788225, 6.788225), repeat=2))
        outs = [*product((-4.416730, 4.416730), (-2.55, 2.55)), (0., -5.1)]
        for got, want in ((drives.EAR_HOLES, ears), (drives.OUTPUT_HOLES, outs)):
            self.assertEqual(len(got), len(want))
            for hole in want:
                self.assertLess(min(np.linalg.norm(np.subtract(hole, g)) for g in got), 2e-5)
        for y, z in ears:
            self.assertFalse(self.s['stator'].isInside((1.5, y, z)))
            self.assertTrue(self.s['stator'].isInside((1.5, y, z + np.sign(z) * .9)))
        self.assertTrue(self.s['rotor'].isInside((9.4, 0., 5.1)))

    def test_output_holes_have_no_false_floor(self):
        rotor = self.s['rotor']
        for y, z in drives.OUTPUT_HOLES:
            for x in (7.16, 7.25, 7.34, 7.36, 9.54):
                self.assertFalse(rotor.isInside((x, y, z)), (x, y, z))
                self.assertTrue(rotor.isInside((x, y + .81, z)), (x, y, z))
        self.assertAlmostEqual(drives.THREAD_LIMIT_X, 7.35)
        rotor_part = next(p for p in drives.build() if p.meta['role'] == 'rotor')
        self.assertEqual(rotor_part.meta['thread_depth_max_mm'], 2.2)

    def test_contact_rows(self):
        got = sorted(tuple(np.round(s.Center().toTuple(), 5)) for s in self.s['contacts'].Solids())
        np.testing.assert_allclose(got, sorted(product((-9.5,), (-3., -1., 1., 3.), (-5.3, 5.3))))


if __name__ == '__main__':
    unittest.main()
