"""python -m unittest -v engineering.cmc_retention.test_cmc_retention   (about a minute)"""
import unittest

import numpy as np

from engineering.cmc_retention import check, keeper, model as M
from slim.wiring import rod, routes
from verification.cmc_equilibrium import current


class Retention(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        current.bank()
        cls.cases = M.retention_probes()

    def test_no_phantom_planes(self):
        self.assertFalse([w for w in M.obstacles(25.) if isinstance(w, rod.Wall)])
        self.assertEqual(len([w for w in M.obstacles(25.) if isinstance(w, rod.Can)]), 4)
        self.assertEqual(sum(isinstance(w, rod.Wall) for w in M.obstacles(25., planes=True)), 2)

    def test_assigned_wires_stay_inside_both_motor_planes(self):
        # Measure signed jacket excess at both motors, including clamped nodes.
        # At the row the surface is exactly 10.68 mm behind the frame origin.
        expected = -routes.WIRE_X + M.OD / 2 - M.ZONE
        self.assertAlmostEqual(expected, -.57, places=10)
        assigned = self.cases['assigned']
        np.testing.assert_allclose(assigned['lengths_mm'], current.LENGTHS, rtol=0, atol=1e-9)
        self.assertEqual([r['q'] for r in assigned['rows']], [25., 5., -5.39])
        for row in assigned['rows']:
            self.assertTrue(row['settled'])
            self.assertGreater(row['R'], 5.2)
            self.assertGreater(row['hard_gap'], 0.)
            self.assertGreater(row['wire_gap'], 0.)
            for excess in row['out']:
                self.assertLess(excess + routes.GAP, 0.)  # stricter 10.85 mm plane
                self.assertAlmostEqual(excess, expected, places=9)

    def test_shorter_case_is_only_a_sensitivity_probe(self):
        case = self.cases['short']
        np.testing.assert_allclose(case['lengths_mm'], np.array(current.LENGTHS) - .5, rtol=0, atol=1e-9)
        self.assertTrue(all(r['settled'] for r in case['rows']))
        short = case['rows'][-1]
        self.assertEqual(short['q'], -5.39)
        self.assertLess(short['out'][1], .3)
        self.assertLess(max(short['out']) + routes.GAP, 0.)

    def test_shorter_cut_keeps_its_bend(self):
        rows = self.cases['short_high']['rows']
        self.assertEqual([r['q'] for r in rows], [25., 45., 65.])
        self.assertTrue(all(r['settled'] for r in rows))
        r = rows[-1]
        self.assertGreater(r['R'], 5.36)
        self.assertLess(r['pull'], .1)

    def test_keeper_block_matches_its_solid(self):
        import trimesh
        for b, ease in ((keeper.Bridge(), .12), (check.THIN, .04)):
            s = keeper.solid(b, ease)
            self.assertTrue(s.isValid())
            self.assertEqual(len(s.Solids()), 1)
            p = trimesh.sample.sample_surface(check.mesh(s, .005), 2000, seed=1)[0]
            p = p[p[:, 0] > -b.under - .01]
            d = np.min([keeper.Convex(np.eye(4), n, w, b.rim).gap(p)[0] for n, w in keeper._blocks(b)], 0)
            self.assertLess(np.abs(d).max(), .06)

    def test_keeper_stays_in_the_seat_bore_and_off_the_tails(self):
        from scipy.spatial import cKDTree
        m = check.mesh(keeper.solid(check.THIN, .04), .005)
        self.assertLess(np.hypot(*m.vertices[:, 1:].T).max(), 7.95)
        self.assertGreater(m.bounds[0][0], -11.25)
        for p in (check.tails(routes.route('thumb_mcp'), False), check.tails(routes.route(M.NAME), True)):
            self.assertGreater(check.nearest(m, p) - M.OD / 2, .1)


if __name__ == '__main__':
    unittest.main()
