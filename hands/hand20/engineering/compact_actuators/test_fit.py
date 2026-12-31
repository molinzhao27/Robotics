import json
import unittest

import fit


class Fit(unittest.TestCase):
    def test_baseline_matches_loads_study(self):
        # engineering/loads/README.md, straight finger ceilings
        for digit, n in (('index', 3.26), ('middle', 2.99), ('ring', 3.29), ('little', 4.31)):
            self.assertAlmostEqual(fit.ceiling(digit, 'J1506 everywhere', 'straight')[0], n, delta=.03)
        # hook and fist, where the limiting joint changes
        for digit, pose, n in (('index', 'hook', 8.74), ('middle', 'hook', 8.14), ('ring', 'hook', 8.88),
                               ('index', 'fist', 9.28), ('middle', 'fist', 8.74), ('ring', 'fist', 8.88)):
            self.assertAlmostEqual(fit.ceiling(digit, 'J1506 everywhere', pose)[0], n, delta=.12)

    def test_k1406_drawing_closes(self):
        k = fit.ACT['K1406']
        self.assertAlmostEqual(k['behind'], k['axis_offset'] + k['depth'] / 2, places=2)
        self.assertAlmostEqual(k['behind'] + k['head'], 28.44, places=2)
        self.assertAlmostEqual(k['width'], .7 + k['width_body'] + 1.5, places=2)

    def test_joy_drawings_close(self):
        self.assertAlmostEqual(3.55 + 24.60, fit.ACT['JRM-C1524.6']['behind'], places=2)
        self.assertAlmostEqual(3.55 + 24.60 + 6.90, fit.ACT['JRM-C1524.6']['series_pitch'], places=2)
        self.assertAlmostEqual(6.30 + 24.60 + 6.90 + 2.50, 40.30, places=2)
        self.assertAlmostEqual(33.8 - 30.3, fit.ACT['JRM-C1726.3']['head'], places=2)

    def test_no_drive_fits_the_middle_bone(self):
        for n in ('K1406', 'JRM-C1524.6', 'JRM-C1726.3', 'JRM-C2032', 'XJ10'):
            for d in fit.FINGERS:
                self.assertLess(fit.margin(n, d, 'middle'), 0)

    def test_segment_gap(self):
        self.assertAlmostEqual(fit._seg_gap((0, 0), (1, 0), (0, 2), (1, 2)), 2)
        self.assertAlmostEqual(fit._seg_gap((0, 0), (1, 0), (4, 4), (4, 5)), 5)

    def test_straight_body_gap_is_pitch_minus_depth(self):
        self.assertAlmostEqual(fit.body_gap('index', 0, 0), 25.241 - 14.2, places=3)

    def test_results_are_current(self):
        self.assertEqual(json.loads((fit.HERE / 'results.json').read_text()),
                         json.loads(json.dumps(fit.report())))


if __name__ == '__main__':
    unittest.main()
