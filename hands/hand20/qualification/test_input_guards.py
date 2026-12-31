"""Synthetic negative controls for disconnected qualification input guards."""
import io
import math
import json
import unittest
from dataclasses import replace
from pathlib import Path
from unittest.mock import patch
from qualification import oem
from qualification.slim import lead_budget
from qualification.play import calculator as play


def row(stage, tid, value, *, mode="tilt_y", res=.001, mpe=.001):
    return play.Row(stage, mode, tid, 0., 50., .01, res, mpe, value, 0., 0., 0.)


class InputGuardTests(unittest.TestCase):
    def test_rear_envelope_and_nonfinite(self):
        r = lead_budget.judge(12., .1, .6, .08)
        self.assertEqual(r['verdict'], 'fails')
        self.assertEqual(r['ear_to_rear'], 11.9)
        self.assertEqual(r['lead_above_seat'], 11.4)
        self.assertEqual(r['envelope_above_seat'], 11.9)
        for args in [(12., 1.7, math.inf, .08), (12., math.nan, .7, .08),
                     (12., 1.7, .7, math.inf), (12., 1.7, .7, math.nan),
                     (12., 1.7, 12.1, .08), (12., 12.1, .6, .08)]:
            with self.subTest(args=args), self.assertRaises(ValueError):
                lead_budget.judge(*args)
        self.assertEqual(lead_budget.judge(12., 1.7, .50), lead_budget.judge(12.1, 1.8, .6))
        self.assertEqual([lead_budget.judge(12., 1.7, gap)['verdict']
                          for gap in (.50, .42, .40, .30)],
                         ['fits', 'unresolved', 'unresolved', 'fails'])

    def test_thread_design_only_axial_bands_and_old_log(self):
        for value in [None, 0., 2., 2.2, 2.4]:
            r = oem.judge('output_thread_depth', value)
            self.assertEqual(r['result'], 'hold')
            self.assertIsNone(r['limits'])
            self.assertEqual(r['engagement_cap_mm'], 2.2)
        self.assertEqual(oem.judge('front_section', 4.965, .01)['result'], 'ok')
        self.assertEqual(oem.judge('front_section', 5.01, .005)['result'], 'mismatch')
        self.assertEqual(oem.judge('shoulder_to_rear_seam', 14.81, .1)['result'], 'unresolved')
        self.assertEqual(oem.judge('shoulder_to_rear_seam', 14.80, .09)['result'], 'ok')
        blank_old = 'part_or_interface,quantity,unit,reading_1,reading_2,reading_3,absolute_bound\n'
        with patch('builtins.open', return_value=io.StringIO(blank_old)):
            rows = oem.log('synthetic.csv')
        self.assertTrue({(r['feature'], r['result']) for r in rows} >= {
            ('front_section', 'unread'), ('shoulder_to_rear_seam', 'unread'), ('output_thread_depth', 'hold')})
        q = Path(oem.__file__).parent
        actual = oem.profile(json.loads((q/'profile.json').read_text()))
        saved = json.loads((q/'exports'/'compatibility.json').read_text())
        self.assertTrue(all(saved[k] == v for k, v in actual.items()))

    def test_metrology_duplicate_and_nonfinite_rejected(self):
        d = row('rigid_dummy',1,0); s = row('j1506',1,.005)
        for bad in ([d]*5 + [s]*5, [replace(d, out_pos_mm=math.nan)],
                    [replace(d, trial_id=-1)], [replace(d, ind_mpe_mm=math.inf)]):
            with self.assertRaises(ValueError):
                play.analyze_rows(bad)
        with self.assertRaises(ValueError):
            play.analyze_rows([], screen_high_deg=math.inf)

    def test_tilt_requires_the_corresponding_dummy_plane(self):
        dummy = [row('rigid_dummy', i, 0.) for i in range(1, 6)]
        sample = [row('j1506', i, .005) for i in range(1, 6)]
        rotated = [replace(r, plane_deg=90.) for r in sample]
        with self.assertRaisesRegex(ValueError, "plane_deg"):
            play.analyze_rows(dummy + rotated)
        with self.assertRaisesRegex(ValueError, "plane_deg"):
            play.analyze_tilt_mode("tilt_y", [replace(dummy[0], plane_deg=90.), *dummy[1:]], sample)
        z_rows = [replace(r, mode="tilt_z", plane_deg=90.) for r in dummy + sample]
        with self.assertRaisesRegex(ValueError, "plane_deg"):
            play.analyze_rows([replace(z_rows[0], plane_deg=0.), *z_rows[1:]])
        modes = play.analyze_rows(dummy + sample + z_rows)["modes"]
        for mode in ("tilt_y", "tilt_z"):
            self.assertEqual(modes[mode]["verdict"], "within_screen")

    def test_metrology_requires_five_valid_trials_and_resolution(self):
        dummy = [row('rigid_dummy', i, 0.) for i in range(1,6)]
        sample = [row('j1506', i, .005) for i in range(1,6)]
        self.assertEqual(play.analyze_rows(dummy[:4]+sample)['modes']['tilt_y']['verdict'],
                         'inconclusive_unqualified_setup')
        self.assertEqual(play.analyze_rows(dummy+sample)['modes']['tilt_y']['verdict'], 'within_screen')
        large = [row('j1506', i, .20) for i in range(1,6)]
        self.assertEqual(play.analyze_rows(dummy+large)['modes']['tilt_y']['verdict'], 'exceeds_screen')
        noisy = [row('rigid_dummy', i, value, res=.01, mpe=.02)
                 for i, value in enumerate((0., .05, -.05, .06, -.06), 1)]
        r = play.analyze_rows(noisy+large)['modes']['tilt_y']
        self.assertFalse(r['dummy_qualified'])
        self.assertEqual(r['verdict'], 'inconclusive')


if __name__ == '__main__':
    unittest.main()
