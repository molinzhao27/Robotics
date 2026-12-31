"""Checks of the arithmetic, not of the hand. No measurement is involved.

    python3 -B -m unittest test_model -v
"""
import math
import unittest
from unittest import mock

import model as m


class Fixed(m.Net):
    """Constant conductances to ambient, so results have closed forms."""

    def __init__(self, n, R, C, ambient=25.0, watts=0.0):
        super().__init__()
        for i in range(n):
            self.node(f"n{i}", C)
        self.R, self.Ta, self.watts = R, ambient, watts

    def matrix(self, T, p):
        n = len(T)
        M = [[(1 / self.R if i == j else 0.0) for j in range(n)] for i in range(n)]
        return M, [self.Ta / self.R + self.watts for _ in range(n)]


class Analytic(unittest.TestCase):
    def test_exponential_rise_matches_the_electrical_study(self):
        # electronics/heat.csv: 1 W, 30 K/W, 12 J/K, 600 s -> 24.334 K
        net = Fixed(1, 30, 12, watts=1.0)
        *_, (t, T, _) = m.transient(net, m.nominal(), [(600, m.OFF)], dt_max=2, growth=0.01)
        self.assertAlmostEqual(t, 600)
        self.assertAlmostEqual(30 * (1 - math.exp(-600 / 360)), 24.334, places=3)
        self.assertAlmostEqual(T[0] - 25, 24.334, delta=0.2)

    def test_copper_resistance_feedback_closed_form(self):
        p = {**m.nominal(), "wire_ohm_per_m": 0, "contact_ohm": 0, "tap_ohm": 0, "P_idle_W": 0}
        R, torque = 20.0, 0.2
        net = Fixed(5, R, 1, ambient=p["ambient_C"])
        net.w = net.c = [0, 1, 2, 3]
        net.palm = 4
        T = m.steady(net, p, {"torque": (torque,) * 4})
        P25 = m.copper(p, torque, 25)
        a = m.F["copper_alpha_per_K"]
        exact = R * P25 * (1 + a * (p["ambient_C"] - 25)) / (1 - a * R * P25)
        self.assertAlmostEqual(T[0] - p["ambient_C"], exact, delta=1e-3)

    def test_runaway_is_reported_not_hidden(self):
        net = m.build(m.nominal(), "textile")
        T = m.steady(net, m.nominal(), {"torque": (0.9,) * 4})
        self.assertTrue(all(math.isinf(x) for x in T))

    def test_convection_hand_value(self):
        # Ra about 2.2e4 for 23 mm and 20 K gives Nu about 5.3, h about 6 W/m2K
        self.assertAlmostEqual(m.h_conv(20, 0.023, 35), 6.0, delta=0.3)


class Network(unittest.TestCase):
    def test_steady_heat_in_equals_heat_out(self):
        p = m.nominal()
        for config in m.CONFIGS:
            net = m.build(p, config)
            load = {"torque": m.PROBE_2N}
            T = m.steady(net, p, load)
            heat_in = sum(m.powers(net, p, load, T, "bus"))
            M, b = net.matrix(T, p)
            heat_out = sum(sum(M[i][j] * T[j] for j in range(len(T))) - b[i] for i in range(len(T)))
            self.assertAlmostEqual(heat_in, heat_out, delta=1e-3 * heat_in, msg=config)

    def test_long_transient_reaches_steady(self):
        p = m.nominal()
        net = m.build(p, "textile")
        load = {"loss": (0.5,) * 4}
        *_, (_, T, _) = m.transient(net, p, [(40000, load)], dt_max=60)
        for a, b in zip(T, m.steady(net, p, load)):
            self.assertAlmostEqual(a, b, delta=0.05)

    def test_time_step_is_fine_enough(self):
        p = m.nominal()
        for segments, _ in m.scenarios().values():
            peaks = []
            for kw in ({}, {"dt_min": 0.1, "dt_max": 2.0, "growth": 0.01}):
                net = m.build(p, "textile")
                runs = [m.hot(net, p, T) for _, T, _ in m.transient(net, p, segments, **kw)]
                peaks.append([max(r[i] for r in runs) for i in range(3)])
            for coarse, fine in zip(*peaks):
                self.assertAlmostEqual(coarse, fine, delta=max(0.5, 0.04 * fine))

    def test_blocked_surface_and_foam_run_hotter(self):
        p = m.nominal()
        case = {}
        for config in m.CONFIGS:
            net = m.build(p, config)
            case[config] = m.hot(net, p, m.steady(net, p, {"loss": (1,) * 4}))[1]
        self.assertGreater(case["textile_blocked"], case["textile"])
        self.assertGreater(case["textile_foam"], case["textile"])

    def test_one_body_crosscheck(self):
        heat, network, one_body = m.crosscheck()
        self.assertAlmostEqual(heat, 20.0, delta=0.2)
        self.assertLess(abs(one_body - network) / network, 0.2)


class Electrical(unittest.TestCase):
    def test_harness_matches_power_csv(self):
        # electronics/power.csv path_loss_W_per_digit. Its path also has a shared resistance outside the hand.
        paths = {"low_R": (.13, .015, .01, .05), "high_R": (.18, .04, .04, .12)}
        cases = [("low_R", (.2,) * 4, .197), ("high_R", (.2,) * 4, .3859),
                 ("high_R", (.04, .04, .04, .55), .3137), ("high_R", (1.5,) * 4, 21.7062)]
        # power.csv was computed on electronics/design.py LENGTHS_MM, not on the Slim drawn lengths.
        with mock.patch.dict(m.F, segment_length_m=[0.12, 0.08, 0.08, 0.06]):
            for path, amps, expected in cases:
                wire, contact, tap, shared = paths[path]
                p = {**m.nominal(), "wire_ohm_per_m": wire, "contact_ohm": contact, "tap_ohm": tap}
                palm, joint, tether = m.harness(p, list(amps), "bus")
                self.assertAlmostEqual(palm + sum(joint) + tether + shared * sum(amps)**2, expected, delta=6e-4)

    def test_rating_arithmetic(self):
        r = m.rating_rows()
        self.assertAlmostEqual(r["output_W"], 5.498, places=3)
        self.assertEqual((r["motor_rpm_rated"], r["motor_rpm_max"]), (15000, 20000))
        self.assertAlmostEqual(r["dq_line_output_at_rated_speed"], 0.3167, places=4)
        self.assertAlmostEqual(r["dq_rated_out_W"], 8.38, places=2)
        self.assertAlmostEqual(r["dq_Km2_rated"] / r["dq_Km2_stall"], 1, delta=0.1)

    def test_inputs_are_ordered(self):
        for key, (lo, nom, hi, how) in m.U.items():
            self.assertTrue(0 < lo <= nom <= hi, key)
            self.assertIn(how, ("uniform", "log"), key)

    def test_saved_chart_is_current(self):
        self.assertEqual((m.HERE / "diagnostic.svg").read_text(), m.svg())


if __name__ == "__main__":
    unittest.main()
