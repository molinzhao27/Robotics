"""Run with python -m unittest engineering.loads.test_statics."""
import csv
import json
import unittest

import numpy as np
from numpy.testing import assert_allclose

from handcad import skeleton as sk
from . import arm_scan, audit, masses, statics as s


class Statics(unittest.TestCase):
    def test_finite_differences(self):
        # Differentiate shared FK and total gravitational work, independently
        # of the distal-subtree sums. Gravity vector is deliberately oblique.
        links, rotors = masses.read()
        g = s.G*np.array([2., -3., 6.])/7
        eps = 2e-6  # radians
        for label in ("rest", "fist", "pinch", "reach"):
            q = s.POSES[label]
            f = sk.frames(q)
            bodies = {k: s.world(f[k], v) for k, v in links.items()}
            for digit, chain in s.CHAINS.items():
                o, a, _, _, h, _, _ = s.chain_data(chain, f, q, bodies, rotors)
                jac = np.cross(a, .001*sk.tips(q)[digit] - o)
                grav = np.cross(a, h) @ g
                for i, joint in enumerate(chain):
                    vals = []
                    for sign in (-1, 1):
                        dq = {**q, joint.name: q[joint.name] + sign*np.degrees(eps)}
                        frame = sk.frames(dq)
                        first = sum(m*(frame[k][:3, :3] @ c + .001*frame[k][:3, 3])
                                    for k, (m, c) in links.items())
                        vals.append(np.r_[sk.tips(dq)[digit]*.001, g @ first])
                    assert_allclose((vals[1]-vals[0])/(2*eps), np.r_[jac[i], grav[i]],
                                    atol=1e-9, rtol=0, err_msg=f"{label} {joint.name}")

    def test_units_and_motor_ownership(self):
        with masses.LEDGER.open() as f:
            rows = list(csv.DictReader(f))
        drives = [r for r in rows if r["group"] == "drive"]
        self.assertEqual(len(drives), 60)
        self.assertAlmostEqual(sum(float(r["mass_g"]) for r in drives), 520)
        for j in sk.joints():
            for role in ("stator", "contacts", "rotor"):
                r, = [r for r in drives if r["name"] == f"drive_{j.name}_{role}"]
                self.assertEqual(r["link"], j.child if role == "rotor" else j.parent)
        # Artificial center masses to isolate the two distal motors. Do not
        # count the MCP's own fixed stator or spread drive about the MCP.
        chain = s.CHAINS["middle"]
        f = sk.frames()
        points = {j.parent: (.026, .001*f[j.child][:3, 3]) for j in chain}
        points[chain[-1].child] = 0., np.zeros(3)
        rotors = {j.child: (0., np.zeros(3)) for j in chain}
        o, a, _, m, h, _, _ = s.chain_data(chain, f, "neutral", points, rotors)
        assert_allclose(m, [.078, .052, .026, 0], atol=1e-14)
        self.assertAlmostEqual(h[1, 1], .026*(2*49.956+27.344)*.001)
        J = np.cross(a, sk.tips()["middle"]*.001 - o)
        assert_allclose(J[:, 2], [0, -.103487, -.053531, -.026187], atol=1e-12)
        self.assertAlmostEqual(J[0, 0], .127487)

    def test_bearing_shift_and_sign(self):
        # 3 N across a 100 mm axial standoff plus a 4 N axial load.
        axis = np.array([[1., 0., 0.]])
        f = np.array([[-4., 3., 0.]])
        m = np.array([[.35, 0., .30]])
        results = s.wrenches(axis, f, m, 0., 0.)
        self.assertEqual(results["axial_N"][0], -4.)
        self.assertEqual(results["radial_N"][0], 3.)
        self.assertAlmostEqual(results["bend_Nm"][0], .30)
        self.assertAlmostEqual(results["flange_bend_Nm"][0], .30 - .00955*3)

    def test_limits(self):
        names = ["a", "b"]
        for sign in (-1, 1):
            for grav in (-.05, .05):
                tau, slope = np.array([.1, grav]), np.array([0., sign*.1])
                cap, joint = s.limit(names, tau, slope, .35)
                self.assertEqual(joint, "b")
                self.assertAlmostEqual(cap, (.35 - sign*grav)/.1)
        self.assertEqual(s.limit(names, np.array([-.4, 0]), np.ones(2), .35), (0., "a"))
        self.assertTrue(np.isinf(s.limit(names, np.zeros(2), np.zeros(2), .35)[0]))

    def test_bending_limit(self):
        # One unloaded axis has no slope. The other first cancels gravity
        # in one plane and then reaches 0.5 Nm with an orthogonal 0.3 Nm.
        b = np.array([[0., .1, 0.], [0., .3, -.1]])
        slope = np.array([[0., 0., 0.], [0., 0., .1]])
        load, joint = s.bending_limit(["a", "b"], b, slope, .50)
        self.assertEqual(joint, "b")
        self.assertAlmostEqual(load, 5.)
        self.assertAlmostEqual(np.linalg.norm((b + load*slope)[1]), .50)
        self.assertEqual(s.bending_limit(["a", "b"], b, slope, .25), (0., "b"))

    def test_straight_middle_load_path(self):
        # Neutral palm up. Compare a 5 N contact increment to a hand
        # calculation without relying on estimated (and changing) mass.
        rows = {(r["joint"], r["case"]): r for table, r in s.evaluate(*masses.read())
                if table == "bearings" and r["pose"] == "neutral" and r["down"] == "palm_up"}
        spread = rows["middle_spread", "imposed"]
        mcp = rows["middle_mcp", "imposed"]
        self.assertAlmostEqual(spread["hold_Nm"], 0.)
        self.assertAlmostEqual(spread["flange_radial_N"], 0.)
        self.assertAlmostEqual(spread["flange_axial_N"]
                               - rows["middle_spread", "gravity"]["flange_axial_N"], 5.)
        self.assertAlmostEqual(mcp["hold_Nm"] - rows["middle_mcp", "gravity"]["hold_Nm"],
                               5.*.103487)
        # Lateral CoM offset can make bending norms slightly non-additive.
        self.assertAlmostEqual(spread["flange_bend_Nm"]
                               - rows["middle_spread", "gravity"]["flange_bend_Nm"],
                               5.*.127487, delta=2e-5)

    def test_equilibrium(self):
        groups = {}
        for table, row in s.evaluate(*masses.read()):
            if table == "forces":
                for k in s.CAPS:
                    self.assertLessEqual(row[f"worst_{k}_N"], row[f"{k}_N"] + 1e-10)
                self.assertLess(row["40pct_N"], row["60pct_N"])
                self.assertLess(row["60pct_N"], row["rated_N"])
                self.assertLess(row["rated_N"], row["instant_N"])
            if table == "bearings" and row["case"] == "rated":
                key = row["pose"], row["down"], row["joint"].split("_")[0]
                groups.setdefault(key, []).append(abs(row["hold_Nm"]))
                self.assertLessEqual(abs(row["gravity_Nm"]), row["worst_gravity_Nm"] + 1e-12)
        self.assertEqual(len(groups), len(s.POSES)*len(s.DOWNS)*len(sk.DIGITS))
        for torques in groups.values():
            self.assertEqual(len(torques), 4)
            self.assertAlmostEqual(max(torques), s.RATED)

    def test_saved_results_match_current_cad(self):
        # The skeleton digest alone cannot see a part-only revision. After any
        # change listed here refresh the export, ledger, simulation and audit.
        saved = json.loads((s.HERE / "audit.json").read_text())
        self.assertEqual(saved["source_sha256"], audit.source_hashes())
        self.assertEqual(saved["masses_sha256"], audit.digest(masses.LEDGER))
        inertials = audit.ROOT / "simulation/results/inertials.json"
        self.assertEqual(saved["inertials_sha256"], audit.digest(inertials))
        info = json.loads(inertials.read_text())["info"]
        self.assertEqual(info["manifest_sha256"], saved["manifest_sha256"])
        self.assertEqual(info["density_guessed_from_process"], [])

    def test_unsymmetric_bending(self):
        # Integrate a linear stress field on an offset two-piece section, then
        # recover its peak from the resulting force and moment alone.
        x, z = np.meshgrid(np.linspace(-.995, .995, 200), np.linspace(-.995, .995, 200))
        cells = np.vstack([np.c_[x.ravel() - 3, z.ravel() - 1], np.c_[x.ravel() + 3, z.ravel() + 1]])
        da = 4 / x.size
        sigma = .7 + cells @ [2., -5.]
        inertia = [np.sum(v)*da for v in (cells[:, 0]**2, cells[:, 1]**2, cells.prod(axis=1))]
        moment = -np.sum(cells[:, 1]*sigma)*da, 0., np.sum(cells[:, 0]*sigma)*da
        peak = arm_scan.bending(cells, moment, sigma.sum()*da, 8., inertia)
        self.assertAlmostEqual(peak, abs(sigma).max(), places=9)

    def test_poses_respect_coupled_guards(self):
        for label, q in s.POSES.items():
            self.assertEqual(sk.coupled_warnings(q), (), msg=f"{label} violates coupled guard")

    def test_scan_agrees_with_rectangular_sections(self):
        with (s.HERE / "sections.csv").open() as f:
            rectangles = list(csv.DictReader(f))
        with (s.HERE / "arm_scan.csv").open() as f:
            rows = {(r["part"], r["case"], float(r["y_mm"])): r for r in csv.DictReader(f)}
        self.assertEqual({r["joint"] for r in rows.values()}, set(sk.JOINTS))
        for r in rectangles:
            self.assertAlmostEqual(float(rows[r["part"], r["case"], 7.]["bending_MPa"]),
                                   float(r["bending_MPa"]), delta=.01)


if __name__ == "__main__":
    unittest.main()
