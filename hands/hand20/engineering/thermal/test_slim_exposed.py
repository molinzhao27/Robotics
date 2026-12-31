"""Regression checks against the supplied R120 L8 neutral exports."""
import copy
import unittest
from unittest import mock

import slim_case as sc
import slim_exposed as se
import slim_inputs as si

AN, DATA = sc.load_anchors()


class NeutralInputs(unittest.TestCase):
    def test_five_production_manifests(self):
        self.assertEqual({k: v["manifest_sha256"] for k, v in AN["exports"].items()}, {
            "bare": "39f877d91d82c3597da06eaa818b31114043b6e7f816878cc392f2ac2c1dd816",
            "working": "270d2c5e621987aa3de8211b20be5b6f5e727e3a252e9521e6b09a69179d7f2d",
            "plate": "a74cb659f049cb3285a0efa7daf14679226228214810ba281d7ce270e9391e3f",
            "seam": "5764b42d90663499aa945730948106debdc1fed57953d6c5fdb35f002ebd8721",
            "pearl": "2025830634c431e896c9bf82e61acad69110bdc5d163355ba6602c12b028178e",
        })
        self.assertEqual(AN["exports"]["working"]["proof_sha256"],
                         "0f2dccdf0235c0aad7e6f32da9d79d78d365fe7e12c9536486e8187547361afb")
        self.assertEqual(se.RESULTS.read_text(encoding="utf8"), se.report(AN))

    def test_production_identity_and_wires(self):
        self.assertEqual(len(AN["production_sources"]), 41)
        self.assertEqual(se.digest(AN["production_sources"]),
                         "91e875ec94aee1024a30e0ce7b9d16ce7c6377da5a61e9a2f185c7c9fb9d2ab3")
        self.assertEqual(AN["production_sources"][si.PROFILE],
                         "065c7ac18f44363fc9144e2e4ec0b74dd28e2f8f62b390d5ad4f671f95edc6c5")
        self.assertEqual(AN["skeleton_digest"], "f73037e5c20567623caaef7aa307417fd6bacef3d74b0de211ba2c0d6f29072e")
        self.assertEqual(AN["wiring_stamp"], "0ba8aacb2a20a409")
        self.assertEqual(AN["wire_total_mm"], 4184.52)
        self.assertEqual(len(AN["wire_mm"]), 25)
        self.assertAlmostEqual(4 * sum(AN["wire_mm"].values()), AN["wire_total_mm"], delta=0.05)

    def test_changed_source_mesh_record_or_span_rejected(self):
        for key in ("wiring_stamp", "skeleton_digest", "drive_parent_link", "wire_mm", "exports", "covers"):
            with self.subTest(key=key), self.assertRaises(ValueError):
                se.load_anchors({**AN, key: None})
        table, extra, wire = se.sources()
        for record in (table, extra):
            for name in record:
                with self.subTest(name=name), mock.patch.dict(record, {name: "0" * 64}), \
                        mock.patch.object(se, "sources", return_value=(table, extra, wire)), \
                        self.assertRaises(ValueError):
                    se.load_anchors(AN)

    def test_mass_budget(self):
        dense, pickup = AN["dense_g"], DATA["pickup"]
        self.assertAlmostEqual(dense["bare"], 843.309, delta=0.001)
        self.assertAlmostEqual(dense["bare"], sum(sum(v.values()) for v in AN["mass_g"].values()), delta=0.001)
        self.assertAlmostEqual(dense["working"] - dense["bare"], AN["covers"]["working"]["mass_g"], delta=0.0001)
        delta = pickup["steel_mm3"] * (pickup["ledger_steel_g_cm3"] - pickup["simulation_steel_g_cm3"]) / 1000
        self.assertAlmostEqual(dense["working"] - pickup["working_g"], delta, delta=0.0001)
        self.assertEqual(AN["plate_detail"]["tpu_g_cm3"], 1.20)
        self.assertGreater(AN["plate_detail"]["screw_delta_g"], 0)
        lo, hi = AN["covers"]["plate"]["mass_g_range"]
        self.assertTrue(lo < dense["plate"] - dense["bare"] < hi)

    def test_audited_areas_and_wall_conversion(self):
        for name in ("seam", "pearl"):
            skin = AN["covers"][name]
            self.assertAlmostEqual(skin["wall_mm"], skin["shell_mm3"] / skin["area_mm2"], places=6)
            self.assertAlmostEqual(skin["mass_g"], sum(skin["mass_g_range"]) / 2)
            for perimeter in sc.U["perimeter_mm"][:3]:
                p = {**sc.nominal(), "perimeter_mm": perimeter}
                net = sc.Hand(p, name, (AN, DATA))
                self.assertAlmostEqual(sum(r[1] for r in net.sinks) / p["f_open"] * 1e6, skin["area_mm2"])
                self.assertTrue(all(net.names[i].startswith("s:") for i, *_ in net.sinks))
            bad = copy.deepcopy(AN)
            bad["covers"][name]["area_mm2"] = 0
            with self.assertRaises(ValueError):
                sc.Hand(sc.nominal(), name, (bad, DATA))

    def test_stators_follow_exported_parents(self):
        parents = AN["drive_parent_link"]
        self.assertEqual((len(parents), list(parents.values()).count("palm")), (20, 5))
        for d in sc.DIGITS:
            chain = sc.joint_names(d)
            self.assertEqual([parents[k] for k in chain], ["palm", *chain[:-1]])
        bad = copy.deepcopy(AN)
        bad["drive_parent_link"]["thumb_ip"] = "palm"
        with self.assertRaises(ValueError):
            sc.Hand(sc.nominal(), "working", (bad, DATA))


if __name__ == "__main__":
    unittest.main()
