"""Regressions for portable Slim staged-path & 412-part wired clearance checks."""
from __future__ import annotations

import json
import unittest

import cadquery as cq
import numpy as np

from handcad.core import place
from slim import assembly, electronics
from verification.clearance.geometry import bounds, inspect_solid, measure
from verification.clearance.model import Item, channel, design_for, samples
from verification.clearance.pairs import Limits, classify, plan
from verification.clearance.staged_paths import (
    StagedScreener,
    source_manifest,
    verify_electronics_single_transform,
)


def _box(x=0.0, size=2.0):
    return cq.Solid.makeBox(size, size, size, (x, 0.0, 0.0))


class TestStagedPathsAndExclusions(unittest.TestCase):
    def test_source_manifest_is_portable_and_has_profile_and_waypoints_hashes(self):
        m = source_manifest()
        text = json.dumps(m)
        for forbidden in ("/home/", "/mnt/", "/Users/"):
            self.assertNotIn(forbidden, text)
        self.assertIn("slim/architecture/profile.json", m["sha256"])
        self.assertIn("slim/reach/results/waypoints.json", m["sha256"])
        self.assertEqual(len(m["sha256"]["slim/architecture/profile.json"]), 64)
        self.assertEqual(len(m["sha256"]["slim/reach/results/waypoints.json"]), 64)

    def test_intended_contacts_never_exempt_penetrations(self):
        """True intended Slim interfaces pass at nominal gap and MUST fail hard on penetration."""
        design = design_for("slim")
        poses = samples(["neutral"], [], [], 2, design=design)
        paths = {"palm": (), "index_dip": ("index_spread", "index_mcp", "index_pip", "index_dip")}

        def mk(name, link, x, group="palm", material="PETG", meta=None):
            p = design.sk.Part(name, link, _box(x), material, "print", "#343434", group, meta or {})
            return Item(p, 1, *inspect_solid(p.shape), channel(p))

        # 1. Board insulator: nominal touch -> nominal_mate; 0.1 mm overlap -> hard interference
        for x, expected in ((2.0, ("info", "nominal_mate")), (1.9, ("hard", "interference"))):
            items = [mk("palm_frame", "palm", 0.0), mk("palm_board_insulator_1", "palm", x)]
            checks, _ = plan(items, ("mechanism",), poses, {"palm": ()}, Limits(), design=design)
            data = measure(items[0].part.shape, items[1].part.shape, True)
            self.assertEqual(classify(checks[0], items, data, Limits()), expected)

        # 2. Tip pocket: 0.20 mm slide -> tongue_fit; 0.30 mm -> missing_mate; overlap -> hard interference
        for x, expected in ((2.2, ("info", "tongue_fit")), (2.3, ("hard", "missing_mate")),
                            (1.95, ("hard", "interference"))):
            items = [mk("index_dip_link", "index_dip", 0.0, group="finger", meta={"joint": "index_dip"}),
                     mk("index_dip_tip", "index_dip", x, group="finger", meta={"joint": "index_dip"})]
            checks, _ = plan(items, ("mechanism",), poses,
                             {k: () for k in design.sk.LINKS}, Limits(), design=design)
            data = measure(items[0].part.shape, items[1].part.shape, True)
            self.assertEqual(classify(checks[0], items, data, Limits()), expected)

        # 3. Rear splice (drive stator <-> rigid tap): nominal touch -> nominal_mate; overlap -> review interference
        for x, expected in ((2.0, ("info", "nominal_mate")), (1.9, ("review", "interference"))):
            items = [
                mk("drive_index_dip_stator", "index_dip", 0.0, group="drive",
                   material="steel", meta={"joint": "index_dip", "role": "stator"}),
                mk("tap_index_dip", "index_dip", x, group="electronics",
                   material="insulated tap envelope", meta={"joint": "index_dip", "role": "rear tap"}),
            ]
            checks, _ = plan(items, ("mechanism",), poses,
                             {k: () for k in design.sk.LINKS}, Limits(), design=design)
            self.assertEqual(checks[0].interface, "rear_splice")
            self.assertEqual(checks[0].relation, "same_link")
            data = measure(items[0].part.shape, items[1].part.shape, True)
            self.assertEqual(classify(checks[0], items, data, Limits()), expected)

    def test_fcl_exclusion_list_is_strictly_terminals_and_57_electronics_single_transform(self):
        screener = StagedScreener()
        inv = screener.inventory_summary()
        self.assertEqual(inv["total_mechanism_parts"], 412)
        self.assertEqual(inv["deformable_wire_looms"], 25)
        excluded = inv["excluded_from_nonterminal_wire_vs_solid"]["parts"]
        self.assertEqual(len(excluded), 30)
        self.assertTrue(all(n.startswith(("tap_", "interposer_j")) for n in excluded))
        # No structural/drive/cheek/tip/screw part may ever be excluded
        self.assertIn("palm_frame", screener.wire_vs_solid_parts)
        self.assertIn("index_mcp_cheek", screener.wire_vs_solid_parts)
        self.assertIn("drive_index_spread_stator", screener.wire_vs_solid_parts)

        # Single-transform check on all 57 electronics parts in fist
        audit = verify_electronics_single_transform(("fist",))
        self.assertEqual(audit["fist"]["parts"], 57)
        self.assertEqual(audit["fist"]["max_box_diff_mm"], 0.0)
        self.assertEqual(audit["fist"]["max_vol_diff_mm3"], 0.0)

        # Introduced wire-to-hardware clash must produce positive common volume
        palm_frame = next(p for p in assembly.build("mechanism", "fist", "palm") if p.name == "palm_frame")
        loom = next(p for p in electronics.build("fist") if p.name == "loom_thumb_cmc")
        bp, bl = bounds(palm_frame.shape), bounds(loom.shape)
        T = np.eye(4)
        T[:3, 3] = bp.mean(0) - bl.mean(0)
        hit = measure(palm_frame.shape, place(loom.shape, T), True)
        self.assertGreater(hit["common_mm3"] or 0.0, 0.1)


if __name__ == "__main__":
    unittest.main()
