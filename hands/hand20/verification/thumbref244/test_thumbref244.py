"""Portable regression check for thumbref244 measurements (zero host paths)."""
from __future__ import annotations

import json
import os
import unittest
from pathlib import Path


class TestThumbRef244(unittest.TestCase):
    def test_measurements_complete_and_portable(self):
        out_dir = Path(os.environ.get("THUMBREF244_OUT_DIR", str(Path(__file__).resolve().parent)))
        data = json.loads((out_dir / "proof" / "thumbref244_measurements.json").read_text(encoding="utf-8"))
        self.assertEqual(data["schema"], "hand20.thumbref244.orthogonality.v1")
        w0 = data["wuji_2_3"]["poses"]["zero_q0"]
        h0 = data["hand20_base243"]["poses"]["neutral"]
        hpi = data["hand20_base243"]["poses"]["pinch_index"]
        # Wuji q=0 segments are near-planar (<20 deg), while base hinge axis is near-orthogonal (>85 deg)
        self.assertLess(w0["out_of_palm_plane_deg"]["cmc_to_mcp_abs"], 15.0)
        self.assertGreater(w0["flexion_hinge_vs_index_flex_unoriented_deg"]["thumb_cmc_flex_vs_index_mcp_flex"], 85.0)
        # Opposed Wuji lifts out of plane > 60 deg
        wopp = data["wuji_2_3"]["poses"]["opposed_flex45_abd_m45"]
        self.assertGreater(wopp["out_of_palm_plane_deg"]["cmc_to_mcp_signed"], 60.0)
        # HAND20 base243 pinch_index present and palmar positive
        self.assertGreater(hpi["out_of_palm_plane_deg"]["cmc_to_mcp_signed"], 15.0)
        self.assertGreater(h0["depth_from_finger_base_plane_mm"]["thumb_root_j0_palmar_mm"], 0.0)


if __name__ == "__main__":
    unittest.main()
