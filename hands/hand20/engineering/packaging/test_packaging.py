"""python -B test_packaging.py   from this folder inside an integrated hand20 tree.

HAND20_ROOT may point at another folder containing handcad/ and config/.
Skips CAD tests when handcad is absent. About 40 s.
"""
import json
import os
import sys
import unittest
from pathlib import Path
from unittest import mock

import numpy as np

import clash
import hand as h

ROOT = Path(os.environ.get("HAND20_ROOT", h.HERE.parents[1])).resolve()
HAVE_CAD = (ROOT / "handcad" / "assembly.py").exists()
if HAVE_CAD:
    sys.path.insert(0, str(ROOT))


@unittest.skipUnless(HAVE_CAD, "handcad not in this tree")
class Current(unittest.TestCase):
    def test_inputs_match_skeleton(self):
        c = json.loads((ROOT / "config/skeleton.json").read_text())
        for f in h.FINGERS:
            self.assertEqual(h.IN["fingers"][f], [c["digits"][f]["mcp"], c["digits"][f]["lengths"]])
        self.assertEqual(h.IN["thumb"], c["digits"]["thumb"])
        self.assertEqual(h.IN["poses"], c["poses"])
        for d, key in (("index", "finger_limits"), ("thumb", "thumb_limits")):
            self.assertEqual(h.limits(d).tolist(), [c[key][s] for s in h.SUFFIX[d]])

    def test_kinematics(self):
        from handcad import skeleton as sk
        for n in h.IN["poses"]:
            tips = sk.tips(n)
            for d in h.DIGITS:
                S, _, tip = h.chain(d, h.pose(n)[d])
                np.testing.assert_allclose(tip, tips[d], atol=1e-9)
                for s, frame in zip(h.SUFFIX[d], S):
                    np.testing.assert_allclose(frame, sk.drive_frame(f"{d}_{s}", n), atol=1e-9)

    def test_boxes_enclose_links(self):
        import envelope_check
        out = envelope_check.main(str(ROOT))
        self.assertGreaterEqual(len(out), 100)
        self.assertEqual({k: v for k, v in out.items() if v > envelope_check.NOISE}, {})

    def test_enclosure_check_sees_a_missing_box(self):
        import envelope_check
        clash.rotor.cache_clear()
        with mock.patch.dict(clash.E, beam_screw=[-5.2, 13.1, 16.9, 4.15]):
            out = envelope_check.main(str(ROOT))
        clash.rotor.cache_clear()
        self.assertGreater(out["index_mcp_arm_screw_1"], 8.0)

    def test_report_is_for_this_cad(self):
        import baseline_check
        parts, *_, digest = baseline_check.load(ROOT)
        saved = json.loads((h.HERE / "baseline.json").read_text())
        self.assertEqual(saved["source_sha256"], digest, "rerun baseline_check.py")
        self.assertEqual(saved["parts"], len(parts))

    def test_report_rejects_changed_source_hash(self):
        import baseline_check
        *_, digest = baseline_check.load(ROOT)
        tampered = json.loads((h.HERE / "baseline.json").read_text())
        tampered["source_sha256"] = "0" * 64
        self.assertNotEqual(tampered["source_sha256"], digest)
        # Also verify load() itself changes digest when a hashed source file changes.
        orig = Path.read_bytes
        with mock.patch.object(Path, "read_bytes", autospec=True,
                               side_effect=lambda p: b"tampered" if p.name == "skeleton.json" else orig(p)):
            *_, mutated_digest = baseline_check.load(ROOT)
        self.assertNotEqual(mutated_digest, digest)

    def test_little_corner_overlap_is_found(self):
        """Known conflict. If CAD or limits fix it, update the README with this test."""
        import baseline_check
        out = baseline_check.run(ROOT, only=["all_fingers_corner"], log=lambda *a, **k: None)
        rows = out["samples"]["all_fingers_corner"]["palm"]["overlaps"]
        self.assertIn(["drive_little_spread_stator", "little_dip_tip"], [r[2:] for r in rows])


if __name__ == "__main__":
    unittest.main(verbosity=2)
