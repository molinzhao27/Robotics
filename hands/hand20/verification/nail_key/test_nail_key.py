"""Fast controls for the section, bead and verdict code. No finger CAD is built."""
import copy
import unittest

import manifold3d as m3

from verification.nail_key.checks import _bead, _ledge_limit, _pull, judge
from verification.nail_key.study import cut


def bar(x, y, z, at=(0, 0, 0)):
    return m3.Manifold.cube((x, y, z)).translate(at)


GOOD = dict(gates=dict(nominal_gates=dict(floor=True), floor_gate_after_tolerance=True), limit=dict(floor_050=dict(cuticle_mm2=[1.0, 1.0])),
            make=dict(print_on_edge=dict(nail1=[dict(whole_line_in_air_mm2=0.1, bead=0.42)]), mould_pull_rubber_in_the_way_mm=dict(nail_cast_in={"+X": [0.0, None]})))


class TestNailKey(unittest.TestCase):
    def test_sections_keep_natural_axes(self):
        m = bar(1, 2, 3, (10, 20, 30))
        self.assertEqual([round(v) for v in cut(m, "x", 10.5).bounds], [20, 30, 22, 33])
        self.assertEqual([round(v) for v in cut(m, "y", 21).bounds], [10, 30, 11, 33])
        self.assertEqual([round(v) for v in cut(m, "z", 31).bounds], [10, 20, 11, 22])

    def test_bead_sees_a_mid_air_start(self):
        post = bar(2, 3, 2)
        self.assertEqual(_bead(post, 0.42)["whole_line_in_air_mm2"], 0)
        self.assertGreater(_bead(post + bar(2, 1, 2, (2, 2, 0)), 0.42)["whole_line_in_air_mm2"], 2.0)

    def test_pull_sees_an_undercut(self):
        block = bar(4, 4, 4, (-2, 0, 0))
        self.assertEqual(_pull(block)["+X"][0], 0.0)
        self.assertGreater(_pull(block - bar(1, 2, 2, (0.5, 1, 1)))["+X"][0], 0.4)

    def test_ledge_limit_is_not_always_zero(self):
        """A nail in a thick solid block has plenty of room; the same nail in a thin skin has none."""
        nail = bar(4, 8, 1.5, (-2, 11, 3))
        thick, thin = bar(12, 14, 6, (-6, 8, -1.5)), bar(4.5, 14, 6, (-2.25, 8, -1.5))
        reach = lambda o: max(r[1] for r in _ledge_limit(dict(nail0=nail, full=o, outer=o), 0.5, y0=11.2, y1=18.0))
        self.assertGreater(reach(thick), 1.0)
        self.assertLess(reach(thin), 0.05)

    def test_verdict_fails_closed(self):
        self.assertTrue(judge(GOOD)["replaces_adhesive"])
        self.assertFalse(judge({})["replaces_adhesive"])
        for key in GOOD:
            self.assertFalse(judge({k: v for k, v in GOOD.items() if k != key})["replaces_adhesive"], key)
        bad = copy.deepcopy(GOOD)
        bad["limit"]["floor_050"]["cuticle_mm2"] = [0.0, 0.0]
        self.assertFalse(judge(bad)["replaces_adhesive"])


if __name__ == "__main__":
    unittest.main()
