"""Unit tests for standalone adopted-Plate 4-wire guide check (guide110).

Run from HAND20 root under ops/cap/one_thread.py:
    python -m unittest -v verification.wire_guide.test_adopted_plate
"""
from __future__ import annotations

import unittest

from slim import mechanical
from . import adopted_plate_check as apc


class AdoptedPlateGuideTest(unittest.TestCase):
    def test_plate_thumb_ip_shell_is_tpu95a_clearance_body(self):
        parts = {p.name: p for p in mechanical.build_section("thumb")}
        self.assertIn("plate_thumb_ip_shell", parts)
        self.assertIn("TPU", parts["plate_thumb_ip_shell"].material.upper())

    def test_continuous_50um_sleeve_has_thinner_profile_than_lap_sleeve(self):
        self.assertAlmostEqual(apc.sg.SPEC_SEAMLESS_005.total_x_mm, 0.77, places=3)
        self.assertAlmostEqual(apc.env.SPEC_TUBE_LAP.total_x_mm, 0.87, places=3)


if __name__ == "__main__":
    unittest.main()
