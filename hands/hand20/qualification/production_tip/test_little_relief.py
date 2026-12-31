"""Additive unit tests for `qualification/production_tip/little_relief.py` (R_little_A2 tooling)."""
from __future__ import annotations

from pathlib import Path
import sys

_THIS_DIR = Path(__file__).resolve().parent
if str(_THIS_DIR) not in sys.path:
    sys.path.insert(0, str(_THIS_DIR))

import little_relief as lr  # noqa: E402


def test_part_labels_separate_right_and_left():
    r = lr.a2_part_names("right")
    l = lr.a2_part_names("left")
    assert r["mold_neg"] == "prod_c_R_little_A2_mold_neg"
    assert l["mold_neg"] == "prod_c_L_little_A2_mold_neg"
    assert set(r.values()).isdisjoint(set(l.values()))
    assert lr.A2_RELIEF_SPEC["relief_radius_mm"] == 9.65
    assert lr.A2_RELIEF_SPEC["runner_z_mm"] == -12.2
    assert lr.A2_RELIEF_SPEC["gate_y_mm"] == 12.8


def test_a2_crescent_cutter_bounds_respect_bead_and_dorsal_nail():
    cutter = lr.make_a2_crescent_cutter()
    bb = cutter.BoundingBox()
    assert bb.xmin <= -11.9 and bb.xmax <= -3.49
    assert bb.ymax <= 9.66  # well proximal of BEAD Y=12.85..13.65 and dorsal nail Y>=12.0
    assert bb.zmax <= 6.21
    assert cutter.Volume() > 500.0


def test_invalid_hand_label_rejected():
    import pytest
    with pytest.raises(ValueError):
        lr.a2_part_names("stock")
