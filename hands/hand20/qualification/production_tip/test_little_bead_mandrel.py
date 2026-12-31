"""Additive unit tests for `qualification/production_tip/little_bead_mandrel.py`."""
from __future__ import annotations

from pathlib import Path
import sys

_THIS_DIR = Path(__file__).resolve().parent
if str(_THIS_DIR) not in sys.path:
    sys.path.insert(0, str(_THIS_DIR))

import little_bead_mandrel as lbm  # noqa: E402


def test_companion_names_and_groove_depth_budget():
    import little_relief as lr
    r = lbm.companion_part_names("right")
    l = lbm.companion_part_names("left")
    nom_r = lr.a2_part_names("right")
    assert r["mandrel_bead0p35"] == "prod_c_R_little_A2_mandrel_bead0p35"
    assert set(r.values()).isdisjoint(set(l.values()))
    assert set(r.values()).isdisjoint(set(nom_r.values()))
    assert lbm.BEAD_DEPTH_COMPANION_MM == 0.35
    assert lbm.BEAD_DEPTH_COMPANION_MM <= lbm.HARD_GROOVE_DEPTH_MM


def test_fail_closed_variant_and_groove_floor_guards():
    import pytest
    with pytest.raises(ValueError):
        lbm.companion_part_names("stock")
    with pytest.raises(ValueError):
        lbm.build_bead0p35_mandrel_anatomical({}, bead_depth=0.40)
    with pytest.raises(ValueError):
        lbm.build_bead0p35_mandrel_anatomical({}, bead_depth=0.0)
