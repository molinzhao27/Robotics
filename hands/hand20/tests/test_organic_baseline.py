"""Baseline hand keeps its module contract. Reads live mechanism CAD."""
import pytest

from handcad import organic
from handcad.core import Part


def test_neutral_contract():
    parts = organic.build()
    by_name = {q.name: q for q in parts}
    skin, cuff = by_name["organic_skin"], by_name["organic_cuff"]
    assert len(parts) == 7
    assert all(isinstance(q, Part) and q.group == "organic" for q in parts)
    assert all(q.shape.isValid() and len(q.shape.Solids()) == 1 for q in parts)
    assert skin.shape.intersect(cuff.shape).Volume() < .1


def test_unknown_pose_is_refused():
    with pytest.raises(ValueError):
        organic.build("wave")
