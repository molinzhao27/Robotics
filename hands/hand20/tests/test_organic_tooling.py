"""The printable proof tools close, register and leave the true wall."""
import pytest

from handcad import organic_tooling as tooling
from slim import organic as pearl


def test_fingertip_tool():
    tool = tooling.fingertip(pearl.hand())
    r = tooling.check(tool)
    assert r.pop("valid")
    assert .9 < r.pop("cast_ml") < 1.5
    assert all(v < 1e-3 for v in r.values()), r
    for q in tool.values():
        b = q.BoundingBox()
        assert max(b.xlen, b.ylen, b.zlen) < 60


def test_former_fits_the_printer():
    body = tooling.former(pearl.hand())
    b = body.BoundingBox()
    assert body.isValid() and len(body.Solids()) == 1
    assert max(b.xlen, b.ylen, b.zlen) < 250
