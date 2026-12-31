"""Plate cover contract, printability and fit rules. Interference: gloves/mechanical/check.py."""
from __future__ import annotations

import sys
from pathlib import Path

import cadquery as cq
import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
pytest.importorskip("handcad.fingers")

from handcad import mechanical, palm  # noqa: E402
from handcad.core import place  # noqa: E402
from handcad.mechanical_palm import HOOK_Y  # noqa: E402
from handcad.mechanical_shell import SHELL_X, WALL, seat_size  # noqa: E402
from handcad.skeleton import DIGITS, LINKS, drive_frame, lengths  # noqa: E402

BED = 260.


@pytest.fixture(scope="module")
def parts():
    return {p.name: p for p in mechanical.build()}


def local(part, joint):
    return place(part.shape, np.linalg.inv(drive_frame(joint))).BoundingBox()


def test_contract(parts):
    for p in parts.values():
        assert p.group == "mechanical" and p.link in LINKS and p.name.startswith("plate_")
    assert len({p.name for p in parts.values()}) == len(parts)


def test_every_part_is_one_valid_solid(parts):
    for p in parts.values():
        assert p.shape.isValid(), p.name
        assert len(p.shape.Solids()) == 1 and p.shape.Volume() > 1., p.name


def test_prints_fit_the_bed(parts):
    for p in parts.values():
        if p.process == "print":
            b = p.shape.BoundingBox()
            assert max(b.xlen, b.ylen, b.zlen) < BED, p.name


def test_each_link_is_retained(parts):
    """No floating plates: every rigid shell has its own screw or the tip post."""
    for digit in DIGITS:
        last = f"{digit}_{'ip' if digit == 'thumb' else 'dip'}"
        assert parts[f"plate_{last}_nail"].meta["retention"]
        for p in parts.values():
            if p.name.endswith("_back"):
                stem = p.name[:-5]
                assert {f"{stem}_clamp", f"{stem}_screw", f"{stem}_insert"} <= set(parts)


def test_screws_enter_their_inserts(parts):
    for name, p in parts.items():
        if name.endswith("_screw") and "shield" not in name:
            a, b = p.shape.BoundingBox(), parts[name[:-6] + "_insert"].shape.BoundingBox()
            assert p.shape.distance(parts[name[:-6] + "_insert"].shape) < .02
            assert np.allclose(np.array(a.center.toTuple()), np.array(b.center.toTuple()), atol=4.)
    towers = [p for n, p in parts.items() if n.startswith("plate_shield_screw")]
    assert len(towers) == len(palm.SHIELD_XY)


def test_palm_panel_is_fixed_and_leaves_the_thumb_free(parts):
    panel, grip = parts["plate_palm"].shape, parts["plate_palm_grip"].shape
    for x, y in palm.CUFF_XY:       # both wrist screws pass, with material round them
        probe = cq.Solid.makeCylinder(2.6, .8, (x, y, -16.4)).cut(cq.Solid.makeCylinder(1.35, 2., (x, y, -17.)))
        assert probe.intersect(panel).Volume() > .75 * probe.Volume()
    hook = panel.intersect(cq.Solid.makeBox(8., 8., 4., (-4., 34., 3.9)))
    assert hook.BoundingBox().ymax > HOOK_Y + .6
    assert panel.BoundingBox().zmin > -18.7
    # The swept thumb yokes stay outside this circle round the opposition axis.
    base = drive_frame("thumb_opposition")[:3, 3]
    zone = cq.Solid.makeCylinder(12., 14., (*base[:2], -19.))
    assert panel.intersect(zone).Volume() < 1.
    assert len(grip.Solids()) == 1


def test_no_shell_spans_a_joint(parts):
    """Every part names one link, and each moving link has its own set."""
    for digit in ("index", "middle", "ring", "little"):
        for joint in ("spread", "mcp", "pip"):
            assert parts[f"plate_{digit}_{joint}_back"].link == f"{digit}_{joint}"
    assert parts["plate_thumb_cmc_back"].link == "thumb_cmc"
    assert parts["plate_thumb_mcp_back"].link == "thumb_mcp"


def test_sleeve_is_narrower_than_the_drive_stack(parts):
    for digit in ("index", "middle", "ring", "little"):
        for joint in ("mcp", "pip"):
            b = local(parts[f"plate_{digit}_{joint}_back"], f"{digit}_{joint}")
            assert b.xmin >= SHELL_X[0] - .02 and b.xmax <= SHELL_X[1] + .02
            assert b.xmax - b.xmin < 20.1


def test_tip_reaches_the_skin_landmark(parts):
    for digit in DIGITS:
        joint = f"{digit}_{'ip' if digit == 'thumb' else 'dip'}"
        b = local(parts[f"plate_{joint}_cup"], joint)
        assert lengths(digit)[2] - .35 < b.ymax < lengths(digit)[2] + .05


def test_parameters_follow_the_released_seat():
    flat, diagonal, (x0, x1) = seat_size()
    assert 8. < flat < 10. and flat < diagonal < 12.5 and x1 - x0 < 3.
    assert WALL >= 1.2
