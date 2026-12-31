"""Plate fingertips as built: cup floor, real nail width, nail seating and the thumb cap.

Measured on the solids, not on their metadata. Geometry only, no print or bond is proven.
"""
from __future__ import annotations

import numpy as np
import pytest
import trimesh

from handcad.core import place
from handcad.export_mesh import _triangles
from slim import mechanical_digits as digits
from slim import thumb
from slim.profile import FINGERS, drive_frame, lengths
from slim.tipshape import finger_tip_form
from verification.fingertips.seat_audit import audit_meshes

FLOOR = 0.50             # least elastomer between nail and hard core, beyond the 0.15 slip


def _mesh(shape, joint=None):
    """The exporter's own mesh: its first tolerance that closes, as in `write_stl`."""
    shape = shape if joint is None else place(shape, np.linalg.inv(drive_frame(joint)))
    for chord, angle in ((0.018, 0.15), (0.005, 0.075)):
        mesh = _triangles(shape.copy(mesh=False), chord, angle)
        if mesh.is_volume:
            break
    return mesh


def _tip(digit):
    joint = f"{digit}_dip"
    return [_mesh(p.shape, joint) for p in digits.tip_parts(joint)]


def _floor(digit, cup, nail):
    core = _mesh(finger_tip_form(lengths(digit)[2], inset=0.0, stations=18))
    return audit_meshes(digit, cup, nail, core, grid_step=0.25)


def _span(mesh, y):
    x = mesh.section((0, 1, 0), (0, y, 0)).vertices[:, 0]
    return float(x.min()), float(x.max())


@pytest.mark.parametrize("digit", FINGERS)
def test_finger_nail_is_broad_and_seated(digit):
    cup, nail = _tip(digit)
    assert cup.is_watertight and nail.is_watertight

    audit = _floor(digit, cup, nail)
    assert audit["classification"] == "CONTINUOUS_SEAT"
    assert audit["floor_wall_3d_all_mm"]["min"] >= FLOOR

    _, y0, reveal, *_ = digits._NAIL_SPEC[digit]
    y = 0.5 * (y0 + lengths(digit)[2] - reveal)
    (n0, n1), (c0, c1) = _span(nail, y), _span(cup, y)
    assert 0.795 <= (n1 - n0) / (c1 - c0) <= 0.83
    assert abs((n0 + n1) - (c0 + c1)) / 2 <= 0.30          # the core is off centre, the nail follows it a little

    inside = nail.vertices[cup.contains(nail.vertices)]
    if len(inside):
        assert trimesh.proximity.closest_point(cup, inside)[1].max() <= 0.03


def test_floor_check_rejects_the_earlier_thin_seat(monkeypatch):
    monkeypatch.setattr(digits, "SEAT_FLOOR_MIN_MM", 0.355)
    assert _floor("little", *_tip("little"))["floor_wall_3d_all_mm"]["min"] < 0.40


def test_thumb_cap_is_centred_and_keeps_its_screws_dry():
    cap, nail = (_mesh(p.shape, "thumb_ip") for p in digits._thumb_ip_parts())
    hard = {p.name: _mesh(p.shape, "thumb_ip") for p in thumb.terminal()}
    y = 19.31
    n0, n1 = _span(nail, y)
    spans = [_span(cap, y), _span(hard["thumb_ip_pad"], y)]
    a, b = min(s[0] for s in spans), max(s[1] for s in spans)
    assert n1 - n0 >= 12.70
    assert 0.78 <= (n1 - n0) / (b - a) <= 0.84
    assert abs((n0 + n1) - (a + b)) / 2 <= 0.10

    for k in (1, 2):
        gap = trimesh.proximity.closest_point(cap, hard[f"thumb_ip_tip_screw_{k}"].vertices)[1].min()
        assert gap >= 0.23, f"screw {k} is {gap:.3f} from the cap"
