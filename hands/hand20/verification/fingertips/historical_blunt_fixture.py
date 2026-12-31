"""Pinned historical pre-sculpt blunt middle-finger hard-tip fixture (steel24 / f68664c).

Preserves the exact pre-sculpt `slim/links.py` `_tip_form` / `_tip` B-rep geometry from
commit `f68664cb88e242f3ad60367a71e3f48b9fbe9e48` so negative-control regression tests
remain pinned to the authentic prior blunt baseline even as live Slim CAD evolves.
"""
from __future__ import annotations

from math import radians, sin, sqrt, tan
from typing import Any

import cadquery as cq
import numpy as np

from .geometry import DigitGeometry, limit_occt

HISTORICAL_BLUNT_PROVENANCE: dict[str, Any] = {
    "source": "pinned_historical_blunt_steel24",
    "git_commit": "f68664cb88e242f3ad60367a71e3f48b9fbe9e48",
    "origin_file": "hands/hand20/slim/links.py",
    "functions": ("_tip_sizes", "_tip_form", "_tip"),
    "digit": "middle",
    "L3_mm": 26.187,
    "characteristics": "Centered z_apex=0, palmar-bulbous q=(1-t^3)^(1/3), p=6.2 > d=5.6",
}

_ALLOWANCE = 2.0
_TIP_START = 12.30
_TONGUE_Z = 1.30
_TIP_SCREW_X = 3.00
_SLIDE = 0.20
_OUTER = 12.00


def _section(y: float, x0: float, x1: float, z0: float, z1: float, r: float) -> cq.Wire:
    r = min(r, 0.49 * (x1 - x0), 0.49 * (z1 - z0))
    c = r * (1.0 - sqrt(0.5))
    P = lambda x, z: cq.Vector(x, y, z)
    line, arc = cq.Edge.makeLine, cq.Edge.makeThreePointArc
    return cq.Wire.assembleEdges([
        line(P(x0 + r, z0), P(x1 - r, z0)), arc(P(x1 - r, z0), P(x1 - c, z0 + c), P(x1, z0 + r)),
        line(P(x1, z0 + r), P(x1, z1 - r)), arc(P(x1, z1 - r), P(x1 - c, z1 - c), P(x1 - r, z1)),
        line(P(x1 - r, z1), P(x0 + r, z1)), arc(P(x0 + r, z1), P(x0 + c, z1 - c), P(x0, z1 - r)),
        line(P(x0, z1 - r), P(x0, z0 + r)), arc(P(x0, z0 + r), P(x0 + c, z0 + c), P(x0 + r, z0)),
    ])


def _loft(rows: list[tuple[float, float, float, float, float, float]]) -> cq.Shape:
    return cq.Solid.makeLoft([_section(*row) for row in rows], ruled=False)


def _box(x0: float, x1: float, y0: float, y1: float, z0: float, z1: float) -> cq.Shape:
    return cq.Solid.makeBox(x1 - x0, y1 - y0, z1 - z0, (x0, y0, z0))


def build_historical_blunt_middle_tip(length: float = 26.187) -> cq.Shape:
    """Build the authentic pre-sculpt steel24 (f68664c) middle hard tip in local middle_dip mm."""
    limit_occt()
    w, p, d = 6.98, 6.20, 5.60
    end = length - _ALLOWANCE
    tongue_end = end - 3.60

    nose = min(7.5, 0.82 * (end - _TIP_START))
    flat = end - nose
    rows = [
        (float(y), -w, w, -p, d, 3.4)
        for y in np.linspace(_TIP_START, flat, 5)[:-1]
    ]
    for t in np.sin(np.linspace(0.0, 1.0, 10) * 1.47):
        s = (1.0 - t ** 2.6) ** (1.0 / 2.6)
        q = (1.0 - t ** 3.0) ** (1.0 / 3.0)
        rows.append((float(flat + nose * t / sin(1.47)), float(-w * s), float(w * s), float(-p * q), float(d * s), float(3.4 * s)))
    body = _loft(rows)

    h, k = _TONGUE_Z + _SLIDE, tan(radians(46.0))
    pocket = (
        cq.Workplane("YZ", origin=(-4.9 - _SLIDE, 0, 0))
        .polyline([(12.0, -h), (tongue_end + _SLIDE, -h), (tongue_end + _SLIDE + h * k, 0.0), (tongue_end + _SLIDE, h), (12.0, h)])
        .close()
        .extrude(w - 1.5 + 4.9 + 2 * _SLIDE)
        .val()
    )
    x0, x1 = -4.9 - _SLIDE, w - 1.5 + _SLIDE
    top = tongue_end + _SLIDE + h * k
    c_cham = tongue_end - 2.2 + _SLIDE * (sqrt(2.0) - 1.0)
    pocket = pocket.intersect(
        cq.Workplane("XY", origin=(0, 0, -3.0))
        .polyline([(x0, 11.0), (x0, c_cham), (x0 + top - c_cham, top), (x1 - top + c_cham, top), (x1, c_cham), (x1, 11.0)])
        .close()
        .extrude(6.0)
        .val()
    )

    y_scr = max(14.6, (_OUTER + 0.2 + tongue_end) / 2.0)
    seat = _TONGUE_Z + _SLIDE + 1.48
    cuts = [pocket]
    for sign in (-1, 1):
        for r, z0, z1 in ((0.95, 0.0, seat + 0.1), (1.4, seat, 9.0)):
            a = r * sin(radians(44.0))
            b = r * sqrt(1.0 - sin(radians(44.0)) ** 2)
            hole = (
                cq.Workplane("XY", origin=(sign * _TIP_SCREW_X, y_scr, z0))
                .moveTo(-b, a)
                .threePointArc((0, -r), (b, a))
                .lineTo(0, a + b * k)
                .close()
                .extrude(z1 - z0)
                .val()
            )
            cuts.append(hole)

    g0, g1 = _TIP_START + 0.55, _TIP_START + 1.35
    ring = _box(-9, 9, g0, g1, -9, 9).cut(
        _loft([(v, 0.35 - w, w - 0.35, 0.35 - p, d - 0.35, 3.1) for v in (g0 - 0.1, g1 + 0.1)])
    )
    solids = body.cut(*cuts).cut(ring).clean().Solids()
    if len(solids) != 1:
        raise ValueError(f"Expected 1 connected solid for historical blunt tip, got {len(solids)}")
    return solids[0]


def make_historical_blunt_middle_geometry(
    live_middle: DigitGeometry,
    blunt_glove_mesh: Any,
) -> DigitGeometry:
    """Assemble a middle DigitGeometry pairing the pinned steel24 blunt tip & blunt glove
    with the unchanged metal tongue and M1.6 screw keepouts."""
    return DigitGeometry(
        digit="middle",
        joint="middle_dip",
        L3_mm=26.187,
        world_from_local=live_middle.world_from_local.copy(),
        hard_tip=build_historical_blunt_middle_tip(26.187),
        tongue=live_middle.tongue,
        screws=list(live_middle.screws),
        glove_mesh=blunt_glove_mesh,
        provenance=dict(HISTORICAL_BLUNT_PROVENANCE),
    )
