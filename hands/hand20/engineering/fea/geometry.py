"""Root solids under test, drive-local mm. +X output, +Y toward the next joint.

`contract()` starts from slim.architecture.stack.root and only adds what a
machined part needs: a stub of the thickened arm and stated corner radii.
"""
from __future__ import annotations

from dataclasses import asdict, dataclass
from functools import lru_cache
from math import sqrt

import cadquery as cq
import numpy as np

from slim import profile as P
from slim.architecture import stack as S

INNER, STEP = 8.5, 2.65     # contract child inner zone: radius and rear X
END = 18.                   # load face, 9.5 into the arm
BEZEL_X = 9.45              # fixed front shoulder, output projects 0.10


@dataclass(frozen=True)
class Variant:
    name: str
    width: float = 14.
    neck_back: float = S.NECK_BACK
    land_fillet: float = .3
    arm_fillet: float = .5
    end: float = END

    @property
    def thickness(self):
        return S.FRONT - self.neck_back

    def record(self):
        return {**asdict(self), 'neck_thickness': round(self.thickness, 4),
                'neck_to_bezel': round(self.neck_back - BEZEL_X, 4),
                'arm_fillet_to_barrel': round(barrel_gap(self.arm_fillet, self.neck_back), 4)}


# As drawn in s0.2 both inside corners are sharp. Their peak has no limit.
DRAWN = Variant('s0.2 as drawn', land_fillet=0., arm_fillet=0.)
BASE = Variant('s0.2 + R0.3/R0.5')
SOFT = Variant('s0.2 + R0.35/R0.8', land_fillet=.35, arm_fillet=.8)
# Thicker neck inside today's 0.38 least gap to the fixed bezel.
FREE = Variant('neck 1.35 + R0.3/R0.6', neck_back=9.85, arm_fillet=.6)
# Uses 0.08 of that gap. The shallower step also forces a smaller land radius.
THICK = Variant('neck 1.45 + R0.2/R0.6', neck_back=9.75, land_fillet=.2, arm_fillet=.6)
NARROW = Variant('width 13 + R0.3/R0.5', width=13.)


def barrel_gap(r, neck_back=S.NECK_BACK):
    """Least static gap from the arm corner to the fixed barrel edge (8.0, 9.45)."""
    dy, dx = 8. - (INNER - r), BEZEL_X - (neck_back - r)
    if dy > 0 and dx > 0:
        return r - sqrt(dy*dy + dx*dx)
    return min(INNER - 8., neck_back - BEZEL_X)


def _corner(r, x, y):
    """Fillet cross-section filling the inside corner at (x, y), empty toward -X -Y."""
    c = r*(1 - sqrt(.5))
    return (cq.Workplane('XY').moveTo(x, y).lineTo(x - r, y)
            .threePointArc((x - c, y - c), (x, y - r)).close())


def _land_fillet(r, x):
    c, R = r*(1 - sqrt(.5)), S.ROOT_R
    return (cq.Workplane('XY').moveTo(x, R).lineTo(x - r, R)
            .threePointArc((x - c, R + c), (x, R + r)).close()
            .revolve(360, (0, 0), (1, 0)).val())


@lru_cache(maxsize=8)
def contract(v: Variant = BASE) -> cq.Shape:
    h = v.width/2
    if v.land_fillet > v.neck_back - S.ROOT_BACK + 1e-9:
        raise ValueError('Land fillet is taller than its step and would foul the rotor')
    if v.neck_back == S.NECK_BACK:
        body = S.root(INNER + 1., v.width)
    else:       # same construction as stack.root with another neck plane
        body = S.axial(S.ROOT_BACK, S.FRONT, S.ROOT_R).fuse(
            S.axial(v.neck_back, S.FRONT, S.FLANGE_R),
            cq.Solid.makeBox(v.thickness, INNER + 1., v.width, (v.neck_back, 0, -h)))
        body = body.clean().cut(*S.root_tools().Solids())
    add = [cq.Solid.makeBox(S.FRONT - STEP, v.end - INNER, v.width, (STEP, INNER, -h))]
    if v.arm_fillet:
        add.append(_corner(v.arm_fillet, v.neck_back, INNER).extrude(v.width)
                   .translate((0, 0, -h)).val())
    if v.land_fillet:
        add.append(_land_fillet(v.land_fillet, v.neck_back))
    solids = body.fuse(*add).clean().Solids()
    if len(solids) != 1 or not solids[0].isValid():
        raise ValueError(f'{v.name}: expected one valid solid')
    return solids[0]


def seat_frame(joint='middle_spread', target='middle_mcp') -> np.ndarray:
    """Next motor in this drive's frame."""
    return np.linalg.inv(P.drive_frame(joint)) @ P.drive_frame(target)
