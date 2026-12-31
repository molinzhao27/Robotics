"""Slim drive interface solids in drive-local mm. Link owners fuse onto these.

One metal root bolts straight to the J1506 rotor. It replaces the baseline
1.5 mm adapter, the 1.6 mm arm and the proud screw head. Nothing here scales
or trims a purchased part.
"""
from __future__ import annotations

from functools import lru_cache
from math import cos, radians, sin, sqrt

import cadquery as cq

from slim.profile import CONFIG

I = CONFIG['interface']
ROOT_BACK, FRONT = I['root_x']
NECK_BACK = I['neck_x'][0]
SEAT_BACK, SEAT_FRONT = I['seat_x']
TAIL_BACK, REAR = I['rear_keepout_x']
ROOT_R, FLANGE_R = I['boss_diameter'] / 2, I['flange_diameter'] / 2
HOLE_R = I['clearance_diameter'] / 2
BORE_R = I['bore_diameter'] / 2
CBORE_R, CBORE_DEPTH = I['counterbore'][0] / 2, I['counterbore'][1]


def _pattern(key):
    r = I[f'{key}_pcd'] / 2
    return tuple((r * cos(radians(a)), r * sin(radians(a))) for a in I[f'{key}_angles'])


EAR_YZ, ROTOR_YZ = _pattern('stator'), _pattern('output')


def axial(x0, x1, r, y=0., z=0.) -> cq.Shape:
    return cq.Solid.makeCylinder(r, x1 - x0, (x0, y, z), (1, 0, 0))


@lru_cache(maxsize=1)
def root_tools() -> cq.Shape:
    """Five counterbored holes, centre relief and the blank-station relief."""
    cuts = [axial(ROOT_BACK - .1, ROOT_BACK + 1., 2.3)]
    # The vendor insert at the empty +Z station may sit proud. Do not clamp on it.
    cuts.append(axial(ROOT_BACK - .1, ROOT_BACK + .2, 1.2, 0., 5.35))
    for y, z in ROTOR_YZ:
        cuts += [axial(ROOT_BACK - .1, FRONT + .1, HOLE_R, y, z),
                 axial(FRONT - CBORE_DEPTH, FRONT + .1, CBORE_R, y, z)]
    return cq.Compound.makeCompound(cuts)


@lru_cache(maxsize=16)
def root(end: float = 0., width: float = 10.) -> cq.Shape:
    """Rotor disc, optionally with a flat neck toward local +Y at `end`.

    Behind X=9.95 only the clamping land touches the drive. The wider flange
    above it leaves 0.87 outside every screw recess and clears the fixed rim. Beyond Y=8.45 a link may thicken inward to X=2.65.
    """
    disc = axial(ROOT_BACK, FRONT, ROOT_R).fuse(axial(NECK_BACK, FRONT, FLANGE_R))
    if end:
        neck = cq.Solid.makeBox(FRONT - NECK_BACK, end, width, (NECK_BACK, 0, -width / 2))
        disc = disc.fuse(neck).clean()
    return disc.cut(*root_tools().Solids()).clean().Solids()[0]


@lru_cache(maxsize=1)
def seat_tools() -> cq.Shape:
    cuts = [axial(-13., SEAT_FRONT + .1, BORE_R)]
    for y, z in EAR_YZ:
        cuts += [axial(-13., SEAT_BACK, 1.5, y, z),
                 axial(SEAT_BACK - .1, SEAT_FRONT + .1, HOLE_R, y, z)]
    return cq.Compound.makeCompound(cuts)


@lru_cache(maxsize=1)
def seat() -> cq.Shape:
    """Metal stator plate behind the ears, 17.8 across flats, R11.2 at the lugs."""
    f = 2 * I['seat_flat']
    plate = (cq.Workplane('YZ', origin=(SEAT_BACK, 0, 0)).rect(f, f)
             .extrude(SEAT_FRONT - SEAT_BACK).val())
    return (plate.intersect(axial(SEAT_BACK - .1, SEAT_FRONT + .1, I['seat_radius']))
            .cut(*seat_tools().Solids()).clean().Solids()[0])


@lru_cache(maxsize=4)
def _screw(length: float, seat_x: float, forward: bool) -> cq.Shape:
    """M1.6 major envelope with the published 2.4 x 0.5 head. +X head if forward."""
    s = 1 if forward else -1
    h, r = I['head_height'], I['head_diameter'] / 2
    a, b = (seat_x - length, seat_x) if forward else (seat_x, seat_x + length)
    head = axial(seat_x, seat_x + h, r) if s > 0 else axial(seat_x - h, seat_x, r)
    return axial(a, b, .8).fuse(head).clean()


def rotor_screws() -> list[cq.Shape]:
    """Heads finish 0.05 below the outer face. Nominal engagement 1.90 of 2.2 max."""
    s = _screw(I['rotor_screw_length'], FRONT - CBORE_DEPTH, True)
    return [s.translate((0, y, z)) for y, z in ROTOR_YZ]


def ear_screws() -> list[cq.Shape]:
    s = _screw(4., SEAT_BACK, False)
    return [s.translate((0, y, z)) for y, z in EAR_YZ]


def tail_keepout() -> cq.Shape:
    """Reserved volume, not a wire model. Termination and wires stay inside."""
    return axial(TAIL_BACK, REAR, 7.)
