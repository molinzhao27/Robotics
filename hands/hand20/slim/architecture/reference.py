"""Plain machinable links that prove the Slim stations can be connected.

They bound where real links may go. They are not styled or strength-released.
Solids are local to the driving motor. +X is the output, +Y the zero arm.
"""
from __future__ import annotations

from functools import lru_cache

import cadquery as cq
import numpy as np

from handcad import drives
from handcad.core import place
from slim import profile as P
from slim.architecture import stack as S

HALF = 5.          # half width of every link web along local Z
SWEEP = 11.6       # child radius beside the parent's seat and ears
INNER = 8.5        # child radius in front of the ears, over the plain barrel
EAR_CLEAR = 2.65
WALL = 8.45        # web stops this far short of the next axis (barrel is 8.0)


@lru_cache(maxsize=1)
def motor() -> tuple[cq.Shape, cq.Shape]:
    pads = drives._discs(drives.PAD_CENTRES, 1., drives._REAR, drives._REAR + .1)
    return drives._stator(pads), drives._rotor()


def _prism(points, half=HALF):
    points = [p for i, p in enumerate(points) if np.linalg.norm(np.subtract(p, points[i - 1])) > 1e-6]
    return cq.Workplane('XY', origin=(0, 0, -half)).polyline(points).close().extrude(2 * half).val()


@lru_cache(maxsize=8)
def bone(span: float) -> cq.Shape:
    """Parallel bend-to-bend link, one piece from rotor to next seat."""
    end, edge = span - WALL, span - S.I['seat_flat']
    shoulder = min(end, 15.)
    web = _prism([
        (S.FRONT, 0), (S.FRONT, shoulder - 1.), (S.FRONT - 1., shoulder),
        (4.5, max(shoulder, min(end, 21.))), (4.5, end), (S.SEAT_FRONT + .4, end),
        (S.SEAT_FRONT, end), (S.SEAT_FRONT, edge + .5), (S.SEAT_BACK, edge + .5),
        (S.SEAT_BACK, SWEEP), (EAR_CLEAR, SWEEP), (EAR_CLEAR, INNER),
        (S.NECK_BACK, INNER), (S.NECK_BACK, 0)])
    seat = S.seat().translate((0, span, 0))
    return web.cut(*S.root_tools().Solids()).fuse(S.root(9.5, 14.), seat).clean()


def _join(T: np.ndarray, half: float) -> cq.Shape:
    """Short tongue from the web onto the proximal flat of a turned seat."""
    y = T[1, 3]
    near = y - S.I['seat_flat']
    box = cq.Solid.makeBox(2.5, near + .5 - SWEEP, 2 * half, (S.SEAT_BACK, SWEEP - y, -half))
    return place(box, T).fuse(place(S.seat(), T))


@lru_cache(maxsize=8)
def _elbow(key: bytes, half: float) -> cq.Shape:
    T = np.frombuffer(key).reshape(4, 4)
    end = T[1, 3] - WALL
    # Fill the web inward or outward until it covers the turned seat's flat.
    x0, x1 = sorted((T[:3, 2] * k * half + T[:3, 3])[0] for k in (-1, 1))
    web = _prism([(S.FRONT, 0), (S.FRONT, INNER), (max(S.FRONT, x1), SWEEP),
                  (max(S.FRONT, x1), end), (min(EAR_CLEAR, x0), end), (min(EAR_CLEAR, x0), SWEEP),
                  (EAR_CLEAR, SWEEP), (EAR_CLEAR, INNER), (S.NECK_BACK, INNER), (S.NECK_BACK, 0)])
    return web.cut(*S.root_tools().Solids()).fuse(S.root(9.5, 14.), _join(T, half)).clean()


def elbow(joint: str, target: str, half: float = 6.) -> cq.Shape:
    """Spread to MCP, or any thumb link whose next axis is not parallel."""
    T = np.linalg.inv(P.drive_frame(joint)) @ P.drive_frame(target)
    return _elbow(np.ascontiguousarray(np.round(T, 9)).tobytes(), half)


@lru_cache(maxsize=8)
def tip(length: float) -> cq.Shape:
    """Metal return arm and hard core together, 14 wide, 2 short of the skin."""
    core = cq.Solid.makeBox(14., length - 14., 10.4, (-7., 12., -5.4))
    arm = _prism([(S.FRONT, 0), (S.FRONT, 9.4), (S.FRONT - 1., 10.4), (8., 10.4), (7., 11.4),
                  (7., 14.), (EAR_CLEAR, 14.), (EAR_CLEAR, INNER), (S.NECK_BACK, INNER), (S.NECK_BACK, 0)], 4.6)
    return arm.cut(*S.root_tools().Solids()).fuse(S.root(9.5, 14.), core).clean()


def assembly(palm_floor=False) -> dict[str, tuple[str, cq.Shape]]:
    """name -> (link, neutral world solid) for drives, seats, screws and links."""
    out = {}
    stator, rotor = motor()
    J = {j.name: j for j in P.joints()}
    for n, j in J.items():
        M = P.drive_frame(n)
        out[f'{n}_stator'] = j.parent, place(stator, M)
        out[f'{n}_rotor'] = n, place(rotor, M)
        out[f'{n}_tail'] = j.parent, place(S.tail_keepout(), M)
        out[f'{n}_rotor_screws'] = n, place(cq.Compound.makeCompound(S.rotor_screws()), M)
        out[f'{n}_ear_screws'] = j.parent, place(cq.Compound.makeCompound(S.ear_screws()), M)
        if j.parent == 'palm':
            out[f'{n}_seat'] = 'palm', place(S.seat(), M)
        child = next((k for k in J if J[k].parent == n), None)
        a, b, c = P.lengths(j.digit)
        if child is None:
            shape = tip(c)
        elif child.split('_')[1] in ('pip', 'dip', 'ip'):
            shape = bone(a if child.endswith('pip') and j.digit != 'thumb' else b)
        else:
            shape = elbow(n, child)
        out[f'{n}_link'] = n, place(shape, M)
    return out
