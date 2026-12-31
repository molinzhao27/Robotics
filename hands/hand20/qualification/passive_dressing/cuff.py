"""Removable, glue-free, heat-free wrist cuff shoe for the trial11 passive fit hand.

Bolts directly onto the released trial11 passive wrist bottom face (Y = -25.0 mm)
using the existing 4-hole arm pattern (X = +-18, Z = +-8 mm) and existing M3
locknut slots — zero glue, zero heat, and zero rework to any released part.

Reproduces the Slim s0.2 cuff_tongue() mating neck (56.5 x 25.5 R7.75), bead
groove (54.3 x 23.3 R6.65 with 45-deg self-supporting walls), and -X keyway at
Y in [-35.0, -25.0 mm] (21.2 mm proximal to the powered Slim palm's Y=-3.8..+3.2
cuff station, because trial11's wrist is solid 60 x 29 mm over Y in [-25.0, +3.2]).
"""
from __future__ import annotations

import hashlib
import json
import sys
from math import sqrt
from pathlib import Path

import cadquery as cq
import numpy as np
from OCP.gp import gp_Trsf
from OCP.OSD import OSD_Parallel, OSD_ThreadPool

OSD_Parallel.SetUseOcctThreads_s(True)
OSD_ThreadPool.DefaultPool_s().Init(1)

HERE = Path(__file__).resolve().parent
HAND20 = HERE.parents[1]
MOCKUP = HAND20 / 'slim' / 'mockup'
if str(HAND20) not in sys.path:
    sys.path.insert(0, str(HAND20))

from slim import palm as SP

FIT = json.loads((MOCKUP / 'fit.json').read_text())

# Exact shared wrist outline (60 x 29 R9.5) and 4-hole arm pattern (+-18, +-8) at Y = -25.0.
WRIST_W, WRIST_H, WRIST_R = SP.WRIST           # 60.0, 29.0, 9.5
SHOE_Y1 = -25.0                                 # Mates flush against trial11 wrist bottom
SHOE_Y0 = -38.0                                 # 13.0 mm tall add-on
NECK_INSET = SP.CUFF_T + SP.CUFF_FIT            # 1.75 mm per side -> 56.5 x 25.5 R7.75
BEAD_INSET = 2.50 + SP.CUFF_FIT                 # 2.85 mm per side -> 54.3 x 23.3 R6.65
# Counterbore head seat for standalone M3x16 mounting (6.4 mm flange + 4.4 mm wrist + 4.0 mm nut = 14.8 mm -> +1.2 mm past nut)
CBORE_Y = -31.4
# Shift from powered Slim cuff_tongue() (rim Y=-3.8..+3.2, screw pads to +5.5) to passive_cuff_shoe:
# Shifted by -30.70 -> pads end at -25.20 (0.20 mm clear below wrist Y=-25.0), bead at [-33.8, -32.8].
CUFF_SHIFT_Y = -30.70

# Print orientation: flat on bottom face Y = -35.0 -> z_bed = 0 (local +Y -> +Z bed).
FLAT_DOWN = np.array([[1., 0., 0., 0.], [0., 0., -1., 0.], [0., 1., 0., 0.], [0., 0., 0., 1.]])


def _place(s: cq.Shape, T: np.ndarray) -> cq.Shape:
    t = gp_Trsf()
    t.SetValues(*np.asarray(T, float)[:3].ravel().tolist())
    return s.moved(cq.Location(t))


def _section(y: float, inset: float) -> cq.Wire:
    w, h, r = WRIST_W - 2.0 * inset, WRIST_H - 2.0 * inset, WRIST_R - inset
    a, b = w / 2.0, h / 2.0
    return (
        cq.Workplane('XZ', origin=(0.0, y, 0.0))
        .moveTo(r - a, -b)
        .lineTo(a - r, -b).radiusArc((a, r - b), -r)
        .lineTo(a, b - r).radiusArc((a - r, b), -r)
        .lineTo(r - a, b).radiusArc((-a, b - r), -r)
        .lineTo(-a, r - b).radiusArc((r - a, -b), -r)
        .close()
        .val()
    )


def _loft(*stations: tuple[float, float]) -> cq.Shape:
    return cq.Solid.makeLoft([_section(y, inset) for y, inset in stations], ruled=True)


def build_cuff_shoe() -> cq.Shape:
    """One-piece removable PETG wrist cuff shoe in palm world frame (Y in [-35.0, -25.0])."""
    # Profile along Y from bottom (Y=-35.0) to wrist mating face (Y=-25.0):
    # - [-35.0, -33.2]: 60x29 lower lip (1.8 mm) capturing knit elastic or cuff_tongue shoulder
    # - [-33.2, -32.0]: 45-deg self-supporting taper in to neck (inset 1.75)
    # - [-32.0, -31.0]: neck band (inset 1.75)
    # - [-31.0, -30.3]: 45-deg taper into bead groove (inset 2.85)
    # - [-30.3, -29.3]: bead groove floor (inset 2.85, matches cuff_tongue bead)
    # - [-29.3, -28.2]: 45-deg self-supporting flare back out to neck (inset 1.75)
    # - [-28.2, -25.0]: upper neck (inset 1.75) seating cleanly up to Y=-25.0 wrist face
    #   (leaves the 60x29 wrist bottom edge at Y=-25.0 as the upper axial stop!)
    # Note: inset=1.75 at Y=-25.0 still covers (+-18, +-8) bores with >= 6.5 mm wall!
    body = _loft(
        (-38.0, 0.0),
        (-36.5, 0.0),
        (-34.75, NECK_INSET),
        (-34.45, NECK_INSET),
        (-33.90, BEAD_INSET),
        (-32.70, BEAD_INSET),
        (-31.60, NECK_INSET),
        (-25.00, NECK_INSET),
    )

    # -X anti-rotation keyway matching slim/palm.py::cuff_tongue() shifted by CUFF_SHIFT_Y.
    key_cut = cq.Solid.makeBox(3.6, 4.4, 6.3, cq.Vector(-WRIST_W / 2.0 - 0.5, -34.7, -3.15))
    s = body.cut(key_cut)

    # 4x M3 through-bores at (+-18, +-8) with counterbores at Y=[-38.0, -31.4] for standalone M3x16.
    Y_AXIS = cq.Vector(0, 1, 0)
    r_hole = FIT['hole'] / 2.0        # 1.70 mm
    r_cbore = FIT['head_bore'] / 2.0  # 3.10 mm
    for sx in (-1.0, 1.0):
        for sz in (-1.0, 1.0):
            s = s.cut(cq.Solid.makeCylinder(r_hole, 15.0, cq.Vector(sx * 18.0, SHOE_Y0 - 1.0, sz * 8.0), Y_AXIS))
            s = s.cut(cq.Solid.makeCylinder(r_cbore, CBORE_Y - SHOE_Y0 + 1.0,
                                            cq.Vector(sx * 18.0, SHOE_Y0 - 1.0, sz * 8.0), Y_AXIS))
            # Two 0.20 mm sacrificial bridge steps above the counterbore roof so Ø3.4 starts support-free.
            d, D = FIT['hole'], FIT['head_bore']
            b1 = cq.Solid.makeBox(D, 0.20, d, cq.Vector(sx * 18.0 - D / 2.0, CBORE_Y, sz * 8.0 - d / 2.0))
            b2 = cq.Solid.makeBox(d, 0.20, d, cq.Vector(sx * 18.0 - d / 2.0, CBORE_Y + 0.20, sz * 8.0 - d / 2.0))
            s = s.cut(b1).cut(b2)

    # 2x Ø6.2 mm pass-through bores at (+-14, 0) so existing wrist_screw_a/b stay reachable with a 2.5 mm hex key.
    for sx in (-1.0, 1.0):
        s = s.cut(cq.Solid.makeCylinder(r_cbore, 15.0, cq.Vector(sx * 14.0, SHOE_Y0 - 1.0, 0.0), Y_AXIS))

    solids = [x for x in s.clean().Solids()]
    if len(solids) != 1:
        raise ValueError(f'passive_cuff_shoe: expected 1 solid, got {len(solids)}')
    return solids[0]


def shifted_cuff_tongue() -> cq.Shape:
    """Real Slim cuff_tongue() shifted to the passive_cuff_shoe mating band for dry-fit verification."""
    return SP.cuff_tongue().translate(cq.Vector(0.0, CUFF_SHIFT_Y, 0.0))


def cuff_screws(with_stand: bool = False) -> list[dict]:
    """Return the 4 M3 mounting screws for passive_cuff_shoe (standalone M3x16 or stand-stacked M3x25)."""
    # In trial11 wrist, locknut seat is at Y = -20.6 mm (4.4 mm into wrist from Y=-25.0), nut height 4.0 mm -> Y=-16.6.
    if not with_stand:
        head_y, length = CBORE_Y, 16.0          # head at -31.4, shank ends at -15.4 -> +1.2 mm past nut
    else:
        head_y, length = SHOE_Y0 - 2.6, 25.0    # stand head seat at -37.6, shank ends at -12.6 -> +4.0 mm past nut
    nut_seat_y = -20.6
    out = []
    for i, (sx, sz) in enumerate(((-1, -1), (-1, 1), (1, -1), (1, 1)), 1):
        out.append(dict(
            name=f'cuff_screw_{i}',
            x=sx * 18.0,
            z=sz * 8.0,
            head_y=head_y,
            nut_seat_y=nut_seat_y,
            length_mm=length,
            grip_mm=round(nut_seat_y - head_y, 2),
            thread_past_nut_mm=round(head_y + length - (nut_seat_y + 4.0), 2),
            bore_end_margin_mm=round((-11.0) - (head_y + length), 2),  # wrist bore ends at Y=-11.0
        ))
    return out


def source_hash() -> str:
    h = hashlib.sha256((HERE / 'cuff.py').read_bytes() + (MOCKUP / 'fit.json').read_bytes())
    h.update((HAND20 / 'slim' / 'architecture' / 'profile.json').read_bytes())
    return h.hexdigest()


if __name__ == '__main__':
    s = build_cuff_shoe()
    bb = s.BoundingBox()
    print(f'passive_cuff_shoe valid={s.isValid()} vol={s.Volume()/1000:.2f}cc '
          f'x=[{bb.xmin:.2f},{bb.xmax:.2f}] y=[{bb.ymin:.2f},{bb.ymax:.2f}] z=[{bb.zmin:.2f},{bb.zmax:.2f}]')
    print('standalone:', cuff_screws(False)[0])
    print('with_stand:', cuff_screws(True)[0])
