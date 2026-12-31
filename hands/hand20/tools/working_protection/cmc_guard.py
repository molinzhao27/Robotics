"""Optional metal guard over the wires behind the thumb CMC motor. Not part of the hand's production CAD.

It sits on the rim of `thumb_opposition_yoke`, under two of the four screws that already hold the CMC motor
ears. Those two change from M1.6x4 to M1.6x5, so the 1.0 mm foot leaves the thread in the ear as it is. The feet
are inside that clamp, which is why the part is metal: printed plastic there would creep and let go of the motor.
Drawn in the drive frame of thumb_cmc: +X to the rotor, motor back at -9.55.

This file is the only source of the shape.

    python -m tools.working_protection.cmc_guard OUT_DIR      # STEP and STL
"""
from __future__ import annotations

import sys
from pathlib import Path

import numpy as np

JOINT, LINK = 'thumb_cmc', 'thumb_opposition'
MATERIAL = '7075-T6 aluminium, the metal of the yoke it sits on'
SCREW = 'M1.6x0.35x5, head 2.4 x 0.5 (provisional: NBK SNZCXS-M1.6-5)'
SCREWS = {'thumb_cmc_ear_screw_1': 45., 'thumb_cmc_ear_screw_3': 225.}   # heading in degrees, +Y to +Z
SEAT_X = -1.75              # outer face of the yoke rim
RIM = 8.9                   # half width of the yoke's square rim
FOOT = 1.0                  # mm under each screw head
INNER, OUTER = 8.45, 11.2   # posts stand between the motor and the rim's own outline
PCD_R, BORE, HEAD_D, HEAD_H, DRIVER_D = 9.6, 1.8, 2.4, .5, 3.0
UNDER, THICK = -13.05, 1.2  # inner face of the roof and its thickness
FILM = .10                  # insulating film on the inner face of the roof
FIT = .22                   # worst shift: 0.10 of play in the bores, 0.10 of machining, 0.10 along the axis
ROOF = 8.6                  # mm radius over the solder tap
WING = (-88., -12., 13.2)   # roof over the wire fan: headings and radius
EDGE = .2                   # bevel round the inner face of the roof, where the wires pass under it
# Headings of each post and of its foot. The index feed wires pass at 60 to 120 degrees and the yoke wall
# at 150 to 215, so each post stands on the wire-fan side of its screw.
POSTS = {45.: ((-4., 34.), (-4., 55.)), 225.: ((234., 258.), (215., 258.))}
NOTCH_Y, NOTCH_Z = -8.2, -6.8      # the second foot is cut away past both, where the yoke wall starts


def _sector(a, b, r0, r1, x0, x1):
    import cadquery as cq
    n = max(3, int(abs(b - a) / 6) + 2)
    t = np.radians(np.linspace(a, b, n))
    pts = [(r1 * np.cos(u), r1 * np.sin(u)) for u in t]
    pts += [(r0 * np.cos(u), r0 * np.sin(u)) for u in t[::-1]] if r0 else [(0., 0.)]
    return cq.Workplane('YZ', origin=(x0, 0, 0)).polyline(pts).close().extrude(x1 - x0)


def _rod(angle, d, x0, x1):
    import cadquery as cq
    u = np.radians(angle)
    return (cq.Workplane('YZ', origin=(x0, 0, 0)).center(PCD_R * np.cos(u), PCD_R * np.sin(u))
            .circle(d / 2).extrude(x1 - x0))


def build():
    """The guard as one solid in the drive frame."""
    import cadquery as cq
    top, foot = UNDER - THICK, SEAT_X - FOOT
    roof = cq.Workplane('YZ', origin=(top, 0, 0)).circle(ROOF).extrude(THICK)
    roof = roof.union(_sector(*WING[:2], 0., WING[2], top, UNDER))
    for post, _ in POSTS.values():
        roof = roof.union(_sector(*post, 6., OUTER, top, UNDER))
    s = roof.clean().faces('>X').edges().chamfer(EDGE)
    for post, base in POSTS.values():
        s = s.union(_sector(*post, INNER, OUTER, top, SEAT_X))
        s = s.union(_sector(*base, INNER, OUTER, foot, SEAT_X))
    for a in SCREWS.values():
        s = s.cut(_rod(a, BORE, foot - 1, SEAT_X + 1)).cut(_rod(a, DRIVER_D, top - 1, foot))
    wall = cq.Workplane('XY').box(FOOT + .2, 5., 5., centered=(True, False, False))
    return s.cut(wall.translate((SEAT_X - FOOT / 2, NOTCH_Y - 5., NOTCH_Z))).val()


def screws():
    """The two longer screws, heads on the feet."""
    out = {}
    for name, a in SCREWS.items():
        x = SEAT_X - FOOT
        out[name] = _rod(a, HEAD_D, x - HEAD_H, x).union(_rod(a, 1.6, x, x + 5.)).val()
    return out


def mesh(shape, tol=.01):
    v, f = shape.tessellate(tol, .1)
    return np.array([[p.x, p.y, p.z] for p in v]), np.array(f)


def main():
    import cadquery as cq
    out = Path(sys.argv[1])
    out.mkdir(parents=True, exist_ok=True)
    s = cq.Workplane(obj=build())
    cq.exporters.export(s, str(out / 'cmc_guard.step'))
    cq.exporters.export(s, str(out / 'cmc_guard.stl'), tolerance=.01, angularTolerance=.1)


if __name__ == '__main__':
    main()
