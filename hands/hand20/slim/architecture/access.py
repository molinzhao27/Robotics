"""Straight assembly access on the reference links: python -m slim.architecture.access

Each digit is built off the palm, tip side open. For every carried seat the
motor slides in along -X from the output side, then four ear screws are driven
from behind. Neighbouring digits, palm, cheeks and skins must not be fitted yet.
"""
from __future__ import annotations

import cadquery as cq
import numpy as np

from handcad.core import place
from slim import profile as P
from slim.architecture import stack as S
from slim.architecture.reference import assembly

TRAVEL = 40.
BLADE_R = 1.5


def main():
    parts = assembly()
    parent = {j.name: j.parent for j in P.joints()}
    ears = cq.Workplane('YZ', origin=(S.SEAT_FRONT + .02, 0, 0)).rect(16, 16).extrude(TRAVEL).val()
    ears = ears.intersect(S.axial(0, TRAVEL + 1, 10.75))
    blades = [S.axial(S.SEAT_BACK - .5 - TRAVEL, S.SEAT_BACK - .5, BLADE_R, y, z) for y, z in S.EAR_YZ]
    drivers = [S.axial(S.FRONT + .02, S.FRONT + TRAVEL, BLADE_R, y, z) for y, z in S.ROTOR_YZ]
    for n in P.JOINTS:
        M = P.drive_frame(n)
        link = parts[f'{parent[n]}_link'][1] if parent[n] != 'palm' else parts[f'{n}_seat'][1]
        motor = place(ears, M).distance(link)
        ear = min(place(b, M).distance(link) for b in blades)
        rotor = min(place(d, M).distance(parts[f'{n}_link'][1]) for d in drivers)
        # The thumb elbows can hide a rotor screw behind the next seat.
        print(f'{n:18s} motor path {motor:.2f}  ear drivers {ear:.2f}  rotor drivers {rotor:.2f}')
    # Independent lift-out: digits must not overlap seen from +Z.
    print('dorsal projection gaps', {f'{a}-{b}': round(g, 2) for (a, b), g in P.finger_gaps().items()})
    thumb = np.array([P.drive_frame(n)[:2, 3] for n in P.JOINTS if n.startswith('thumb')])
    index = np.array([P.drive_frame(n)[:2, 3] for n in P.JOINTS if n.startswith('index')])
    print('thumb to index axis distance in plan', round(min(
        float(np.linalg.norm(a - b)) for a in thumb for b in index), 1))


if __name__ == '__main__':
    main()
