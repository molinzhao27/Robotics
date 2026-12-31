"""Which stock screws suit the hand-turned rig. Geometry only, nothing was fitted.

python -m engineering.overtravel.hardware KIT/rig --out engineering/overtravel/hardware.json

KIT/rig holds the eight STEP and STL files that `export --rig-only` wrote.
Screw and nut sizes are the nominal ones of the passive hand kit in
slim/mockup/cad.py and hardware/crosswalk.csv. M1.6 socket heads are the ISO 4762
limits. No real screw was measured.
Frame is the drive frame of middle_pip, as in rig.py.
"""
from __future__ import annotations

import argparse
import hashlib
import json
from math import cos, pi, radians
from pathlib import Path

import cadquery as cq
import numpy as np

from engineering.overtravel import limiter as L
from engineering.overtravel import rig as G
from slim import links
from slim.architecture import stack

FACE = stack.I['root_x'][1]                 # lever face under the M3 head
NUT_SEAT = G.SEAT_BACK + G.NUT_DEEP         # floor of the nut pocket
M3 = {'major': 3., 'pitch': .5, 'head': (5.7, 3.1), 'nut_af': 5.5, 'nut_high': 4., 'length_tol': .35}
M16 = {'major': 1.6, 'pitch': .35, 'length_tol': .24, 'key': 1.5}
# Largest head diameter and height. The first is the special screw of the powered hand.
HEADS = {'NBK SNZCXS low head': (2.40, .50), 'ISO 4762 plain': (3.00, 1.60), 'ISO 4762 knurled': (3.14, 1.60)}
WASHER_FACE = 2.72                          # least bearing diameter under an ISO 4762 M1.6 head
SHRINK = .20                                # a printed hole comes out this much smaller, see links.py
SWING = (-60, 126, 3)                       # past both ends of what the bare lever can do
CHEEK_HEAD = G.SEAT_BACK - links.FLOOR      # cheek face under the M1.6 heads
HOLE_END = 5.                               # rig.base drills the cheek holes to here
CHOICE = {'pivot': 16., 'cheek': 6.}


def pivot(length: float) -> dict:
    """Nut thread used and tail behind the nut. `short` is the shortest screw ISO 4762 allows."""
    def at(n):
        tip, back = FACE - n, NUT_SEAT - M3['nut_high']
        return {'tip_x': round(tip, 2), 'in_nut_mm': round(min(max(NUT_SEAT - tip, 0.), M3['nut_high']), 2),
                'past_nut_mm': round(back - tip, 2), 'behind_base_mm': round(G.SEAT_BACK - tip, 2)}
    tol = M3['length_tol']
    return {'nominal': at(length), 'short': at(length - tol), 'long': at(length + tol)}


def screw(length: float) -> cq.Shape:
    d, h = M3['head']
    return stack.axial(FACE - length, FACE, M3['major'] / 2).fuse(stack.axial(FACE, FACE + h, d / 2))


def nut() -> cq.Shape:
    x0 = NUT_SEAT - M3['nut_high']
    return G._hex(x0, NUT_SEAT, M3['nut_af']).cut(stack.axial(x0 - 1, NUT_SEAT + 1, M3['major'] / 2))


def tail(length: float) -> cq.Shape:
    """Round envelope of everything behind the base. It holds for any nut angle."""
    corner = M3['nut_af'] / 2 / cos(radians(30))
    return stack.axial(NUT_SEAT - M3['nut_high'], G.SEAT_BACK, corner).fuse(
        stack.axial(FACE - length - M3['length_tol'], G.SEAT_BACK, M3['major'] / 2))


def pivot_gaps(p: dict, length: float) -> dict:
    """The tail is round about the hinge axis, so its gap to the lever is the same at every angle."""
    t, d = tail(length), M3['head']
    head = stack.axial(FACE + 1e-3, FACE + d[1], d[0] / 2)
    s, n = screw(length), nut()
    out = {'tail_to_' + k: round(t.distance(p[k]), 3) for k in ('lever', 'cheek', 'bar', 'arch_push', 'arch_fit')}
    out['head_to'] = {k: round(head.distance(p[k]), 3) for k in ('base', 'cheek', 'bar', 'arch_push', 'arch_fit')}
    # rig.py draws the templates from X 0, in use they stand on the two flats beside the bore.
    out['head_to'] |= {k: round(head.distance(p[k].translate(cq.Vector(2.8, 0, 0))), 3) for k in ('check_back', 'check_bend')}
    out['overlap_mm3'] = {f'{a}/{b}': round(x.intersect(p[b]).Volume(), 5)
                          for a, x in (('screw', s), ('nut', n)) for b in p if not b.startswith('check')}
    return out


def cheek_yz() -> tuple[float, float]:
    y, z = links._cheek_fixings('middle_mcp', 'middle_pip')
    return y - links._BY_NAME['middle_pip'].origin[1, 3], z


def bite(base: cq.Shape, length: float) -> dict:
    """How far round the 1.60 thread major overlaps plastic, station by station."""
    y, z = cheek_yz()
    tip = CHEEK_HEAD + length
    r0, r1 = G.SCREW, M16['major'] / 2
    ring = pi * (r1 ** 2 - r0 ** 2)
    step, round_ = .1, []
    for x in np.arange(G.SEAT_BACK + step / 2, tip, step):
        a = stack.axial(x - .01, x + .01, r1, y, z).cut(stack.axial(x - 1, x + 1, r0, y, z))
        round_.append(a.intersect(base).Volume() / (.02 * ring))
    round_ = np.array(round_)
    return {'in_base_mm': round(tip - G.SEAT_BACK, 2), 'full_circle_mm': round(float((round_ > .99).sum() * step), 2),
            'share_of_circle_at_mouth': round(float(round_[0]), 3), 'mean_share_of_circle': round(float(round_.mean()), 3),
            'full_circle_equivalent_mm': round(float(round_.sum() * step), 2),
            'to_hole_end_mm': round(HOLE_END - tip, 2),
            'major_overlap_with_hole_radius_mm': round(r1 - r0, 3)}


def wall(base: cq.Shape, x0: float, x1: float) -> float:
    """Least plastic round a cheek hole between two stations."""
    y, z = cheek_yz()
    lo, hi = 0., 4.
    while hi - lo > .005:
        m = (lo + hi) / 2
        tube = stack.axial(x0, x1, G.SCREW + m, y, z).cut(stack.axial(x0, x1, M16['major'] / 2, y, z))
        lo, hi = (m, hi) if m < M16['major'] / 2 - G.SCREW or tube.cut(base).Volume() < 1e-5 else (lo, m)
    return round(lo, 2)


def seats() -> dict:
    """Where the three M1.6 heads sit: X of the face, Y, Z."""
    y, z = cheek_yz()
    return {'cheek_1': (CHEEK_HEAD, y, -z), 'cheek_2': (CHEEK_HEAD, y, z), 'arch': (G.SEAT_BACK, *L.NEAR_EAR)}


def pocket(cheek: cq.Shape, x: float, y: float, z: float) -> float:
    """Widest round head that passes straight in from the back to its seat."""
    lo, hi = 1., 3.
    while hi - lo > .002:
        m = (lo + hi) / 2
        lo, hi = (m, hi) if stack.axial(-14., x - 1e-3, m, y, z).intersect(cheek).Volume() < 1e-6 else (lo, m)
    return 2 * lo


def heads(p: dict) -> dict:
    """Room, bearing face and gaps for real M1.6 heads, as drawn and after print shrink."""
    where, out = seats(), {'pocket_mm': {}, 'room_after_shrink_mm': {}}
    for k, at in where.items():
        d = pocket(p['cheek'], *at)
        out['pocket_mm'][k] = round(d, 2)
        out['room_after_shrink_mm'][k] = {n: round(d - SHRINK - h[0], 2) for n, h in HEADS.items()}
    # Plastic straight under the bearing face, round the 1.80 clearance hole.
    out['bearing_mm2'] = {}
    for k, (x, y, z) in where.items():
        under = p['base'] if k == 'arch' else p['cheek']
        area = lambda d: stack.axial(x + .01, x + .03, d / 2, y, z).cut(
            stack.axial(x, x + 1, .9, y, z)).intersect(under).Volume() / .02
        out['bearing_mm2'][k] = {'head_2.40': round(area(2.4), 2), 'iso_4762_least': round(area(WASHER_FACE), 2)}
    big = max(d for d, _ in HEADS.values()), max(h for _, h in HEADS.values())
    solid = {k: stack.axial(x - big[1], x, big[0] / 2, y, z) for k, (x, y, z) in where.items()}
    key = {k: stack.axial(-40., x - big[1], M16['key'] / 2 / cos(radians(30)), y, z) for k, (x, y, z) in where.items()}
    rest = {k: v for k, v in p.items() if k in ('bar', 'arch_push', 'arch_fit')} | {'hinge_nut_and_tail': tail(CHOICE['pivot'])}
    out['largest_head_mm'] = big
    out['gap_mm'] = {k: {n: round(h.distance(v), 2) for n, v in rest.items()} for k, h in solid.items()}
    out['key_gap_mm'] = {k: round(min(v.distance(q) for q in (p['cheek'], *rest.values())), 2) for k, v in key.items()}
    every, near = cq.Compound.makeCompound(list(solid.values())), []
    angles = range(SWING[0], SWING[1] + 1, SWING[2])
    for q in angles:
        near.append((round(every.distance(p['lever'].rotate(cq.Vector(), cq.Vector(1, 0, 0), -q)), 2), q))
    b = p['lever'].BoundingBox()
    out['lever'] = {'from_deg': SWING[0], 'to_deg': SWING[1], 'step_deg': SWING[2], 'least_gap_mm': min(near)[0], 'at_deg': min(near)[1],
                    # No point of the lever moves further than this from the nearest angle checked.
                    'between_steps_mm': round(max(np.hypot(y, z) for y in (b.ymin, b.ymax) for z in (b.zmin, b.zmax))
                                              * radians(SWING[2] / 2), 2)}
    return out


def arch_bite(p: dict, name: str, length: float) -> dict:
    """Screw through the ear into the arch, which has a 1.25 hole right through."""
    tip, x0 = G.SEAT_BACK + length, L.EAR_FRONT
    y, z = L.NEAR_EAR
    ring = stack.axial(x0, tip, M16['major'] / 2, y, z).cut(stack.axial(x0 - 1, tip + 1, L.TAP, y, z))
    return {'in_arch_mm': round(tip - x0, 2), 'share_of_circle': round(ring.intersect(p[name]).Volume() / ring.Volume(), 3),
            'to_front_face_mm': round(p[name].BoundingBox().xmax - tip, 2)}


def study(p: dict) -> dict:
    out = {'choice': {
        'pivot': 'M3x16 full thread socket cap, head up to 5.7 x 3.1, 2.5 mm key, 1 off',
        'locknut': 'M3 nylon insert, up to 5.5 across flats x 4.0, 1 off',
        'cheek_and_arch': 'ISO 4762 M1.6x6 socket cap, head up to 3.14 x 1.60, 1.5 mm key, 3 off'}}
    tol = M16['length_tol']
    out['m16_heads'] = heads(p)
    out['m16_length'] = {k: {'cheek': bite(p['base'], n), 'arch_push': arch_bite(p, 'arch_push', n),
                             'arch_fit': arch_bite(p, 'arch_fit', n)}
                         for k, n in (('short', 6. - tol), ('nominal', 6.), ('long', 6. + tol))}
    out['pivot'] = {f'M3x{n:g}': pivot(n) for n in (12., 16.)}
    out['pivot_gaps'] = pivot_gaps(p, CHOICE['pivot'])
    out['cheek'] = {f'M1.6x{n:g}': bite(p['base'], n) for n in (4., 5., 6.)}
    out['cheek_wall_mm'] = {'beside_x4': wall(p['base'], G.SEAT_BACK + .01, CHEEK_HEAD + 4.),
                            'beyond_x4_to_x6': wall(p['base'], 1.46, CHEEK_HEAD + 6.)}
    return out


def main():
    from engineering.overtravel import release as R
    a = argparse.ArgumentParser(description=__doc__)
    a.add_argument('kit', type=Path)
    a.add_argument('--out', type=Path, required=True)
    a = a.parse_args()
    p = {f.stem: R.read_step(f)[f.stem] for f in sorted(a.kit.glob('*.step'))}
    out = {'evidence': 'CAD only. No part was printed. No screw was measured, fitted or tightened.',
           'stl_sha256': {f.stem: hashlib.sha256(f.read_bytes()).hexdigest() for f in sorted(a.kit.glob('*.stl'))},
           **study(p)}
    a.out.write_text(json.dumps(out, indent=1) + '\n')
    print(json.dumps(out, indent=1))


if __name__ == '__main__':
    main()
