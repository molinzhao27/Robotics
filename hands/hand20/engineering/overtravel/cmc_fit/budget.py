"""How far the joint can go past its limit, and what that does to the wires.

python -m engineering.overtravel.cmc_fit.budget DIR --out budget.json

DIR holds the outputs of strength.py and wires.py (with and without
walls). Hand arithmetic only. Motor bearing play and ear give are not in it, they are unknown.
"""
from __future__ import annotations

import argparse
import json
from math import degrees, pi, radians, sqrt
from pathlib import Path

import numpy as np

from engineering.overtravel.cmc_fit import clip as K
from slim import profile as S
from slim.loads import statics

LINKS, ROTOR = 1.28e-4, 5e-4        # kg m2 past the joint: links from the first study, rotor assumed there
RPM = 30 / pi


def side(name: str, read) -> dict:
    peak, rated = (read(f'strength_{name}')[t] for t in ('0.9', '0.35'))
    lo, hi = (degrees(g / K.ARM) for g in K.GAP)
    wide = K.PLAY_MAX / K.PLAY - 1          # a groove at its largest accepted play adds this share
    turn = {k: r['turn_deg'] + wide * r['turn_from_deg']['groove_play'] for k, r in (('at_0.35_Nm', rated), ('at_0.90_Nm', peak))}
    late = {'unloaded': hi, **{k: hi + v for k, v in turn.items()}}
    yokes = {k: r['turn_from_deg']['opposition_yoke'] + r['turn_from_deg']['cmc_yoke']
             for k, r in (('at_0.35_Nm', rated), ('at_0.90_Nm', peak))}
    radius = {}
    for tag in ('walls', 'free'):
        rows = read(f'wires_{tag}')[name]
        q = [abs(r['deg'] - K.limit(name)) * (1 if (r['deg'] - K.limit(name)) * -K.SIGN[name] >= 0 else -1) for r in rows]
        order = np.argsort(q)
        at = lambda v: round(float(np.interp(v, np.array(q)[order], np.array([r['radius_mm'] for r in rows])[order])), 2)
        radius[tag] = {'at_limit': at(0.), **{k: at(v) for k, v in late.items()}}
    elastic = radians(peak['turn_deg'] - peak['turn_from_deg']['groove_play'])
    speed = lambda J: round(peak['torque_Nm'] / sqrt(peak['torque_Nm'] / elastic * J) * RPM)
    return {'stops_past_limit_deg': {'earliest': round(lo, 2), 'nominal': round(K.PAST, 2), 'latest': round(hi, 2)},
            'latest_past_limit_deg': {k: round(v, 2) for k, v in late.items()},
            'of_which_released_yokes_deg': {k: round(v, 2) for k, v in yokes.items()},
            'per_0.01_mm_of_bearing_play_deg': round(degrees(.01 / K.ARM), 2),
            'solver_wire_radius_mm': radius,
            'rpm_that_reaches_0.90_Nm': {'links_only': speed(LINKS), 'with_assumed_rotor': speed(LINKS + ROTOR)}}


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('dir', type=Path)
    p.add_argument('--out', type=Path)
    a = p.parse_args()
    read = lambda n: json.loads((a.dir / f'{n}.json').read_text())
    out = {n: side(n, read) for n in K.SIDES}
    # A clip that has crept out until its screw stops it is met early and pushed home, lightly.
    creep = (K.PIN - .8) * sum(abs(np.array(K.rot(-1., 0., K.turned('bend')))))
    out['met_early_if_loose_deg'] = round(degrees((K.GAP[0] - creep) / K.ARM), 2)
    cmc = {n: S.pose(q)[K.JOINT] for n, q in {**S.POSES, **statics.POSES}.items()}
    out['named_poses_cmc_deg'] = {'least': min(cmc.values()), 'most': max(cmc.values()), 'poses': len(cmc)}
    # With a stop past the limit the wire always goes past its shape at the limit. To keep the
    # shape of today's limit as the worst case, the whole window must move inside it.
    out['limit_that_would_keep_todays_worst_bend_deg'] = {
        k: round(K.HI - out['bend']['latest_past_limit_deg'][k], 1) for k in ('at_0.35_Nm', 'at_0.90_Nm')}
    # The yoke face only allows this much arm, whatever the clip.
    out['least_extra_bearing_load_N'] = {'0.35': round(350 / K.CHILD_Z), '0.90': round(900 / K.CHILD_Z)}
    if a.out:
        a.out.write_text(json.dumps(out, indent=1) + '\n')
    print(json.dumps(out, indent=1))


if __name__ == '__main__':
    main()
