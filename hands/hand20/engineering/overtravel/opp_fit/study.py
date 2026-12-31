"""Join the opposition cap study: who needs which angle, the tolerance sum, and every check output.

python -m engineering.overtravel.opp_fit.study DIR SNAPSHOTS --out engineering/overtravel/opp_fit/results.json

DIR holds the outputs of pickups, wires and stop. The profile's -20 to 85 travel is not changed,
and the audit of the full travel stays in the record with its failures.
"""
from __future__ import annotations

import argparse
import json
from math import degrees, pi, radians, sqrt
from pathlib import Path

import numpy as np

from engineering.overtravel.cmc.common import sha
from engineering.overtravel.opp_fit import stop
from slim import profile as S
from slim.loads import statics
from slim.reach import paths

HERE, ROOT = Path(__file__).parent, Path(__file__).resolve().parents[3]
J, AT = stop.J, S.JOINTS.index(stop.J)
CAPS = 85., 80., 77.5, 75., 70.
GRASPS = 'grasps', 'grasps_bare_retuned', 'grasps_pads', 'grasps_plate'
CLEAN = 'ball180', 'ball183', 'card170'
REPORT = {'released': 'R172_N87_OD0.63', 'refined': 'Ref_back0.50_sl4.00_N87'}    # opp176, 87 points per wire
SOURCES = 'pickups.py', 'wires.py', 'stop.py', 'study.py'

# Assumed, none of it measured.
ZERO = 1.0                              # error of the joint zero, degrees
PARTS = .20                             # hook, seat, yoke and pad errors in line, mm
SOFT = 20., 30., 45.                    # stiffness of a 95A printed pad in compression, MPa: low, used, high
RATED, PEAK = .35, .90                  # N·m, published for the J1506
ROTOR = 5e-4                            # kg m2 at the output, as assumed in the first overtravel study


def poses():
    return {n: S.pose(q)[J] for n, q in {**S.POSES, **statics.POSES}.items()}


def staged():
    return {r['id']: [min(q), max(q)] for r in paths.load_table()['paths'] for q in [[w['q_deg'][AT] for w in r['waypoints']]]}


def grasps():
    return {f'{f}/{t["name"]}': [t['pre'][4][0], t['grip'][4][0]] for f in GRASPS
            for t in json.loads((ROOT / f'slim/simulation/{f}.json').read_text())['trials']['slim']}


def refused(cap, named, path, grasp):
    over = lambda d: {n: round((max(q) if isinstance(q, list) else q) - cap, 2) for n, q in d.items()
                      if (max(q) if isinstance(q, list) else q) > cap}
    return {'named': over(named), 'paths': over(path), 'stored_grasps': over(grasp)}


def squeeze(torque, modulus):
    """Extra turn while the pad carries `torque`, straight-line stiffness."""
    force = torque * 1000 / stop.arm()
    return degrees(force / stop.pad_area() / modulus * stop.PAD / stop.arm())


def budget(cap, droop):
    """Command cap to stop, every known error at its worst. Bearing play, flex and pad creep are left out."""
    part = degrees(PARTS / stop.arm())
    first = cap + ZERO                  # the drive must not lean on the pad while it holds a commanded angle
    drawn, late = first + part, first + 2 * part
    out = {'highest_in_normal_use': cap + ZERO + droop, 'pad_met_first': first, 'pad_drawn_at': drawn, 'pad_met_last': late,
           'at_rated': late + squeeze(RATED, SOFT[1]), 'at_peak': late + squeeze(PEAK, SOFT[1]),
           'at_peak_soft_pad': late + squeeze(PEAK, SOFT[0])}
    left = S._BY_NAME[J].limits[1] - out['at_peak']
    return {**{k: round(v, 1) for k, v in out.items()}, 'left_to_85_deg': round(left, 1),
            'left_to_85_mm': round(radians(left) * stop.arm(), 2)}


def loads():
    """Hand sums at the pad and at the thinnest part of the hook."""
    p, q, n = stop.shoulder()
    a = np.radians(124. - 79.6)                                    # where the front part reaches the foot
    mid = sum(stop.RIM) / 2 * np.array([np.cos(a), np.sin(a)])
    d = (p + q) / 2 - mid
    lever = abs(d[0] * n[1] - d[1] * n[0])
    depth, height = stop.RIM[1] - stop.RIM[0], stop.PAD_X[1] - stop.PAD_X[0]
    out = {'arm_mm': round(stop.arm(), 2), 'pad_mm2': round(stop.pad_area(), 1)}
    for k, t in (('rated', RATED), ('peak', PEAK)):
        f = t * 1000 / stop.arm()
        out[k] = {'push_N': round(f, 1), 'pad_MPa': round(f / stop.pad_area(), 1),
                  'pad_strain': round(f / stop.pad_area() / SOFT[1], 2), 'hook_bending_MPa': round(6 * f * lever / height / depth ** 2, 0)}
    energy = radians(squeeze(PEAK, SOFT[1])) * PEAK / 2
    out['energy_to_peak_mJ'] = round(energy * 1000, 1)
    out['rpm_that_reaches_peak_with_assumed_rotor'] = round(sqrt(2 * energy / ROTOR) * 30 / pi)
    return out


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('dir', type=Path)
    p.add_argument('snapshots', type=Path)
    p.add_argument('--out', type=Path, required=True)
    a = p.parse_args()
    read = lambda n: json.loads((a.dir / f'{n}.json').read_text())
    named, path, grasp = poses(), staged(), grasps()
    pick = {n: {'free': read(n), 'capped': read(f'{n}_cap')} for n in CLEAN}
    command = {'ball180': 18.498, 'ball183': 18.498, 'card170': 9.298}         # closed command of each winner
    droop = max(r['opposition_deg'][1] - command[n] for n, d in pick.items() for k, r in d['free']['cases'].items() if k != 'unpowered')
    report = a.snapshots / 'opp176/out/opp176_results.json'
    full = json.loads(report.read_text())['results']
    out = {'sources_sha256': {n: sha(HERE / n) for n in SOURCES}, 'opp176_sha256': sha(report),
           'named_deg': named, 'paths_deg': path, 'stored_grasps_deg': grasp,
           'refused': {f'{c:g}': refused(c, named, path, grasp) for c in CAPS},
           'pickups': pick, 'servo_droop_deg': round(droop, 2),
           'full_travel_audit': {k: {q: {'height_mm': r['stands_out_c'], 'other_shape_mm': r['bif_mm'], 'radius_mm': min(r['R_c_o_mm']), 'palm_gap_mm': r['cad_stator_palm'][2]}
                                     for q, r in full[n]['per_angle'].items()} for k, n in REPORT.items()},
           'wires': {n: read(f'wires_{n}') for n in ('released', 'refined', 'snap', 'fine')},
           'stop': read('stop'), 'loads': loads(), 'budget': {f'{c:g}': budget(c, droop) for c in (80., 77.5)},
           'assumed': {'zero_deg': ZERO, 'parts_mm': PARTS, 'pad_MPa': SOFT}}
    a.out.write_text(json.dumps(out, indent=1) + '\n')
    print(json.dumps({k: out[k] for k in ('refused', 'servo_droop_deg', 'loads', 'budget', 'full_travel_audit')}))


if __name__ == '__main__':
    main()
