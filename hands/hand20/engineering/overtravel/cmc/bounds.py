"""Stop angle with tolerances and flex, loads on neighbours, and approach speed.

python -m engineering.overtravel.cmc.bounds RELEASE/assembly.step --bench bench.json --strength-back a.json --strength-bend b.json --wires wires.json --out bounds.json

Hand calculations. The part tolerances are assumptions, no part has been made. The
rotor inertia of the motor is not published, so speeds are given for the links
alone and for an assumed rotor.
"""
from __future__ import annotations

import argparse
import json
from math import degrees, pi, radians, sqrt
from pathlib import Path

import numpy as np

from engineering.overtravel.cmc import clip as K
from engineering.overtravel.cmc import common as C
from slim import profile as S

FACE = .05                          # assumed error of each machined face, mm
FACES = 3                           # plate edge, clip edge to land, child end face
MOTOR_G = 26.                       # published mass of one J1506
ROTOR = 5e-8 * 100**2               # kg m2 at the output, assumed 5 g at 3.2 mm through 100:1
RHO = {'17-4': 7.8, '7075': 2.81, 'PETG': 1.27, 'Polyurethane': 1.1, 'SUS': 7.9, 'teel': 7.9, 'Brass': 8.5}
RATED, PEAK, RPM = .35, .90, 200.   # published for the J1506, not measured


def tolerance(side, bench, strong, wires) -> dict:
    push = strong['push_N']
    arm = strong['torque_Nm'] * 1000 / push
    faces = degrees(FACES * FACE / arm)
    rss = degrees(sqrt(FACES) * FACE / arm)
    # Both groove faces are 0.05 loose, so the clip can also tilt over its lips.
    r = strong['reactions']
    span = np.linalg.norm(np.subtract(r['rear lip']['at'], r['front lip']['at'])[1:])
    reach = strong['push_at'][0] - r['near edge' if side == 'bend' else 'far edge']['at'][0]
    wide = 8.8 + 6.8                # the lips reach this far across the plate
    tilt = degrees(2 * K.SEAT / wide * reach / arm)
    flex = {'rated': strong['turn_deg'] * RATED / PEAK, 'peak': strong['turn_deg']}
    touch = bench[f'{side}_clip']['as_drawn']['past_limit_deg']
    late = {k: K.PAST + faces + tilt + v for k, v in flex.items()}
    w = wires[side]
    q = [abs(x['deg'] - K.limit(side)) for x in w]
    at = lambda e: round(float(np.interp(e, q, [x['radius_mm'] for x in w])), 2)
    return {'arm_mm': round(arm, 2), 'faces_worst_deg': round(faces, 2), 'faces_rss_deg': round(rss, 2),
            'tilt_deg': round(tilt, 2), 'lip_span_mm': round(float(span), 2),
            'first_touch_past_limit_deg': {'nominal': touch, 'rss': round(touch - rss, 2), 'worst': round(touch - faces, 2)},
            'full_stop_past_limit_deg': {'earliest': round(K.PAST - faces, 2), 'nominal': K.PAST,
                                         'latest_at_rated': round(late['rated'], 2), 'latest_at_peak': round(late['peak'], 2)},
            'wire_radius_mm': {'at_limit': at(0.), 'nominal_stop': at(K.PAST), 'latest_at_rated': at(late['rated']),
                               'latest_at_peak': at(late['peak']), '30_past': at(30.)}}


def inertia(solids, rows) -> dict:
    F, moving = S.drive_frame(K.JOINT), C.subtree('thumb_cmc')
    I = m = 0.
    for n, s in solids.items():
        if rows[n]['link'] not in moving or any(k in n for k in ('contacts', 'loom_', 'tap_')):
            continue
        mat = rows[n]['material']
        g = MOTOR_G * (.1 if n.endswith('rotor') else .9) if n.startswith('drive_') else \
            s.Volume() / 1000 * next((r for k, r in RHO.items() if k in mat), 1.3)
        p = F[:3, :3].T @ (np.array(s.Center().toTuple()) - F[:3, 3])
        I += g * 1e-3 * (p[1]**2 + p[2]**2) * 1e-6
        m += g
    return {'moving_mass_g': round(m, 1), 'link_inertia_kg_m2': float(f'{I:.3g}')}


def approach(strong, I) -> dict:
    k = strong['torque_Nm'] / radians(strong['turn_deg'])
    limit = strong['first_yield_Nm']
    out = {'stiffness_Nm_per_deg': round(k * pi / 180, 2), 'clip_first_yield_Nm': limit}
    for tag, J in (('links_only', I), ('with_assumed_rotor', I + ROTOR)):
        w = RPM * pi / 30
        out[tag] = {'rpm_to_clip_yield': round(limit / sqrt(k * J) * 30 / pi, 1),
                    'rpm_to_0.90_Nm': round(PEAK / sqrt(k * J) * 30 / pi, 1),
                    'elastic_torque_at_200_rpm_Nm': round(w * sqrt(k * J), 2)}
    return out


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('step', type=Path)
    for k in ('bench', 'strength-back', 'strength-bend', 'wires', 'out'):
        p.add_argument(f'--{k}', type=Path, required=True)
    a = p.parse_args()
    read = lambda f: json.loads(f.read_text())
    bench, wires = read(a.bench), read(a.wires)
    strong = {'back': read(a.strength_back), 'bend': read(a.strength_bend)}
    solids, rows = C.release(a.step)
    out = {'assumed': {'machined_face_mm': FACE, 'faces': FACES, 'rotor_at_output_kg_m2': ROTOR}, **inertia(solids, rows)}
    for side in K.SIDES:
        s = strong[side]
        out[side] = {**tolerance(side, bench, s, wires), **approach(s, out['link_inertia_kg_m2']),
                     'extra_radial_load_on_motor_bearing_N': {'rated': round(s['push_N'] * RATED / PEAK), 'peak': round(s['push_N'])}}
    a.out.write_text(json.dumps(out, indent=1) + '\n')
    print(json.dumps(out))


if __name__ == '__main__':
    main()
